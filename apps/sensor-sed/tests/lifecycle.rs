use core::future::Future;
use core::task::{Context, Poll};
use std::cell::{Cell, RefCell};
use std::sync::Arc;
use std::task::{Wake, Waker};

use sensor_sed_app::SensorLifecycleError;
use sensor_sed_app::{
    BatterySource, ButtonPolicy, DiagnosticEvent, Diagnostics, EnvironmentReading,
    EnvironmentSource, NoBattery, NoMeasurement, NoOta, NoStatus, NoUserAction,
    OtaActivationOutcome, OtaEventOutcome, OtaLifecycle, OtaServiceOutcome, SampleTrigger,
    SensorApp, SensorMeasurement, SensorPolicy, SensorSedParts, SensorStatus, SleepDepth,
    StatusPolicy, StatusSink, Supervisor, WaitRequest, WakeController, WakeReason,
};
use zigbee_aps::frames::ApsCommandId;
use zigbee_aps::frames::{ApsDeliveryMode, ApsFrameControl, ApsFrameType, ApsHeader};
use zigbee_aps::security::{ApsSecurity, ApsSecurityHeader, KEY_ID_DATA_KEY, SEC_LEVEL_ENC_MIC_32};
use zigbee_aps::security::{KEY_ID_KEY_TRANSPORT, derive_key_transport_key};
use zigbee_mac::mock::MockMac;
use zigbee_mac::primitives::{AssociationStatus, MlmeAssociateConfirm};
use zigbee_mac::primitives::{MacFrame, PanDescriptor, SuperframeSpec, ZigbeeBeaconPayload};
use zigbee_mac::{MacDriver, PlatformServices};
use zigbee_nwk::frames::{LeaveCommand, NwkCommandId, NwkFrameControl, NwkFrameType, NwkHeader};
use zigbee_nwk::security::{NwkSecurity, NwkSecurityHeader};
use zigbee_runtime::ClusterRef;
use zigbee_runtime::ZigbeeDevice;
use zigbee_runtime::builder::EndpointBuilder;
use zigbee_runtime::event_loop::StackEvent;
use zigbee_runtime::node::ZigbeeNode;
use zigbee_runtime::profile::{
    ApplicationClusters, BatteryMeasurement, ExpectedReportClusters, ProfileComponent,
    ProfileError, TemperatureHumidityMeasurement,
};
use zigbee_runtime::profile::{
    ApplicationProfile, BatteryDescriptor, DeviceProfile, EnvironmentalReporting, PlantSensor,
    PlantSensorReporting, RangeExtender, TemperatureHumidityBattery, TemperatureRange,
};
use zigbee_runtime::role::EndDevice;
use zigbee_runtime::security_store::{
    PersistentSecurityState, RamSecurityStateStore, SecurityStateStore, SecurityStoreError,
};
use zigbee_types::{MacAddress, PanId, ShortAddress};
use zigbee_zcl::clusters::Cluster;
use zigbee_zcl::clusters::poll_control::{PollControlCluster, PollControlConfig};
use zigbee_zcl::frame::{ZclFrameHeader, ZclFrameType};
use zigbee_zcl::{ClusterDirection, ClusterId, DeviceId};

const LOCAL_IEEE: [u8; 8] = [0x11; 8];
const COORDINATOR_IEEE: [u8; 8] = [0xCC; 8];
const NETWORK_KEY: [u8; 16] = [0xA5; 16];
const TRUST_CENTER_LINK_KEY: [u8; 16] = [0x5A; 16];
const EXTENDED_PAN_ID: [u8; 8] = [0xBB; 8];
const PAN_ID: PanId = PanId(0x1234);
const CHANNEL: u8 = 15;
const OLD_SHORT: ShortAddress = ShortAddress(0x5678);
const NEW_SHORT: ShortAddress = ShortAddress(0x6789);
const COORDINATOR: ShortAddress = ShortAddress::COORDINATOR;

const BASE_POLICY: SensorPolicy = SensorPolicy {
    sample_interval_ms: 60_000,
    fast_poll_ms: 10,
    slow_poll_ms: 1_000,
    fresh_join_fast_ms: 100,
    restored_fast_ms: 100,
    wake_duration_ms: 1,
    join_retry_ms: 100,
    announce_retry_ms: 100,
    announce_retries: 0,
    secure_rejoin_failure_limit: 2,
    interview_complete_grace_ms: 5,
    // Off in the scripted tests (their wait sequences predate it); the
    // activity tests below enable it.
    activity_fast_ms: 0,
    button: ButtonPolicy {
        long_press_ms: None,
        debounce_ms: 1,
    },
    status: StatusPolicy {
        unjoined_blink_period_ms: 50,
        blink_on_ms: 1,
        blink_gap_ms: 1,
        reset_blinks: 1,
        reset_phase_ms: 1,
    },
    fast_sleep_depth: SleepDepth::Active,
    slow_sleep_depth: SleepDepth::Retention,
    recovery: DETERMINISTIC_RECOVERY,
};

/// Deterministic recovery for scripted tests: no jitter, the largest
/// backoff cap, and no parent-loss heuristics.
const DETERMINISTIC_RECOVERY: sensor_sed_app::RecoveryPolicy = sensor_sed_app::RecoveryPolicy {
    join_retry_max_ms: sensor_sed_app::JOIN_RETRY_MAX_MS,
    join_retry_jitter_pct: 0,
    parent_loss_strikes: 0,
    max_active_ms: 0,
    report_aps_ack: false,
    max_ota_awake_ms: 0,
    max_identify_awake_ms: 0,
    max_fast_poll_ms: 0,
    fast_poll_budget_ms: 0,
    missed_report_grace_ms: 0,
    sleep_failure_limit: 0,
};

const NO_STATUS_POLICY: SensorPolicy = SensorPolicy {
    status: StatusPolicy {
        unjoined_blink_period_ms: 0,
        blink_on_ms: 0,
        blink_gap_ms: 0,
        reset_blinks: 0,
        reset_phase_ms: 0,
    },
    ..BASE_POLICY
};

type TestProfile = DeviceProfile<TemperatureHumidityBattery>;

struct NoopWake;

impl Wake for NoopWake {
    fn wake(self: Arc<Self>) {}
}

fn block_on<F: Future>(future: F) -> F::Output {
    let waker = Waker::from(Arc::new(NoopWake));
    let mut context = Context::from_waker(&waker);
    let mut future = std::pin::pin!(future);
    loop {
        match future.as_mut().poll(&mut context) {
            Poll::Ready(output) => return output,
            Poll::Pending => std::thread::yield_now(),
        }
    }
}

struct RecordingStatus<'a> {
    events: &'a RefCell<Vec<SensorStatus>>,
}

impl StatusSink for RecordingStatus<'_> {
    fn set(&mut self, status: SensorStatus) {
        self.events.borrow_mut().push(status);
    }
}

struct RecordingDiagnostics<'a> {
    events: &'a RefCell<Vec<DiagnosticEvent>>,
}

impl Diagnostics for RecordingDiagnostics<'_> {
    fn record(&mut self, event: DiagnosticEvent) {
        self.events.borrow_mut().push(event);
    }
}

/// Recording wake controller whose millisecond marks wrap at `MODULUS`, so
/// tests can model a narrow platform counter.
struct RecordingWake<'a, const MODULUS: u64 = { 1 << 32 }> {
    now: u32,
    activity_once: bool,
    /// Wait index → non-timer wake reason returned without elapsed time.
    reasons: Vec<(usize, WakeReason)>,
    batches: Vec<Vec<MacFrame>>,
    next_batch: usize,
    waits: &'a RefCell<Vec<WaitRequest>>,
    poll_counts_at_wait: &'a RefCell<Vec<u32>>,
    delay_calls: &'a Cell<u32>,
    /// Non-active waits that still fail (without elapsed time) before
    /// sleeping works again, and the error they return.
    failing_sleeps: Option<&'a Cell<u32>>,
    failure: WaitFailure,
}

/// Scripted [`RecordingWake`] error.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct WaitFailure {
    recoverable: bool,
    code: u32,
}

impl<'a, const MODULUS: u64> RecordingWake<'a, MODULUS> {
    fn new(
        now: u32,
        batches: Vec<Vec<MacFrame>>,
        waits: &'a RefCell<Vec<WaitRequest>>,
        poll_counts_at_wait: &'a RefCell<Vec<u32>>,
        delay_calls: &'a Cell<u32>,
    ) -> Self {
        Self {
            now: (u64::from(now) % MODULUS) as u32,
            activity_once: false,
            reasons: Vec::new(),
            batches,
            next_batch: 0,
            waits,
            poll_counts_at_wait,
            delay_calls,
            failing_sleeps: None,
            failure: WaitFailure {
                recoverable: true,
                code: 0,
            },
        }
    }
}

impl<const MODULUS: u64> WakeController<MockMac> for RecordingWake<'_, MODULUS> {
    type Mark = u32;
    type Error = WaitFailure;

    fn is_recoverable(error: &WaitFailure) -> bool {
        error.recoverable
    }

    fn error_code(error: &WaitFailure) -> u32 {
        error.code
    }

    fn mark(&self) -> Self::Mark {
        self.now
    }

    fn add_ms(mark: Self::Mark, duration_ms: u32) -> Self::Mark {
        ((u64::from(mark) + u64::from(duration_ms)) % MODULUS) as u32
    }

    fn elapsed_ms(later: Self::Mark, earlier: Self::Mark) -> u32 {
        ((u64::from(later) + MODULUS - u64::from(earlier)) % MODULUS) as u32
    }

    async fn wait(
        &mut self,
        mac: &mut MockMac,
        request: WaitRequest,
    ) -> Result<WakeReason, Self::Error> {
        let index = self.waits.borrow().len();
        self.waits.borrow_mut().push(request);
        self.poll_counts_at_wait.borrow_mut().push(mac.poll_count());
        if let Some(failing) = self.failing_sleeps
            && request.sleep_depth != SleepDepth::Active
            && failing.get() > 0
        {
            failing.set(failing.get() - 1);
            return Err(self.failure);
        }
        let scripted = self
            .reasons
            .iter()
            .find(|(at, _)| *at == index)
            .map(|(_, reason)| *reason);
        if self.next_batch < self.batches.len() {
            let batch = core::mem::take(&mut self.batches[self.next_batch]);
            for frame in batch {
                mac.enqueue_poll_response(frame);
            }
        }
        self.next_batch = self.next_batch.saturating_add(1);
        let activity = core::mem::take(&mut self.activity_once);
        let reason = match scripted {
            Some(reason) => reason,
            None if activity => WakeReason::Activity,
            None => WakeReason::Timer,
        };
        let elapsed = if reason == WakeReason::Timer {
            request.timeout_ms
        } else {
            0
        };
        self.now = Self::add_ms(self.now, elapsed);
        mac.delay_micros(elapsed.saturating_mul(1_000)).await;
        Ok(reason)
    }

    async fn button_held_for(&mut self, _duration_ms: u32) -> bool {
        false
    }

    async fn delay_ms(&mut self, duration_ms: u32) {
        self.delay_calls
            .set(self.delay_calls.get().saturating_add(1));
        self.now = Self::add_ms(self.now, duration_ms);
    }
}

struct CountingEnvironment<'a> {
    samples: &'a Cell<u32>,
}

impl EnvironmentSource for CountingEnvironment<'_> {
    type Error = ();

    async fn sample(&mut self) -> Result<EnvironmentReading, Self::Error> {
        self.samples.set(self.samples.get().saturating_add(1));
        Ok(EnvironmentReading {
            temperature_centi_celsius: 2_125,
            humidity_centi_percent: 5_050,
            pressure_tenth_kpa: None,
        })
    }
}

struct CountingBattery<'a> {
    samples: &'a Cell<u32>,
}

impl BatterySource for CountingBattery<'_> {
    type Error = ();

    async fn sample(&mut self) -> Result<Option<sensor_sed_app::BatteryReading>, Self::Error> {
        self.samples.set(self.samples.get().saturating_add(1));
        Ok(None)
    }
}

struct RecordingSupervisor<'a> {
    heartbeats: &'a Cell<u32>,
}

impl Supervisor for RecordingSupervisor<'_> {
    fn heartbeat(&mut self) {
        self.heartbeats.set(self.heartbeats.get().saturating_add(1));
    }

    fn max_wait_ms(&self) -> Option<u32> {
        None
    }

    fn reset(&mut self) -> ! {
        panic!("unexpected reset")
    }

    fn reset_with_cause(&mut self, cause: sensor_sed_app::ResetCause) -> ! {
        panic!("reset with cause {:#010x}", cause.word())
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum CheckpointFailure {
    Load,
    Store,
}

struct CountingStore<'a> {
    inner: RamSecurityStateStore,
    store_calls: &'a Cell<u32>,
    load_calls: Option<&'a Cell<u32>>,
    checkpoint_failure: Option<&'a Cell<Option<CheckpointFailure>>>,
}

impl<'a> CountingStore<'a> {
    fn empty(store_calls: &'a Cell<u32>) -> Self {
        Self {
            inner: RamSecurityStateStore::new(),
            store_calls,
            load_calls: None,
            checkpoint_failure: None,
        }
    }

    fn with_state(state: PersistentSecurityState, store_calls: &'a Cell<u32>) -> Self {
        let mut inner = RamSecurityStateStore::new();
        inner.store(&state).expect("seed security state");
        Self {
            inner,
            store_calls,
            load_calls: None,
            checkpoint_failure: None,
        }
    }

    fn with_state_and_loads(
        state: PersistentSecurityState,
        store_calls: &'a Cell<u32>,
        load_calls: &'a Cell<u32>,
    ) -> Self {
        let mut store = Self::with_state(state, store_calls);
        store.load_calls = Some(load_calls);
        store
    }
}

impl SecurityStateStore for CountingStore<'_> {
    fn load(&mut self) -> Result<Option<PersistentSecurityState>, SecurityStoreError> {
        if let Some(load_calls) = self.load_calls {
            load_calls.set(load_calls.get().saturating_add(1));
        }
        if let Some(failure) = self.checkpoint_failure
            && failure.get() == Some(CheckpointFailure::Load)
        {
            failure.set(None);
            return Err(SecurityStoreError::Hardware);
        }
        self.inner.load()
    }

    fn store(&mut self, state: &PersistentSecurityState) -> Result<(), SecurityStoreError> {
        self.store_calls
            .set(self.store_calls.get().saturating_add(1));
        if let Some(failure) = self.checkpoint_failure
            && failure.get() == Some(CheckpointFailure::Store)
        {
            failure.set(None);
            return Err(SecurityStoreError::Hardware);
        }
        self.inner.store(state)
    }

    fn visit_replay_counters(
        &mut self,
        visitor: &mut dyn FnMut(zigbee_runtime::security_store::PersistentReplayCounter),
    ) -> Result<(), SecurityStoreError> {
        self.inner.visit_replay_counters(visitor)
    }

    fn commit_replay_counter(
        &mut self,
        replay: zigbee_runtime::security_store::PersistentReplayCounter,
    ) -> Result<(), SecurityStoreError> {
        self.inner.commit_replay_counter(replay)
    }
}

struct RecordingOta<'a> {
    seen_raw_command: &'a Cell<bool>,
    activated: &'a Cell<u32>,
    loads_at_handle: &'a Cell<u32>,
    checkpoint_before_activation: &'a Cell<bool>,
    load_calls: &'a Cell<u32>,
}

impl<M, S, P> OtaLifecycle<M, S, P> for RecordingOta<'_>
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
{
    const ENABLED: bool = true;

    fn is_active(&self, _profile: &P) -> bool {
        false
    }

    fn next_deadline_ms(&self, _profile: &P) -> Option<u32> {
        None
    }

    async fn handle_event(
        &mut self,
        _node: &mut ZigbeeNode<'_, M, S, P>,
        event: &StackEvent,
    ) -> OtaEventOutcome {
        if matches!(
            event,
            StackEvent::CommandReceived {
                cluster_id,
                command_id: 0x77,
                ..
            } if *cluster_id == ClusterId::OTA_UPGRADE.0
        ) {
            self.seen_raw_command.set(true);
            self.loads_at_handle.set(self.load_calls.get());
            OtaEventOutcome::Handled {
                activation_pending: true,
            }
        } else {
            OtaEventOutcome::NotHandled
        }
    }

    async fn service(
        &mut self,
        _node: &mut ZigbeeNode<'_, M, S, P>,
        _elapsed_secs: u16,
    ) -> OtaServiceOutcome {
        OtaServiceOutcome::IDLE
    }

    fn activate(&mut self, _node: &mut ZigbeeNode<'_, M, S, P>) -> OtaActivationOutcome {
        self.checkpoint_before_activation
            .set(self.load_calls.get() > self.loads_at_handle.get());
        self.activated.set(self.activated.get().saturating_add(1));
        OtaActivationOutcome::Activated
    }

    fn abort(&mut self, _node: &mut ZigbeeNode<'_, M, S, P>) {
        unreachable!("never active");
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ActivationTrigger {
    Event,
    Service,
}

struct CheckpointOta<'a> {
    trigger: ActivationTrigger,
    failure: Option<CheckpointFailure>,
    fault: &'a Cell<Option<CheckpointFailure>>,
    requested: &'a Cell<bool>,
    activated: &'a Cell<u32>,
    limit_before: &'a Cell<u32>,
}

impl CheckpointOta<'_> {
    fn request<M: MacDriver, S: SecurityStateStore, P: ApplicationProfile>(
        &self,
        node: &mut ZigbeeNode<'_, M, S, P>,
    ) {
        let nib = node.device_mut().bdb_mut().zdo_mut().nwk_mut().nib_mut();
        self.limit_before.set(nib.outgoing_frame_counter_limit);
        nib.outgoing_frame_counter = nib.outgoing_frame_counter_limit - 1;
        self.fault.set(self.failure);
        self.requested.set(true);
    }
}

impl<M: MacDriver, S: SecurityStateStore, P: ApplicationProfile> OtaLifecycle<M, S, P>
    for CheckpointOta<'_>
{
    const ENABLED: bool = true;

    fn is_active(&self, _profile: &P) -> bool {
        self.requested.get() && self.activated.get() == 0
    }

    fn next_deadline_ms(&self, _profile: &P) -> Option<u32> {
        None
    }

    async fn handle_event(
        &mut self,
        node: &mut ZigbeeNode<'_, M, S, P>,
        event: &StackEvent,
    ) -> OtaEventOutcome {
        if self.trigger == ActivationTrigger::Event
            && matches!(event, StackEvent::CommandReceived { cluster_id, command_id: 0x77, .. }
                if *cluster_id == ClusterId::OTA_UPGRADE.0)
        {
            self.request(node);
            OtaEventOutcome::Handled {
                activation_pending: true,
            }
        } else {
            OtaEventOutcome::NotHandled
        }
    }

    async fn service(
        &mut self,
        node: &mut ZigbeeNode<'_, M, S, P>,
        _elapsed_secs: u16,
    ) -> OtaServiceOutcome {
        if self.trigger == ActivationTrigger::Service && !self.requested.get() {
            self.request(node);
            OtaServiceOutcome {
                progressed: true,
                activation_pending: true,
            }
        } else {
            OtaServiceOutcome::IDLE
        }
    }

    fn activate(&mut self, node: &mut ZigbeeNode<'_, M, S, P>) -> OtaActivationOutcome {
        let persisted = node.load_security_state().unwrap().unwrap();
        assert!(persisted.global_counter_limit > self.limit_before.get());
        assert_eq!(
            persisted.global_counter_limit,
            node.device()
                .bdb()
                .zdo()
                .nwk()
                .nib()
                .outgoing_frame_counter_limit
        );
        self.activated.set(self.activated.get() + 1);
        OtaActivationOutcome::Activated
    }

    fn abort(&mut self, _node: &mut ZigbeeNode<'_, M, S, P>) {
        unreachable!("the OTA bound is disabled in these tests");
    }
}

fn test_profile() -> TestProfile {
    DeviceProfile::new(
        1,
        0x0104,
        DeviceId::TEMPERATURE_SENSOR,
        TemperatureHumidityBattery::new(
            TemperatureRange {
                min_centi_celsius: -4_000,
                max_centi_celsius: 12_500,
            },
            BatteryDescriptor {
                size: 4,
                quantity: 2,
                rated_voltage_100mv: 15,
            },
            EnvironmentalReporting::default(),
        ),
    )
}

fn test_device<P: ApplicationProfile>(
    profile: &P,
    policy: &SensorPolicy,
) -> ZigbeeDevice<MockMac, EndDevice> {
    let mut device = ZigbeeDevice::builder(MockMac::new(LOCAL_IEEE))
        .endpoint(
            profile.endpoint(),
            profile.profile_id(),
            profile.device_id(),
            |endpoint| profile.configure_endpoint(endpoint),
        )
        .power_mode(policy.power_mode())
        .power_source(zigbee_zcl::clusters::basic::PowerSource::Battery)
        .automatic_polling(false)
        .build();
    device.bdb_mut().initialize().expect("BDB initialize");
    device
}

fn join_beacon(association_permit: bool) -> PanDescriptor {
    PanDescriptor {
        channel: CHANNEL,
        coord_address: MacAddress::Short(PAN_ID, COORDINATOR),
        superframe_spec: SuperframeSpec {
            association_permit,
            pan_coordinator: true,
            ..Default::default()
        },
        lqi: 220,
        security_use: false,
        zigbee_beacon: ZigbeeBeaconPayload {
            protocol_id: 0,
            stack_profile: 2,
            protocol_version: 2,
            router_capacity: true,
            device_depth: 0,
            end_device_capacity: true,
            extended_pan_id: EXTENDED_PAN_ID,
            tx_offset: [0xFF; 3],
            update_id: 0,
        },
    }
}

fn transport_key_frame() -> MacFrame {
    let mut command = [0u8; 35];
    command[0] = ApsCommandId::TransportKey as u8;
    command[1] = 0x01;
    command[2..18].copy_from_slice(&NETWORK_KEY);
    command[18] = 0;
    command[19..27].copy_from_slice(&LOCAL_IEEE);
    command[27..35].copy_from_slice(&COORDINATOR_IEEE);

    let aps_security = ApsSecurity::new();
    let transport_key = derive_key_transport_key(aps_security.default_tc_link_key());
    let aps_header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Command as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            security: true,
            ..Default::default()
        },
        aps_counter: 1,
        ..Default::default()
    };
    let security_header = ApsSecurityHeader {
        // Zigbee transmits security level zero and authenticates the actual
        // ENC-MIC-32 value.
        security_control: (KEY_ID_KEY_TRANSPORT << 3) | (1 << 5),
        frame_counter: 1,
        source_address: Some(COORDINATOR_IEEE),
        key_seq_number: None,
    };
    let mut aps = [0u8; 96];
    let aps_header_len = aps_header.serialize(&mut aps);
    let security_header_len = security_header.serialize(&mut aps[aps_header_len..]);
    let aad_len = aps_header_len + security_header_len;
    let mut authenticated_header = [0u8; 16];
    authenticated_header[..aad_len].copy_from_slice(&aps[..aad_len]);
    authenticated_header[aps_header_len] |= SEC_LEVEL_ENC_MIC_32;
    let encrypted = aps_security
        .encrypt(
            &authenticated_header[..aad_len],
            &command,
            &transport_key,
            &security_header,
        )
        .expect("Transport-Key fixture encrypts");
    aps[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
    let aps_len = aad_len + encrypted.len();

    let header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: NwkFrameType::Data as u8,
            protocol_version: 0x02,
            ..Default::default()
        },
        dst_addr: OLD_SHORT,
        src_addr: COORDINATOR,
        radius: 30,
        seq_number: 1,
        dst_ieee: None,
        src_ieee: None,
        multicast_control: None,
        source_route: None,
    };
    let mut bytes = [0u8; 128];
    let header_len = header.serialize(&mut bytes);
    bytes[header_len..header_len + aps_len].copy_from_slice(&aps[..aps_len]);
    MacFrame::from_slice(&bytes[..header_len + aps_len]).expect("Transport-Key frame")
}

fn script_cold_join(device: &mut ZigbeeDevice<MockMac, EndDevice>) {
    {
        let nwk = device.bdb_mut().zdo_mut().aps_mut().nwk_mut();
        nwk.set_rx_on_when_idle(false);
        let mac = nwk.mac_mut();
        mac.add_beacon(join_beacon(true));
        mac.set_associate_response(MlmeAssociateConfirm {
            short_address: OLD_SHORT,
            status: AssociationStatus::Success,
        });
        mac.enqueue_poll_response(transport_key_frame());
    }
}

/// `parent_information` 0x02 is a parent kept by End Device Timeout Requests
/// alone: the device stays awake for its answer, and one that leaves them
/// unanswered counts as lost after about 15 s. A run that sleeps or takes
/// longer, with a silent mock parent, takes 0x03 (polls count as well).
fn commissioned_state(parent_information: u8) -> PersistentSecurityState {
    let mut state = PersistentSecurityState::empty();
    state.commissioned = true;
    state.extended_pan_id = EXTENDED_PAN_ID;
    state.pan_id = PAN_ID.0;
    state.short_address = OLD_SHORT.0;
    state.ieee_address = LOCAL_IEEE;
    state.channel = CHANNEL;
    state.depth = 1;
    state.parent_address = COORDINATOR.0;
    state.update_id = 0;
    state.update_id_valid = true;
    state.network_key = NETWORK_KEY;
    state.key_sequence = 0;
    state.global_counter_limit = 0x400;
    state.tclk_present = true;
    state.trust_center_address = COORDINATOR_IEEE;
    state.trust_center_link_key = TRUST_CENTER_LINK_KEY;
    state.tclk_counter_limit = 0x400;
    state.parent_information = parent_information;
    state.parent_information_valid = true;
    state.end_device_timeout = 8;
    state
}

#[allow(clippy::too_many_arguments)]
fn secured_nwk_frame(
    frame_type: NwkFrameType,
    dst_addr: ShortAddress,
    src_addr: ShortAddress,
    dst_ieee: Option<[u8; 8]>,
    src_ieee: Option<[u8; 8]>,
    frame_counter: u32,
    sequence: u8,
    plaintext: &[u8],
) -> MacFrame {
    let header = NwkHeader {
        frame_control: NwkFrameControl {
            frame_type: frame_type as u8,
            protocol_version: 0x02,
            security: true,
            dst_ieee_present: dst_ieee.is_some(),
            src_ieee_present: src_ieee.is_some(),
            ..Default::default()
        },
        dst_addr,
        src_addr,
        radius: 30,
        seq_number: sequence,
        dst_ieee,
        src_ieee,
        multicast_control: None,
        source_route: None,
    };
    let security_header = NwkSecurityHeader {
        security_control: NwkSecurityHeader::ZIGBEE_DEFAULT,
        frame_counter,
        source_address: COORDINATOR_IEEE,
        key_seq_number: 0,
    };
    let mut bytes = [0u8; 127];
    let header_len = header.serialize(&mut bytes);
    let security_len = security_header.serialize(&mut bytes[header_len..]);
    let encrypted = NwkSecurity::new()
        .encrypt(
            &bytes[..header_len + security_len],
            plaintext,
            &NETWORK_KEY,
            &security_header,
        )
        .expect("encrypt fixture");
    let end = header_len + security_len + encrypted.len();
    bytes[header_len + security_len..end].copy_from_slice(&encrypted);
    // Zigbee transmits zero in the OTA security-level bits.
    bytes[header_len] &= !0x07;
    MacFrame::from_slice(&bytes[..end]).expect("secured frame")
}

fn zcl_data_frame(
    cluster_id: ClusterId,
    zcl_frame_control: u8,
    transaction: u8,
    command_id: u8,
    payload: &[u8],
    frame_counter: u32,
) -> MacFrame {
    let aps_header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Data as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            ..Default::default()
        },
        dst_endpoint: Some(1),
        cluster_id: Some(cluster_id.0),
        profile_id: Some(0x0104),
        src_endpoint: Some(1),
        aps_counter: transaction,
        ..Default::default()
    };
    let mut aps = [0u8; 96];
    let aps_len = aps_header.serialize(&mut aps);
    aps[aps_len] = zcl_frame_control;
    aps[aps_len + 1] = transaction;
    aps[aps_len + 2] = command_id;
    aps[aps_len + 3..aps_len + 3 + payload.len()].copy_from_slice(payload);
    secured_nwk_frame(
        NwkFrameType::Data,
        OLD_SHORT,
        COORDINATOR,
        None,
        None,
        frame_counter,
        transaction,
        &aps[..aps_len + 3 + payload.len()],
    )
}

fn configure_reporting_frame(
    cluster_id: ClusterId,
    attribute_id: u16,
    data_type: u8,
    reportable_change: &[u8],
    frame_counter: u32,
) -> MacFrame {
    let mut payload = [0u8; 16];
    payload[0] = ClusterDirection::ClientToServer as u8;
    payload[1..3].copy_from_slice(&attribute_id.to_le_bytes());
    payload[3] = data_type;
    payload[4..6].copy_from_slice(&1u16.to_le_bytes());
    payload[6..8].copy_from_slice(&60u16.to_le_bytes());
    payload[8..8 + reportable_change.len()].copy_from_slice(reportable_change);
    let frame_control = ZclFrameHeader::build_frame_control(
        ZclFrameType::Global,
        false,
        ClusterDirection::ClientToServer,
        false,
    );
    zcl_data_frame(
        cluster_id,
        frame_control,
        frame_counter as u8,
        0x06,
        &payload[..8 + reportable_change.len()],
        frame_counter,
    )
}

fn identify_query_frame(frame_counter: u32) -> MacFrame {
    let frame_control = ZclFrameHeader::build_frame_control(
        ZclFrameType::ClusterSpecific,
        false,
        ClusterDirection::ClientToServer,
        false,
    );
    zcl_data_frame(
        ClusterId::IDENTIFY,
        frame_control,
        frame_counter as u8,
        0x01,
        &[],
        frame_counter,
    )
}

fn basic_reset_request(frame_counter: u32) -> MacFrame {
    let frame_control = ZclFrameHeader::build_frame_control(
        ZclFrameType::ClusterSpecific,
        false,
        ClusterDirection::ClientToServer,
        false,
    );
    zcl_data_frame(
        ClusterId::BASIC,
        frame_control,
        frame_counter as u8,
        zigbee_zcl::clusters::basic::CMD_RESET_TO_FACTORY_DEFAULTS.0,
        &[],
        frame_counter,
    )
}

fn leave_request(rejoin: bool, frame_counter: u32) -> MacFrame {
    let leave = LeaveCommand {
        remove_children: false,
        request: true,
        rejoin,
    };
    secured_nwk_frame(
        NwkFrameType::Command,
        OLD_SHORT,
        COORDINATOR,
        None,
        None,
        frame_counter,
        frame_counter as u8,
        &[NwkCommandId::Leave as u8, leave.serialize()],
    )
}

fn secured_rejoin_response(frame_counter: u32) -> MacFrame {
    secured_nwk_frame(
        NwkFrameType::Command,
        OLD_SHORT,
        COORDINATOR,
        Some(LOCAL_IEEE),
        Some(COORDINATOR_IEEE),
        frame_counter,
        frame_counter as u8,
        &[
            NwkCommandId::RejoinResponse as u8,
            NEW_SHORT.0 as u8,
            (NEW_SHORT.0 >> 8) as u8,
            0,
        ],
    )
}

fn raw_ota_command(frame_counter: u32) -> MacFrame {
    let frame_control = ZclFrameHeader::build_frame_control(
        ZclFrameType::ClusterSpecific,
        false,
        ClusterDirection::ServerToClient,
        true,
    );
    let aps_header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Data as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            security: true,
            ..Default::default()
        },
        dst_endpoint: Some(1),
        cluster_id: Some(ClusterId::OTA_UPGRADE.0),
        profile_id: Some(0x0104),
        src_endpoint: Some(1),
        aps_counter: frame_counter as u8,
        ..Default::default()
    };
    let security_header = ApsSecurityHeader {
        security_control: (KEY_ID_DATA_KEY << 3) | (1 << 5),
        frame_counter,
        source_address: Some(COORDINATOR_IEEE),
        key_seq_number: None,
    };
    let zcl = [frame_control, frame_counter as u8, 0x77, 0xAA];
    let mut aps = [0u8; 96];
    let aps_header_len = aps_header.serialize(&mut aps);
    let security_header_len = security_header.serialize(&mut aps[aps_header_len..]);
    let aad_len = aps_header_len + security_header_len;
    let mut authenticated_header = [0u8; 32];
    authenticated_header[..aad_len].copy_from_slice(&aps[..aad_len]);
    authenticated_header[aps_header_len] |= SEC_LEVEL_ENC_MIC_32;
    let encrypted = ApsSecurity::new()
        .encrypt(
            &authenticated_header[..aad_len],
            &zcl,
            &TRUST_CENTER_LINK_KEY,
            &security_header,
        )
        .expect("OTA APS fixture encrypts");
    aps[aad_len..aad_len + encrypted.len()].copy_from_slice(&encrypted);
    secured_nwk_frame(
        NwkFrameType::Data,
        OLD_SHORT,
        COORDINATOR,
        None,
        None,
        frame_counter,
        frame_counter as u8,
        &aps[..aad_len + encrypted.len()],
    )
}

fn invalid_poll_batch() -> Vec<MacFrame> {
    (0..8)
        .map(|_| MacFrame::from_slice(&[0]).expect("invalid frame fixture"))
        .collect()
}

fn parts<'a, O, St>(
    wake: RecordingWake<'a>,
    status: St,
    ota: O,
    environment_samples: &'a Cell<u32>,
    battery_samples: &'a Cell<u32>,
    heartbeats: &'a Cell<u32>,
    diagnostics: &'a RefCell<Vec<DiagnosticEvent>>,
) -> SensorSedParts<
    RecordingWake<'a>,
    St,
    CountingEnvironment<'a>,
    CountingBattery<'a>,
    O,
    NoUserAction,
    RecordingSupervisor<'a>,
    RecordingDiagnostics<'a>,
> {
    parts_with(
        wake,
        status,
        ota,
        NoUserAction,
        environment_samples,
        battery_samples,
        heartbeats,
        diagnostics,
    )
}

#[allow(clippy::too_many_arguments)]
fn parts_with<'a, O, St, A, const MODULUS: u64>(
    wake: RecordingWake<'a, MODULUS>,
    status: St,
    ota: O,
    actions: A,
    environment_samples: &'a Cell<u32>,
    battery_samples: &'a Cell<u32>,
    heartbeats: &'a Cell<u32>,
    diagnostics: &'a RefCell<Vec<DiagnosticEvent>>,
) -> SensorSedParts<
    RecordingWake<'a, MODULUS>,
    St,
    CountingEnvironment<'a>,
    CountingBattery<'a>,
    O,
    A,
    RecordingSupervisor<'a>,
    RecordingDiagnostics<'a>,
> {
    SensorSedParts {
        wake,
        status,
        environment: CountingEnvironment {
            samples: environment_samples,
        },
        battery: CountingBattery {
            samples: battery_samples,
        },
        ota,
        actions,
        supervisor: RecordingSupervisor { heartbeats },
        diagnostics: RecordingDiagnostics {
            events: diagnostics,
        },
    }
}

#[test]
fn cold_join_and_one_time_initialization_use_real_node_lifecycle() {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::empty(&store_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, &BASE_POLICY);
    script_cold_join(&mut device);

    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake = RecordingWake::new(0, Vec::new(), &waits, &poll_counts, &delay_calls);
        let mut app = SensorApp::new(
            node,
            &BASE_POLICY,
            parts(
                wake,
                RecordingStatus { events: &status },
                NoOta,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .expect("construct sensor app");

        assert_eq!(
            block_on(app.step()),
            Err(SensorLifecycleError::NotInitialized)
        );
        assert_eq!(block_on(app.initialize()), Ok(()));
        assert_eq!(
            block_on(app.initialize()),
            Err(SensorLifecycleError::AlreadyInitialized)
        );
    }

    assert!(device.is_joined());
    assert_eq!(device.short_address(), OLD_SHORT.0);
    assert_eq!(environment_samples.get(), 1);
    assert_eq!(battery_samples.get(), 1);
    let persisted = store.load().unwrap().unwrap();
    assert!(
        !persisted.commissioned,
        "the cold join remains staged until the unique-TCLK exchange completes"
    );
    assert_eq!(persisted.short_address, OLD_SHORT.0);
    assert_eq!(persisted.network_key, NETWORK_KEY);
    assert!(persisted.global_counter_limit > 0);
    assert!(device.bdb().tclk_exchange_active());
    assert!(diagnostics.borrow().iter().any(|event| matches!(
        event,
        DiagnosticEvent::JoinedOrResumed {
            short_address,
            channel: CHANNEL,
            pan_id: 0x1234,
        } if *short_address == OLD_SHORT.0
    )));
    assert!(
        diagnostics
            .borrow()
            .iter()
            .any(|event| matches!(event, DiagnosticEvent::FastPollStarted { duration_ms: 100 }))
    );
}

#[test]
fn identity_only_sleepy_node_joins_without_sensors_battery_or_status() {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::empty(&store_calls);
    let mut profile = DeviceProfile::new(1, 0x0104, DeviceId::SIMPLE_SENSOR, RangeExtender);
    let mut device = ZigbeeDevice::builder(MockMac::new(LOCAL_IEEE))
        .endpoint(
            profile.endpoint(),
            profile.profile_id(),
            profile.device_id(),
            |endpoint| profile.configure_endpoint(endpoint),
        )
        .power_mode(BASE_POLICY.power_mode())
        .automatic_polling(false)
        .build();
    device.bdb_mut().initialize().expect("BDB initialize");
    script_cold_join(&mut device);

    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake: RecordingWake<'_> =
            RecordingWake::new(0, Vec::new(), &waits, &poll_counts, &delay_calls);
        let mut app = SensorApp::new(
            node,
            &BASE_POLICY,
            SensorSedParts {
                wake,
                status: NoStatus,
                environment: NoMeasurement,
                battery: NoBattery,
                ota: NoOta,
                actions: NoUserAction,
                supervisor: RecordingSupervisor {
                    heartbeats: &heartbeats,
                },
                diagnostics: RecordingDiagnostics {
                    events: &diagnostics,
                },
            },
        )
        .expect("construct identity-only sensor app");
        assert_eq!(block_on(app.initialize()), Ok(()));
    }

    assert!(device.is_joined());
    assert_eq!(device.short_address(), OLD_SHORT.0);
    let descriptor = device.bdb().zdo().find_endpoint(1).unwrap();
    assert_eq!(descriptor.input_clusters.as_slice(), &[0x0000, 0x0003]);
    assert_eq!(profile.expected_report_clusters(), 0);
}

#[test]
fn finding_binding_target_applies_identify_time_and_answers_query() {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x02), &store_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, &BASE_POLICY);

    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake = RecordingWake::new(
            0,
            vec![Vec::new(), vec![identify_query_frame(1)]],
            &waits,
            &poll_counts,
            &delay_calls,
        );
        let mut app = SensorApp::new(
            node,
            &BASE_POLICY,
            parts(
                wake,
                RecordingStatus { events: &status },
                NoOta,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .expect("construct sensor app");

        assert_eq!(block_on(app.initialize()), Ok(()));
        assert_eq!(block_on(app.finding_binding_target()), Ok(()));
        block_on(app.step()).expect("apply IdentifyTime");
        block_on(app.step()).expect("process Identify Query");
    }

    assert!(device.is_identifying(1));
    let record = device
        .mac()
        .tx_history()
        .last()
        .expect("Identify Query must produce a response");
    let bytes = record.payload.as_slice();
    let (_, nwk_len) = NwkHeader::parse(bytes).expect("response NWK header");
    let (security_header, security_len) =
        NwkSecurityHeader::parse(&bytes[nwk_len..]).expect("response NWK security header");
    let aad_len = nwk_len + security_len;
    let mut aad = [0u8; 64];
    aad[..aad_len].copy_from_slice(&bytes[..aad_len]);
    aad[nwk_len] = (aad[nwk_len] & !0x07) | 0x05;
    let plaintext = NwkSecurity::new()
        .decrypt(
            &aad[..aad_len],
            &bytes[aad_len..],
            &NETWORK_KEY,
            &security_header,
        )
        .expect("Identify Query response must authenticate");
    let (aps_header, aps_len) = ApsHeader::parse(&plaintext).expect("response APS header");
    assert_eq!(aps_header.cluster_id, Some(ClusterId::IDENTIFY.0));
    assert_eq!(plaintext[aps_len + 2], 0x00);
}

#[test]
fn warm_resume_is_silent_until_the_finite_step_is_requested() {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x01), &store_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, &BASE_POLICY);

    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake = RecordingWake::new(0, Vec::new(), &waits, &poll_counts, &delay_calls);
        let mut app = SensorApp::new(
            node,
            &BASE_POLICY,
            parts(
                wake,
                RecordingStatus { events: &status },
                NoOta,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .unwrap();
        block_on(app.initialize()).unwrap();
    }

    assert!(device.is_joined());
    assert_eq!(device.mac().poll_count(), 0);
    assert!(device.mac().tx_history().is_empty());
    assert!(waits.borrow().is_empty());
    assert!(
        diagnostics
            .borrow()
            .iter()
            .any(|event| matches!(event, DiagnosticEvent::FastPollStarted { duration_ms: 100 }))
    );
}

#[test]
fn each_step_has_one_bounded_four_round_poll_owner() {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x02), &store_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, &BASE_POLICY);

    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake = RecordingWake::new(
            0,
            vec![invalid_poll_batch(), invalid_poll_batch()],
            &waits,
            &poll_counts,
            &delay_calls,
        );
        let mut app = SensorApp::new(
            node,
            &BASE_POLICY,
            parts(
                wake,
                RecordingStatus { events: &status },
                NoOta,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .unwrap();
        block_on(app.initialize()).unwrap();
        block_on(app.step()).unwrap();
        block_on(app.step()).unwrap();
    }

    assert_eq!(poll_counts.borrow().as_slice(), &[0, 4]);
    assert_eq!(device.mac().poll_count(), 8);
    assert_eq!(waits.borrow().len(), 2);
}

/// Slow-poll cadence for the stale-runtime-clock regression: 10 s polls
/// with a 25 s sample interval, so every third slow wait is cut short to
/// meet the sample deadline.
const OFF_PHASE_SLOW_POLICY: SensorPolicy = SensorPolicy {
    sample_interval_ms: 25_000,
    fast_poll_ms: 250,
    slow_poll_ms: 10_000,
    restored_fast_ms: 2_500,
    ..BASE_POLICY
};

#[test]
fn slow_polls_keep_the_slow_cadence_after_an_off_phase_wait() {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x03), &store_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, &OFF_PHASE_SLOW_POLICY);

    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake = RecordingWake::new(0, Vec::new(), &waits, &poll_counts, &delay_calls);
        let mut app = SensorApp::new(
            node,
            &OFF_PHASE_SLOW_POLICY,
            parts(
                wake,
                RecordingStatus { events: &status },
                NoOta,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .unwrap();
        block_on(app.initialize()).unwrap();
        for _ in 0..30 {
            block_on(app.step()).unwrap();
        }
    }

    let slow: Vec<u32> = waits
        .borrow()
        .iter()
        .filter(|wait| wait.sleep_depth == SleepDepth::Retention)
        .map(|wait| wait.timeout_ms)
        .collect();
    assert!(slow.len() >= 12, "slow waits: {slow:?}");
    // Every Timer wake polls, so a slow wait shorter than the poll period is
    // an extra Data Request. After the first sample-deadline cut the 25 s
    // sample period must hold exactly 10 s + 10 s + 5 s; the old order
    // (poll stamped with the stale runtime clock, then tick) collapsed it
    // into 7 s / 3 s and finally a fixed 5 s / 5 s alternation.
    let first_cut = slow.iter().position(|&timeout| timeout != 10_000).unwrap();
    for period in slow[first_cut + 1..].chunks_exact(3) {
        assert_eq!(period, [10_000, 10_000, 5_000], "slow waits: {slow:?}");
    }
}

#[test]
fn reporting_completion_uses_short_grace_then_the_slow_wait_depth() {
    exercise_reporting_completion(false);
}

/// A fast-poll window that ends 1 ms past a whole number of fast polls.
const RESIDUE_POLICY: SensorPolicy = SensorPolicy {
    fast_poll_ms: 250,
    restored_fast_ms: 2_501,
    fast_sleep_depth: SleepDepth::Idle,
    ..BASE_POLICY
};

/// The lifecycle shortens a low-power wait to any deadline residue, down to
/// 1 ms. Every `WakeController` must accept that at each sleep depth; TLSR8258
/// SUSPEND/LOW32K reject a sleep below their PM wake floor (`TooShort`), so its
/// controller busy-waits such a residue instead of failing the wait.
#[test]
fn a_deadline_residue_requests_a_one_ms_low_power_wait() {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x03), &store_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, &RESIDUE_POLICY);

    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake = RecordingWake::new(0, Vec::new(), &waits, &poll_counts, &delay_calls);
        let mut app = SensorApp::new(
            node,
            &RESIDUE_POLICY,
            parts(
                wake,
                RecordingStatus { events: &status },
                NoOta,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .unwrap();
        block_on(app.initialize()).unwrap();
        for _ in 0..30 {
            block_on(app.step()).unwrap();
        }
    }

    let waits = waits.borrow();
    assert!(
        waits.contains(&WaitRequest {
            timeout_ms: 1,
            sleep_depth: SleepDepth::Idle,
        }),
        "waits: {waits:?}"
    );
}

#[test]
fn receive_activity_without_sleep_is_processed_before_rechecking_idle() {
    exercise_reporting_completion(true);
}

fn exercise_reporting_completion(activity: bool) {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x03), &store_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, &BASE_POLICY);
    let reports = vec![
        configure_reporting_frame(ClusterId::TEMPERATURE, 0x0000, 0x29, &1i16.to_le_bytes(), 1),
        configure_reporting_frame(ClusterId::HUMIDITY, 0x0000, 0x21, &1u16.to_le_bytes(), 2),
        configure_reporting_frame(ClusterId::POWER_CONFIG, 0x0021, 0x20, &[1], 3),
    ];

    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let mut wake = RecordingWake::new(0, vec![reports], &waits, &poll_counts, &delay_calls);
        wake.activity_once = activity;
        let mut app = SensorApp::new(
            node,
            &BASE_POLICY,
            parts(
                wake,
                RecordingStatus { events: &status },
                NoOta,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .unwrap();
        block_on(app.initialize()).unwrap();
        block_on(app.step()).unwrap();
        block_on(app.step()).unwrap();
        block_on(app.step()).unwrap();
    }

    assert_eq!(
        waits.borrow().as_slice(),
        &[
            WaitRequest {
                timeout_ms: 10,
                sleep_depth: SleepDepth::Active,
            },
            WaitRequest {
                timeout_ms: 5,
                sleep_depth: SleepDepth::Active,
            },
            WaitRequest {
                timeout_ms: 1_000,
                sleep_depth: SleepDepth::Retention,
            },
        ],
        "configured={}, security={:?}, diagnostics={:?}",
        device.remote_reporting_cluster_count(1),
        device.bdb().zdo().aps().nwk().rx_security_stats(),
        diagnostics.borrow().as_slice(),
    );
    assert_eq!(device.remote_reporting_cluster_count(1), 3);
    assert!(diagnostics.borrow().iter().any(|event| matches!(
        event,
        DiagnosticEvent::InterviewConfigurationComplete {
            configured: 3,
            expected: 3,
        }
    )));
    assert!(diagnostics.borrow().iter().any(|event| matches!(
        event,
        DiagnosticEvent::FastPollStopped {
            configured: 3,
            expected: 3,
        }
    )));
}

#[test]
fn unconfirmed_aps_delivery_vetoes_idle_until_confirmed_or_cancelled() {
    let profile = test_profile();
    let mut device = test_device(&profile, &BASE_POLICY);
    assert!(!device.has_pending_protocol_work());
    assert!(
        device
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .register_ack_pending(7, 0x1234, &[0, 1, 2])
            .is_some()
    );
    assert!(device.has_pending_protocol_work());
    assert!(!device.bdb_mut().zdo_mut().aps_mut().confirm_ack(0x5678, 7));
    assert!(device.has_pending_protocol_work());
    assert!(device.bdb_mut().zdo_mut().aps_mut().confirm_ack(0x1234, 7));
    assert!(!device.has_pending_protocol_work());
    assert!(
        device
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .register_ack_pending(8, 0x1234, &[0, 1, 2])
            .is_some()
    );
    assert!(device.has_pending_protocol_work());
    device
        .bdb_mut()
        .zdo_mut()
        .aps_mut()
        .cancel_all_ack_tracking();
    assert!(!device.has_pending_protocol_work());
}

#[test]
fn parent_leave_clears_joined_state_and_durable_commissioning() {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x02), &store_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, &BASE_POLICY);

    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake = RecordingWake::new(
            0,
            vec![vec![leave_request(false, 1)]],
            &waits,
            &poll_counts,
            &delay_calls,
        );
        let mut app = SensorApp::new(
            node,
            &BASE_POLICY,
            parts(
                wake,
                RecordingStatus { events: &status },
                NoOta,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .unwrap();
        block_on(app.initialize()).unwrap();
        block_on(app.step()).unwrap();
    }

    assert!(
        !diagnostics
            .borrow()
            .iter()
            .any(|event| matches!(event, DiagnosticEvent::JoinRetry { .. })),
        "a leave without rejoin must not start a new search in the same step"
    );
    assert!(
        !device.is_joined(),
        "diagnostics={:?}, polls={}, security={:?}",
        diagnostics.borrow().as_slice(),
        device.mac().poll_count(),
        device.bdb().zdo().aps().nwk().rx_security_stats(),
    );
    assert!(!store.load().unwrap().unwrap().commissioned);
    assert!(
        diagnostics
            .borrow()
            .contains(&DiagnosticEvent::LeaveRequested)
    );
}

#[test]
fn basic_reset_preserves_sleepy_network_credentials_and_commissioning() {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let original = commissioned_state(0x02);
    let mut store = CountingStore::with_state(original, &store_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, &BASE_POLICY);

    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake = RecordingWake::new(
            0,
            vec![vec![basic_reset_request(1)]],
            &waits,
            &poll_counts,
            &delay_calls,
        );
        let mut app = SensorApp::new(
            node,
            &BASE_POLICY,
            parts(
                wake,
                RecordingStatus { events: &status },
                NoOta,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .unwrap();
        block_on(app.initialize()).unwrap();
        block_on(app.step()).unwrap();
    }

    let persisted = store.load().unwrap().unwrap();
    assert!(device.is_joined());
    assert!(persisted.commissioned);
    assert_eq!(persisted.pan_id, original.pan_id);
    assert_eq!(persisted.network_key, original.network_key);
    assert!(
        persisted.tclk_counter_limit >= original.tclk_counter_limit,
        "receiving a secured Basic command may reserve a later counter floor,
         but must never erase or roll it back"
    );
    assert!(
        diagnostics
            .borrow()
            .contains(&DiagnosticEvent::BasicResetToFactoryDefaults)
    );
    assert!(
        !diagnostics
            .borrow()
            .contains(&DiagnosticEvent::LeaveRequested)
    );
}

#[test]
fn secure_rejoin_request_recovers_through_the_mock_parent() {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x02), &store_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, &BASE_POLICY);
    device.mac_mut().add_beacon(join_beacon(false));

    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake = RecordingWake::new(
            0,
            vec![vec![leave_request(true, 1), secured_rejoin_response(2)]],
            &waits,
            &poll_counts,
            &delay_calls,
        );
        let mut app = SensorApp::new(
            node,
            &BASE_POLICY,
            parts(
                wake,
                RecordingStatus { events: &status },
                NoOta,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .unwrap();
        block_on(app.initialize()).unwrap();
        block_on(app.step()).unwrap();
    }

    assert!(device.is_joined());
    assert_eq!(
        device.short_address(),
        NEW_SHORT.0,
        "diagnostics={:?}, polls={}, security={:?}",
        diagnostics.borrow().as_slice(),
        device.mac().poll_count(),
        device.bdb().zdo().aps().nwk().rx_security_stats(),
    );
    let persisted = store.load().unwrap().unwrap();
    assert!(persisted.commissioned);
    assert!(!persisted.rejoin_pending);
    assert_eq!(persisted.short_address, NEW_SHORT.0);
    assert!(
        diagnostics
            .borrow()
            .contains(&DiagnosticEvent::RejoinRequested)
    );
    assert!(diagnostics.borrow().iter().any(|event| matches!(
        event,
        DiagnosticEvent::SecureRejoinSucceeded { short_address }
            if *short_address == NEW_SHORT.0
    )));
}

#[test]
fn raw_ota_command_is_handled_before_generic_matching_and_activation_is_checkpointed() {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let load_calls = Cell::new(0);
    let seen_raw_command = Cell::new(false);
    let activated = Cell::new(0);
    let loads_at_handle = Cell::new(0);
    let checkpoint_before_activation = Cell::new(false);
    let mut store =
        CountingStore::with_state_and_loads(commissioned_state(0x03), &store_calls, &load_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, &BASE_POLICY);

    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake = RecordingWake::new(
            0,
            vec![vec![raw_ota_command(1)]],
            &waits,
            &poll_counts,
            &delay_calls,
        );
        let ota = RecordingOta {
            seen_raw_command: &seen_raw_command,
            activated: &activated,
            loads_at_handle: &loads_at_handle,
            checkpoint_before_activation: &checkpoint_before_activation,
            load_calls: &load_calls,
        };
        let mut app = SensorApp::new(
            node,
            &BASE_POLICY,
            parts(
                wake,
                RecordingStatus { events: &status },
                ota,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .unwrap();
        block_on(app.initialize()).unwrap();
        while waits
            .borrow()
            .last()
            .is_none_or(|wait| wait.sleep_depth == SleepDepth::Active)
        {
            assert!(waits.borrow().len() < 100, "{:?}", waits.borrow());
            block_on(app.step()).unwrap();
        }
        let waits = waits.borrow();
        let (last, fast) = waits.split_last().unwrap();
        // The OTA event (handled during the first poll) neither shortens nor
        // extends the restored-network window, and opens no window of its
        // own: the session is idle, so the slow poll follows on time.
        assert_eq!(
            fast.iter().map(|wait| wait.timeout_ms).sum::<u32>(),
            BASE_POLICY.restored_fast_ms,
            "{waits:?}"
        );
        assert_eq!(last.sleep_depth, BASE_POLICY.slow_sleep_depth);
    }

    assert!(
        seen_raw_command.get(),
        "diagnostics={:?}, polls={}, security={:?}",
        diagnostics.borrow().as_slice(),
        device.mac().poll_count(),
        device.bdb().zdo().aps().nwk().rx_security_stats(),
    );
    assert_eq!(activated.get(), 1);
    assert!(checkpoint_before_activation.get());
    assert_eq!(
        waits.borrow().last().unwrap().sleep_depth,
        SleepDepth::Retention
    );
    assert!(!diagnostics.borrow().iter().any(|event| matches!(
        event,
        DiagnosticEvent::UnhandledCommand {
            cluster_id,
            command_id: 0x77,
            ..
        } if *cluster_id == ClusterId::OTA_UPGRADE.0
    )));
}

fn check_ota_activation_checkpoints(trigger: ActivationTrigger) {
    for failure in [
        None,
        Some(CheckpointFailure::Load),
        Some(CheckpointFailure::Store),
    ] {
        let waits = RefCell::new(Vec::new());
        let poll_counts = RefCell::new(Vec::new());
        let delay_calls = Cell::new(0);
        let environment_samples = Cell::new(0);
        let battery_samples = Cell::new(0);
        let heartbeats = Cell::new(0);
        let diagnostics = RefCell::new(Vec::new());
        let status = RefCell::new(Vec::new());
        let store_calls = Cell::new(0);
        let fault = Cell::new(None);
        let requested = Cell::new(false);
        let activated = Cell::new(0);
        let limit_before = Cell::new(0);
        let mut store = CountingStore::with_state(commissioned_state(0x02), &store_calls);
        store.checkpoint_failure = Some(&fault);
        let mut profile = test_profile();
        let mut device = test_device(&profile, &BASE_POLICY);
        // The pause before the reset polls the clock.
        device.mac_mut().set_clock_step_us(1_000);
        {
            let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
            let batches = if trigger == ActivationTrigger::Event {
                vec![vec![raw_ota_command(1)]]
            } else {
                Vec::new()
            };
            let wake = RecordingWake::new(0, batches, &waits, &poll_counts, &delay_calls);
            let ota = CheckpointOta {
                trigger,
                failure,
                fault: &fault,
                requested: &requested,
                activated: &activated,
                limit_before: &limit_before,
            };
            let mut app = SensorApp::new(
                node,
                &BASE_POLICY,
                parts(
                    wake,
                    RecordingStatus { events: &status },
                    ota,
                    &environment_samples,
                    &battery_samples,
                    &heartbeats,
                    &diagnostics,
                ),
            )
            .unwrap();
            block_on(app.initialize()).unwrap();
            let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                block_on(app.step()).unwrap();
            }));
            assert!(
                requested.get(),
                "{trigger:?}/{failure:?} must reach activation intent"
            );
            assert_eq!(fault.get(), None, "the selected fault must actually fire");
            if failure.is_some() {
                let reset = result.expect_err("checkpoint failure must end the lifecycle");
                assert_eq!(
                    reset.downcast_ref::<String>().map(String::as_str),
                    Some("reset with cause 0x50000000"),
                    "a storage error restarts the sensor"
                );
                assert!(heartbeats.get() > 1_000, "after a supervised pause");
                assert_eq!(activated.get(), 0);
                assert!(
                    diagnostics
                        .borrow()
                        .contains(&DiagnosticEvent::SecurityFailure(
                            SecurityStoreError::Hardware
                        ))
                );
                assert_eq!(status.borrow().last(), Some(&SensorStatus::Fault));
            } else {
                assert!(result.is_ok());
                assert_eq!(activated.get(), 1);
            }
        }
        let persisted = store.load().unwrap().unwrap();
        assert!(persisted.commissioned);
        assert_eq!(persisted.network_key, NETWORK_KEY);
        if failure.is_some() {
            assert_eq!(persisted.global_counter_limit, limit_before.get());
            assert_eq!(
                device.bdb().zdo().nwk().nib().outgoing_frame_counter_limit,
                limit_before.get(),
                "a failed checkpoint must not release a new live reservation"
            );
        }
        let mut rebooted = test_device(&profile, &BASE_POLICY);
        let mut node = ZigbeeNode::new(&mut rebooted, &mut store, &mut profile);
        block_on(node.start_or_resume()).unwrap();
        assert!(
            node.device().bdb().zdo().nwk().nib().outgoing_frame_counter
                >= persisted.global_counter_limit,
            "reboot must skip the entire old reservation after {trigger:?}/{failure:?}"
        );
    }
}

#[test]
fn ota_event_activation_requires_successful_security_checkpoint() {
    check_ota_activation_checkpoints(ActivationTrigger::Event);
}

#[test]
fn ota_service_activation_requires_successful_security_checkpoint() {
    check_ota_activation_checkpoints(ActivationTrigger::Service);
}

#[test]
fn no_status_omits_blink_deadlines_and_delays_across_rollover() {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::empty(&store_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, &NO_STATUS_POLICY);

    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake = RecordingWake::new(
            u32::MAX - 50,
            Vec::new(),
            &waits,
            &poll_counts,
            &delay_calls,
        );
        let mut app = SensorApp::new(
            node,
            &NO_STATUS_POLICY,
            parts(
                wake,
                NoStatus,
                NoOta,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .expect("zero status timings are valid without a status sink");
        block_on(app.initialize()).unwrap();
        block_on(app.step()).unwrap();
    }

    assert_eq!(
        waits.borrow().as_slice(),
        &[WaitRequest {
            timeout_ms: 100,
            sleep_depth: SleepDepth::Retention,
        }],
        "an unjoined sensor sleeps at the steady-state depth between attempts"
    );
    assert_eq!(delay_calls.get(), 0);
    assert_eq!(
        diagnostics
            .borrow()
            .iter()
            .filter(|event| matches!(event, DiagnosticEvent::CommissioningFailed { .. }))
            .count(),
        2,
        "the retry deadline must still expire correctly across u32 rollover"
    );
}

/// Everything a scripted unjoined/leave scenario recorded.
struct Scenario {
    waits: Vec<WaitRequest>,
    poll_counts: Vec<u32>,
    delay_calls: u32,
    diagnostics: Vec<DiagnosticEvent>,
    status: Vec<SensorStatus>,
    joined: bool,
    commissioned: Option<bool>,
}

impl Scenario {
    fn count(&self, predicate: impl Fn(&DiagnosticEvent) -> bool) -> usize {
        self.diagnostics
            .iter()
            .filter(|event| predicate(event))
            .count()
    }

    fn backoffs(&self) -> Vec<u32> {
        self.diagnostics
            .iter()
            .filter_map(|event| match event {
                DiagnosticEvent::JoinBackoff { delay_ms } => Some(*delay_ms),
                _ => None,
            })
            .collect()
    }

    fn attempts(&self) -> usize {
        self.count(|event| matches!(event, DiagnosticEvent::JoinRetry { .. }))
    }
}

/// Script for [`run_scenario`].
struct Script {
    policy: &'static SensorPolicy,
    stored: Option<PersistentSecurityState>,
    start_ms: u32,
    batches: Vec<Vec<MacFrame>>,
    reasons: Vec<(usize, WakeReason)>,
    /// Offer a permit-join beacon and successful association response, so
    /// any network search the app starts would succeed.
    beacon: bool,
    /// Frames the parent already holds before the cold start.
    preload: Vec<MacFrame>,
    /// Data transmissions that fail (no ACK) before any succeeds.
    tx_failures: u32,
    steps: usize,
    /// Emulate a reset-on-wake platform: each iteration's sleep is taken by
    /// the platform (time advances by the request) and the app resumes with
    /// `resume_after_timer_wake` instead of returning from `wait`.
    reset_on_wake: bool,
}

impl Script {
    fn new(policy: &'static SensorPolicy, steps: usize) -> Self {
        Self {
            policy,
            stored: None,
            start_ms: 0,
            batches: Vec::new(),
            reasons: Vec::new(),
            beacon: false,
            preload: Vec::new(),
            tx_failures: 0,
            steps,
            reset_on_wake: false,
        }
    }
}

fn run_scenario<A: sensor_sed_app::UserActionPolicy, const MODULUS: u64>(
    script: Script,
    actions: A,
) -> Scenario {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = match script.stored {
        Some(state) => CountingStore::with_state(state, &store_calls),
        None => CountingStore::empty(&store_calls),
    };
    let mut profile = test_profile();
    let mut device = test_device(&profile, script.policy);
    if script.beacon {
        let mac = device.bdb_mut().zdo_mut().aps_mut().nwk_mut().mac_mut();
        mac.add_beacon(join_beacon(true));
        mac.set_associate_response(MlmeAssociateConfirm {
            short_address: OLD_SHORT,
            status: AssociationStatus::Success,
        });
    }
    for frame in script.preload {
        device.mac_mut().enqueue_poll_response(frame);
    }
    device.mac_mut().set_tx_failures(script.tx_failures);

    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let mut wake: RecordingWake<'_, MODULUS> = RecordingWake::new(
            script.start_ms,
            script.batches,
            &waits,
            &poll_counts,
            &delay_calls,
        );
        wake.reasons = script.reasons;
        let mut app = SensorApp::new(
            node,
            script.policy,
            parts_with(
                wake,
                RecordingStatus { events: &status },
                NoOta,
                actions,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .expect("valid scenario policy");
        block_on(app.initialize()).unwrap();
        for _ in 0..script.steps {
            if script.reset_on_wake {
                block_on(app.resume_after_timer_wake()).unwrap();
            } else {
                block_on(app.step()).unwrap();
            }
        }
    }

    let joined = device.is_joined();
    Scenario {
        waits: waits.into_inner(),
        poll_counts: poll_counts.into_inner(),
        delay_calls: delay_calls.get(),
        diagnostics: diagnostics.into_inner(),
        status: status.into_inner(),
        joined,
        commissioned: store.load().unwrap().map(|state| state.commissioned),
    }
}

const ONE_MINUTE: WaitRequest = WaitRequest {
    timeout_ms: 60_000,
    sleep_depth: SleepDepth::Retention,
};

#[test]
fn leave_without_rejoin_waits_for_the_button_then_the_button_commissions() {
    let mut script = Script::new(&BASE_POLICY, 5);
    script.stored = Some(commissioned_state(0x02));
    script.beacon = true;
    // Wait 0 delivers the leave; waits 1-2 sleep; wait 3 is a button press
    // and queues the Transport-Key for the button-started join.
    script.batches = vec![
        vec![leave_request(false, 1)],
        Vec::new(),
        Vec::new(),
        vec![transport_key_frame()],
    ];
    script.reasons = vec![(3, WakeReason::Button)];

    let before_button = run_scenario::<_, { 1 << 32 }>(
        Script {
            steps: 3,
            batches: vec![vec![leave_request(false, 1)]],
            reasons: Vec::new(),
            stored: Some(commissioned_state(0x02)),
            ..Script::new(&BASE_POLICY, 3)
        }
        .with_beacon(),
        sensor_sed_app::JoinOnlyAction,
    );
    assert!(!before_button.joined);
    assert_eq!(before_button.commissioned, Some(false));
    assert!(
        before_button
            .diagnostics
            .contains(&DiagnosticEvent::WaitingForButton)
    );
    assert_eq!(
        before_button.attempts(),
        0,
        "a joinable network is in range, but an explicit leave must not search: {:?}",
        before_button.diagnostics
    );
    assert!(before_button.backoffs().is_empty());
    assert_eq!(&before_button.waits[1..], &[ONE_MINUTE, ONE_MINUTE]);

    let pressed = run_scenario::<_, { 1 << 32 }>(script, sensor_sed_app::JoinOnlyAction);
    assert!(pressed.joined, "diagnostics={:?}", pressed.diagnostics);
    assert_eq!(
        pressed.count(|event| *event == DiagnosticEvent::ButtonJoin),
        1
    );
    assert_eq!(pressed.attempts(), 0, "the press joins directly");
}

impl Script {
    fn with_beacon(mut self) -> Self {
        self.beacon = true;
        self
    }
}

#[test]
fn leave_without_a_button_action_falls_back_to_the_bounded_backoff() {
    let mut script = Script::new(&BASE_POLICY, 1).with_beacon();
    script.stored = Some(commissioned_state(0x02));
    script.batches = vec![vec![leave_request(false, 1)]];
    let left = run_scenario::<_, { 1 << 32 }>(script, NoUserAction);
    assert!(!left.joined);
    assert!(
        !left
            .diagnostics
            .contains(&DiagnosticEvent::WaitingForButton)
    );
    assert_eq!(left.backoffs(), vec![100]);
    assert_eq!(left.attempts(), 0, "no immediate rejoin after the leave");
}

#[test]
fn unjoined_backoff_doubles_sleeps_and_blinks_only_during_attempts() {
    let unjoined = run_scenario::<_, { 1 << 32 }>(Script::new(&BASE_POLICY, 5), NoUserAction);
    assert!(!unjoined.joined);
    assert_eq!(unjoined.backoffs(), vec![100, 200, 400, 800, 1_600, 3_200]);
    assert_eq!(
        unjoined.waits,
        [100, 200, 400, 800, 1_600]
            .map(|timeout_ms| WaitRequest {
                timeout_ms,
                sleep_depth: SleepDepth::Retention,
            })
            .to_vec(),
        "no Active waits and no idle wakeups between attempts"
    );
    // Cold start plus one attempt per expired backoff, each with exactly
    // one double blink (on, gap, on delays).
    assert_eq!(unjoined.attempts(), 5);
    let blinks = unjoined
        .status
        .iter()
        .filter(|status| **status == SensorStatus::Joining { on: true })
        .count();
    assert_eq!(blinks, 2 * 6);
    assert_eq!(unjoined.delay_calls, 3 * 6);
}

#[test]
fn reset_on_wake_resume_finishes_the_slept_iteration_without_a_new_wait() {
    let mut script = Script::new(&BASE_POLICY, 5);
    script.reset_on_wake = true;
    let resumed = run_scenario::<_, { 1 << 32 }>(script, NoUserAction);
    assert!(!resumed.joined);
    assert!(resumed.waits.is_empty(), "the platform owned every sleep");
    // Each resumed timer wake charges the whole backoff chunk, so it
    // makes exactly the attempt `step` would have made after its wait.
    assert_eq!(resumed.backoffs(), vec![100, 200, 400, 800, 1_600, 3_200]);
    assert_eq!(resumed.attempts(), 5);
}

#[test]
fn reset_on_wake_resume_polls_a_joined_parent_and_requires_initialization() {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x02), &store_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, &BASE_POLICY);

    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake = RecordingWake::new(0, Vec::new(), &waits, &poll_counts, &delay_calls);
        let mut app = SensorApp::new(
            node,
            &BASE_POLICY,
            parts(
                wake,
                RecordingStatus { events: &status },
                NoOta,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .unwrap();
        assert_eq!(
            block_on(app.resume_after_timer_wake()),
            Err(SensorLifecycleError::NotInitialized)
        );
        block_on(app.initialize()).unwrap();
        block_on(app.resume_after_timer_wake()).unwrap();
    }

    assert!(device.is_joined());
    assert!(waits.borrow().is_empty());
    assert!(device.mac().poll_count() > 0, "the slept poll is serviced");
}

#[test]
fn unjoined_backoff_caps_at_thirty_minutes_in_bounded_sleeps_across_rollover() {
    const POLICY: SensorPolicy = SensorPolicy {
        join_retry_ms: 15_000,
        ..BASE_POLICY
    };
    // An 18-bit millisecond counter (262 s) wraps many times over the
    // backoff, like the TLSR8258 24 MHz Timer0 (179 s).
    let unjoined = run_scenario::<_, { 1 << 18 }>(Script::new(&POLICY, 100), NoUserAction);
    assert!(
        unjoined
            .waits
            .iter()
            .all(|wait| wait.timeout_ms <= 60_000 && wait.sleep_depth == SleepDepth::Retention)
    );
    assert_eq!(
        unjoined.backoffs(),
        vec![
            15_000, 30_000, 60_000, 120_000, 240_000, 480_000, 960_000, 1_800_000, 1_800_000,
            1_800_000
        ]
    );
    // 93 one-minute-or-shorter sleeps cover the first nine delays exactly;
    // the remaining seven are part of the tenth.
    assert_eq!(unjoined.attempts(), 9);
    let slept: u64 = unjoined
        .waits
        .iter()
        .map(|wait| u64::from(wait.timeout_ms))
        .sum();
    let scheduled: u64 = unjoined.backoffs()[..9]
        .iter()
        .map(|delay| u64::from(*delay))
        .sum();
    assert_eq!(slept - scheduled, 7 * 60_000);
}

#[test]
fn button_press_resets_the_backoff_and_tries_immediately() {
    let mut script = Script::new(&BASE_POLICY, 5);
    // Waits 0..2 consume 100, 200, 400 ms backoffs; wait 3 (800 ms) is
    // interrupted by the button.
    script.reasons = vec![(3, WakeReason::Button)];
    let pressed = run_scenario::<_, { 1 << 32 }>(script, sensor_sed_app::JoinOnlyAction);
    assert!(!pressed.joined);
    assert_eq!(
        pressed.count(|event| *event == DiagnosticEvent::ButtonJoin),
        1
    );
    assert_eq!(pressed.backoffs(), vec![100, 200, 400, 800, 100, 200]);
    assert_eq!(pressed.waits[4].timeout_ms, 100);
}

#[test]
fn toggle_join_leave_stays_factory_new_until_the_next_press() {
    let mut script = Script::new(&BASE_POLICY, 6).with_beacon();
    script.stored = Some(commissioned_state(0x02));
    script.reasons = vec![(1, WakeReason::Button)];
    let left = run_scenario::<_, { 1 << 32 }>(script, sensor_sed_app::ToggleJoinAction);
    assert!(!left.joined, "diagnostics={:?}", left.diagnostics);
    assert_eq!(left.commissioned, Some(false));
    assert!(left.diagnostics.contains(&DiagnosticEvent::ButtonLeave));
    assert!(
        left.diagnostics
            .contains(&DiagnosticEvent::WaitingForButton)
    );
    assert_eq!(left.attempts(), 0, "{:?}", left.diagnostics);
    assert!(left.waits[2..].iter().all(|wait| *wait == ONE_MINUTE));
}

#[test]
fn timed_fast_poll_window_does_not_recur_after_counter_rollover() {
    let mut script = Script::new(&BASE_POLICY, 200);
    script.stored = Some(commissioned_state(0x01));
    // Marks wrap every 99.95 s. The slow polls land on whole seconds after
    // the 60 s sample, so at t = 100 s the counter reads 50 ms after the
    // restored fast-poll start; a window that is never cleared reopens there.
    let resumed = run_scenario::<_, 99_950>(script, NoUserAction);
    assert!(resumed.joined);
    let first_slow = resumed
        .waits
        .iter()
        .position(|wait| wait.timeout_ms == BASE_POLICY.slow_poll_ms)
        .expect("restored fast poll ends");
    assert!(
        resumed.waits[first_slow..]
            .iter()
            .all(|wait| wait.timeout_ms > BASE_POLICY.fast_poll_ms
                && wait.sleep_depth == SleepDepth::Retention),
        "fast poll restarted after rollover: {:?}",
        &resumed.waits[first_slow..]
    );
    assert_eq!(
        resumed.count(|event| matches!(event, DiagnosticEvent::FastPollStopped { .. })),
        1
    );
}

#[test]
fn activity_wake_polls_the_parent_only_when_the_poll_is_due() {
    const AT: usize = 40;
    let mut script = Script::new(&BASE_POLICY, AT + 3);
    script.stored = Some(commissioned_state(0x01));
    script.reasons = vec![(AT, WakeReason::Activity)];
    let resumed = run_scenario::<_, { 1 << 32 }>(script, NoUserAction);
    assert!(resumed.joined);
    assert_eq!(resumed.waits[AT].timeout_ms, BASE_POLICY.slow_poll_ms);
    assert_eq!(
        resumed.poll_counts[AT + 1],
        resumed.poll_counts[AT],
        "a skipped sleep must not send an extra Data Request"
    );
    assert!(
        resumed.poll_counts[AT + 2] > resumed.poll_counts[AT + 1],
        "the following timer wake polls normally"
    );
}

type PlantProfile = DeviceProfile<PlantSensor>;

/// Product-style plant measurement: records which trigger the lifecycle
/// used and writes a soil reading through the profile.
struct RecordingPlantMeasurement<'a> {
    triggers: &'a RefCell<Vec<SampleTrigger>>,
}

impl SensorMeasurement<PlantProfile> for RecordingPlantMeasurement<'_> {
    async fn measure<D: Diagnostics>(
        &mut self,
        profile: &mut PlantProfile,
        trigger: SampleTrigger,
        diagnostics: &mut D,
    ) {
        self.triggers.borrow_mut().push(trigger);
        profile.component_mut().update_soil_moisture(4_200);
        diagnostics.record(DiagnosticEvent::Measurement {
            cluster_id: ClusterId::SOIL_MOISTURE.0,
            value: 4_200,
        });
    }
}

#[test]
fn plant_profile_measurement_receives_cold_start_and_periodic_triggers() {
    const PLANT_POLICY: SensorPolicy = SensorPolicy {
        sample_interval_ms: 1_000,
        ..BASE_POLICY
    };
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let triggers = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x01), &store_calls);
    let mut profile = DeviceProfile::new(
        1,
        0x0104,
        DeviceId::SIMPLE_SENSOR,
        PlantSensor::new(
            TemperatureRange {
                min_centi_celsius: -4_000,
                max_centi_celsius: 8_500,
            },
            0xFFFE,
            PlantSensorReporting::default(),
        )
        .without_illuminance()
        .with_battery(BatteryDescriptor {
            size: 10,
            quantity: 1,
            rated_voltage_100mv: 30,
        }),
    );
    let mut device = ZigbeeDevice::builder(MockMac::new(LOCAL_IEEE))
        .endpoint(
            profile.endpoint(),
            profile.profile_id(),
            profile.device_id(),
            |endpoint| profile.configure_endpoint(endpoint),
        )
        .power_mode(PLANT_POLICY.power_mode())
        .automatic_polling(false)
        .build();
    device.bdb_mut().initialize().expect("BDB initialize");

    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake: RecordingWake<'_> =
            RecordingWake::new(0, Vec::new(), &waits, &poll_counts, &delay_calls);
        let mut app = SensorApp::new(
            node,
            &PLANT_POLICY,
            SensorSedParts {
                wake,
                status: NoStatus,
                environment: RecordingPlantMeasurement {
                    triggers: &triggers,
                },
                battery: CountingBattery {
                    samples: &battery_samples,
                },
                ota: NoOta,
                actions: NoUserAction,
                supervisor: RecordingSupervisor {
                    heartbeats: &heartbeats,
                },
                diagnostics: RecordingDiagnostics {
                    events: &diagnostics,
                },
            },
        )
        .expect("construct plant sensor app");
        block_on(app.initialize()).expect("initialize");
        for _ in 0..200 {
            if triggers.borrow().len() >= 3 {
                break;
            }
            block_on(app.step()).expect("step");
        }
    }

    let triggers = triggers.borrow();
    assert_eq!(triggers.first(), Some(&SampleTrigger::ColdStart));
    assert!(
        triggers[1..]
            .iter()
            .all(|trigger| *trigger == SampleTrigger::Periodic)
    );
    assert_eq!(triggers.len(), 3, "periodic samples must follow");
    assert_eq!(battery_samples.get() as usize, triggers.len());
    assert_eq!(
        profile
            .component()
            .soil_moisture()
            .attributes()
            .get(zigbee_zcl::clusters::soil_moisture::ATTR_MEASURED_VALUE),
        Some(&zigbee_zcl::data_types::ZclValue::U16(4_200))
    );
    assert!(diagnostics.borrow().iter().any(|event| matches!(
        event,
        DiagnosticEvent::Measurement {
            cluster_id: 0x0408,
            value: 4_200
        }
    )));
}

/// A commissioned sensor that keeps failing its rejoin keeps its network
/// (`secure_rejoin_failure_limit = 0`), sleeps at the slow depth between
/// attempts, and spaces them on the jittered exponential backoff capped at
/// the product's `join_retry_max_ms`.
static NEVER_GIVE_UP_POLICY: SensorPolicy = SensorPolicy {
    join_retry_ms: 6_000,
    secure_rejoin_failure_limit: 0,
    recovery: sensor_sed_app::RecoveryPolicy {
        join_retry_max_ms: 24_000,
        join_retry_jitter_pct: 25,
        ..DETERMINISTIC_RECOVERY
    },
    ..BASE_POLICY
};

#[test]
fn failed_rejoins_keep_the_network_and_sleep_on_the_jittered_capped_backoff() {
    let mut stored = commissioned_state(0x02);
    stored.rejoin_pending = true;
    let mut script = Script::new(&NEVER_GIVE_UP_POLICY, 12);
    script.stored = Some(stored);
    let lost = run_scenario::<_, { 1 << 32 }>(script, NoUserAction);

    assert!(!lost.joined);
    assert_eq!(lost.commissioned, Some(true), "the network is kept");
    assert_eq!(
        lost.count(|event| matches!(
            event,
            DiagnosticEvent::SecureRejoinLimitReached { .. }
                | DiagnosticEvent::FactoryResetFailed { .. }
                | DiagnosticEvent::JoinedOrResumed { .. }
        )),
        0,
        "{:?}",
        lost.diagnostics
    );

    let backoffs = lost.backoffs();
    assert!(backoffs.len() >= 5, "{backoffs:?}");
    let nominal = [6_000u32, 12_000, 24_000, 24_000, 24_000, 24_000];
    for (delay, nominal) in backoffs.iter().zip(nominal) {
        assert!(
            *delay <= nominal && *delay >= nominal - nominal / 4,
            "delay {delay} outside the 25 % jitter below {nominal}: {backoffs:?}"
        );
    }
    assert!(
        backoffs.windows(2).any(|pair| pair[0] != pair[1]) || backoffs[0] != nominal[0],
        "jitter must actually vary the schedule: {backoffs:?}"
    );
    // Every failure was counted, and every wait between the attempts is a
    // radio-off sleep at the slow depth that never exceeds the backoff.
    assert_eq!(
        lost.count(|event| matches!(event, DiagnosticEvent::SecureRejoinPending { .. })),
        backoffs.len()
    );
    assert!(
        lost.waits
            .iter()
            .all(|wait| wait.sleep_depth == SleepDepth::Retention && wait.timeout_ms <= 24_000),
        "{:?}",
        lost.waits
    );
    assert_eq!(
        lost.waits.iter().map(|wait| wait.timeout_ms).sum::<u32>(),
        backoffs[..lost.waits.len().min(backoffs.len())]
            .iter()
            .sum::<u32>(),
        "the device sleeps the whole backoff, not polls through it"
    );
}

/// Pending protocol work may keep the chip awake only for `max_active_ms`;
/// afterwards it sleeps at its normal depth, and persisting work earns
/// parent-loss strikes until the staged rejoin starts. The failed rejoin
/// keeps the network and continues on the sleeping backoff.
static BOUNDED_ACTIVE_POLICY: SensorPolicy = SensorPolicy {
    fast_sleep_depth: SleepDepth::Idle,
    secure_rejoin_failure_limit: 0,
    join_retry_ms: 6_000,
    recovery: sensor_sed_app::RecoveryPolicy {
        parent_loss_strikes: 3,
        max_active_ms: 50,
        ..DETERMINISTIC_RECOVERY
    },
    ..BASE_POLICY
};

#[test]
fn pending_work_is_bounded_and_persisting_work_starts_the_rejoin() {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x03), &store_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, &BOUNDED_ACTIVE_POLICY);
    let pending_from;

    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake = RecordingWake::new(0, Vec::new(), &waits, &poll_counts, &delay_calls);
        let mut app = SensorApp::new(
            node,
            &BOUNDED_ACTIVE_POLICY,
            parts(
                wake,
                RecordingStatus { events: &status },
                NoOta,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .unwrap();
        block_on(app.initialize()).unwrap();
        // Let the restored fast-poll window expire.
        for _ in 0..20 {
            block_on(app.step()).unwrap();
        }
        assert!(app.device().is_joined());
        assert!(
            waits
                .borrow()
                .iter()
                .all(|wait| wait.sleep_depth != SleepDepth::Active)
        );
        // An acknowledged unicast whose APS ACK never comes back.
        assert!(
            app.device_mut()
                .bdb_mut()
                .zdo_mut()
                .aps_mut()
                .register_ack_pending(0x77, 0x0000, &[0, 1, 2])
                .is_some()
        );
        pending_from = waits.borrow().len();
        for _ in 0..40 {
            block_on(app.step()).unwrap();
        }
    }

    let waits = waits.into_inner();
    let diagnostics = diagnostics.into_inner();
    let after = &waits[pending_from..];
    // Only an APS ACK is outstanding: the fast cadence polls for it, but the
    // chip light-sleeps between polls at the fast-poll depth.
    let fast: Vec<_> = after
        .iter()
        .take_while(|wait| wait.timeout_ms == BOUNDED_ACTIVE_POLICY.fast_poll_ms)
        .collect();
    assert!(!fast.is_empty(), "pending work first gets the fast cadence");
    assert!(
        fast.iter()
            .all(|wait| wait.sleep_depth == BOUNDED_ACTIVE_POLICY.fast_sleep_depth),
        "an ACK-only wait sleeps at the fast-poll depth: {after:?}"
    );
    assert!(
        fast.iter().map(|wait| wait.timeout_ms).sum::<u32>() <= 50 + 10,
        "but no longer than max_active_ms: {after:?}"
    );
    assert!(
        after
            .iter()
            .all(|wait| wait.sleep_depth != SleepDepth::Active),
        "an ACK wait never forces the chip awake: {after:?}"
    );
    assert!(
        diagnostics
            .iter()
            .any(|event| matches!(event, DiagnosticEvent::ParentLossSuspected { strikes: 3 })),
        "{diagnostics:?}"
    );
    assert!(
        diagnostics
            .iter()
            .any(|event| matches!(event, DiagnosticEvent::SecureRejoinFailed { .. })),
        "the strikes started a real rejoin: {diagnostics:?}"
    );
    assert!(!device.is_joined());
    let persisted = store.load().unwrap().unwrap();
    assert!(persisted.commissioned, "the network is kept");
    assert!(
        !diagnostics
            .iter()
            .any(|event| matches!(event, DiagnosticEvent::SecureRejoinLimitReached { .. }))
    );
    assert_eq!(
        waits.last().unwrap().sleep_depth,
        SleepDepth::Retention,
        "the lost device sleeps on the backoff"
    );
}

/// Environmental component with a Poll Control server, as a product that
/// fits one composes it.
struct PolledEnvironment {
    inner: TemperatureHumidityBattery,
    poll_control: PollControlCluster,
}

impl ProfileComponent for PolledEnvironment {
    fn configure_endpoint(&self, endpoint: EndpointBuilder) -> EndpointBuilder {
        self.inner
            .configure_endpoint(endpoint)
            .cluster_server(ClusterId::POLL_CONTROL)
    }

    fn collect_clusters<'a>(
        &'a mut self,
        endpoint: u8,
        clusters: &mut ApplicationClusters<'a>,
    ) -> Result<(), ProfileError> {
        self.inner.collect_clusters(endpoint, clusters)?;
        clusters
            .push(ClusterRef {
                endpoint,
                cluster: &mut self.poll_control,
            })
            .map_err(|_| ProfileError::TooManyClusters)
    }

    fn expected_report_cluster_ids(&self, out: &mut ExpectedReportClusters) {
        self.inner.expected_report_cluster_ids(out);
    }

    fn configure_default_reporting<M: MacDriver, R: zigbee_runtime::role::DeviceRole>(
        &self,
        endpoint: u8,
        device: &mut ZigbeeDevice<M, R>,
    ) -> Result<(), ProfileError> {
        self.inner.configure_default_reporting(endpoint, device)
    }
}

impl sensor_sed_app::NonOtaComponent for PolledEnvironment {}

impl sensor_sed_app::EnvironmentSink for PolledEnvironment {
    fn update_environment(&mut self, measurement: TemperatureHumidityMeasurement) {
        self.inner.update_environment(measurement);
    }

    fn update_battery(&mut self, measurement: BatteryMeasurement) {
        self.inner.update_battery(measurement);
    }

    fn poll_control_mut(&mut self) -> Option<&mut PollControlCluster> {
        Some(&mut self.poll_control)
    }
}

const POLL_CONTROL_CONFIG: PollControlConfig = PollControlConfig {
    check_in_interval: 40,
    long_poll_interval: 8,
    short_poll_interval: 1,
    fast_poll_timeout: 8,
    check_in_interval_min: 0,
    long_poll_interval_min: 4,
    fast_poll_timeout_max: 40,
    long_poll_interval_max: 40,
    check_in_response_timeout: 4,
};

fn poll_control_frame(command_id: u8, payload: &[u8], frame_counter: u32) -> MacFrame {
    let frame_control = ZclFrameHeader::build_frame_control(
        ZclFrameType::ClusterSpecific,
        false,
        ClusterDirection::ClientToServer,
        true,
    );
    zcl_data_frame(
        ClusterId::POLL_CONTROL,
        frame_control,
        frame_counter as u8,
        command_id,
        payload,
        frame_counter,
    )
}

/// The Poll Control server drives the joined cadence: its LongPollInterval
/// and ShortPollInterval replace the policy's, a Check-in opens the response
/// window, Check-in Response starts the requested fast poll, Fast Poll Stop
/// ends it, and SetLongPollInterval changes the slow cadence.
#[test]
fn poll_control_server_drives_check_in_and_fast_poll() {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x03), &store_calls);
    let mut profile = DeviceProfile::new(
        1,
        0x0104,
        DeviceId::TEMPERATURE_SENSOR,
        PolledEnvironment {
            inner: TemperatureHumidityBattery::new(
                TemperatureRange {
                    min_centi_celsius: -4_000,
                    max_centi_celsius: 12_500,
                },
                BatteryDescriptor {
                    size: 4,
                    quantity: 2,
                    rated_voltage_100mv: 15,
                },
                EnvironmentalReporting::default(),
            ),
            poll_control: PollControlCluster::with_config(POLL_CONTROL_CONFIG),
        },
    );
    let mut device = test_device(&profile, &BASE_POLICY);
    let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
    let wake = RecordingWake::new(0, Vec::new(), &waits, &poll_counts, &delay_calls);
    let mut app = SensorApp::new(
        node,
        &BASE_POLICY,
        parts(
            wake,
            RecordingStatus { events: &status },
            NoOta,
            &environment_samples,
            &battery_samples,
            &heartbeats,
            &diagnostics,
        ),
    )
    .unwrap();
    block_on(app.initialize()).unwrap();
    let step_until = |app: &mut SensorApp<'_, _, _, _, _>, wanted: u32, limit: usize| {
        for _ in 0..limit {
            block_on(app.step()).unwrap();
            if waits.borrow().last().map(|wait| wait.timeout_ms) == Some(wanted) {
                return;
            }
        }
        panic!("no {wanted} ms wait in {:?}", waits.borrow());
    };

    // Long poll 8 qs replaces the policy's 1 s slow poll.
    step_until(&mut app, 2_000, 20);
    let tx_before = app.device().mac().tx_history().len();
    // The 10 s check-in transmits and opens the 1 s response window at the
    // 1 qs short poll.
    step_until(&mut app, 250, 10);
    assert!(app.device().mac().tx_history().len() > tx_before);
    let opened = waits.borrow().len();
    step_until(&mut app, 2_000, 10);
    let window: u32 = waits.borrow()[opened - 1..waits.borrow().len() - 1]
        .iter()
        .map(|wait| wait.timeout_ms)
        .sum();
    assert_eq!(window, 1_000, "{:?}", waits.borrow());

    // Check-in Response: fast poll for 8 qs.
    app.device_mut()
        .mac_mut()
        .enqueue_poll_response(poll_control_frame(0x00, &[1, 8, 0], 0x40));
    step_until(&mut app, 250, 3);
    let started = waits.borrow().len();
    step_until(&mut app, 2_000, 20);
    let window: u32 = waits.borrow()[started - 1..waits.borrow().len() - 1]
        .iter()
        .map(|wait| wait.timeout_ms)
        .sum();
    assert!((1_750..=2_000).contains(&window), "{:?}", waits.borrow());

    // A long fast poll is cut short by Fast Poll Stop.
    app.device_mut()
        .mac_mut()
        .enqueue_poll_response(poll_control_frame(0x00, &[1, 40, 0], 0x41));
    step_until(&mut app, 250, 3);
    app.device_mut()
        .mac_mut()
        .enqueue_poll_response(poll_control_frame(0x01, &[], 0x42));
    step_until(&mut app, 2_000, 3);

    // SetLongPollInterval 3 s; 61 s is above the product maximum.
    app.device_mut()
        .mac_mut()
        .enqueue_poll_response(poll_control_frame(0x02, &12u32.to_le_bytes(), 0x43));
    step_until(&mut app, 3_000, 3);
    app.device_mut()
        .mac_mut()
        .enqueue_poll_response(poll_control_frame(0x02, &244u32.to_le_bytes(), 0x44));
    let refused = waits.borrow().len();
    for _ in 0..12 {
        block_on(app.step()).unwrap();
    }
    // Nothing but the 3 s long poll, cut where a Check-in is due, and the
    // check-in response windows (250 ms).
    assert!(
        waits.borrow()[refused..]
            .iter()
            .all(|wait| wait.timeout_ms <= 3_000),
        "{:?}",
        &waits.borrow()[refused..]
    );
}

// ---------------------------------------------------------------------------
// Keep-awake bounds and the anomaly record
// ---------------------------------------------------------------------------

/// OTA lifecycle whose session never finishes on its own (a server that
/// keeps answering WAIT_FOR_DATA, or a lost block response).
struct StuckOta<'a> {
    active: &'a Cell<bool>,
    aborts: &'a Cell<u32>,
}

impl<M, S, P> OtaLifecycle<M, S, P> for StuckOta<'_>
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
{
    const ENABLED: bool = true;

    fn is_active(&self, _profile: &P) -> bool {
        self.active.get()
    }

    fn next_deadline_ms(&self, _profile: &P) -> Option<u32> {
        None
    }

    async fn handle_event(
        &mut self,
        _node: &mut ZigbeeNode<'_, M, S, P>,
        _event: &StackEvent,
    ) -> OtaEventOutcome {
        OtaEventOutcome::NotHandled
    }

    async fn service(
        &mut self,
        _node: &mut ZigbeeNode<'_, M, S, P>,
        _elapsed_secs: u16,
    ) -> OtaServiceOutcome {
        OtaServiceOutcome::IDLE
    }

    fn activate(&mut self, _node: &mut ZigbeeNode<'_, M, S, P>) -> OtaActivationOutcome {
        unreachable!("the stuck session never completes");
    }

    fn abort(&mut self, _node: &mut ZigbeeNode<'_, M, S, P>) {
        self.active.set(false);
        self.aborts.set(self.aborts.get() + 1);
    }
}

struct BoundRun {
    waits: Vec<WaitRequest>,
    /// Index of the first wait after `stimulus` ran.
    from: usize,
    diagnostics: Vec<DiagnosticEvent>,
    record: sensor_sed_app::AnomalyRecord,
    /// Records handed out by `take_anomaly_update`.
    updates: Vec<sensor_sed_app::AnomalyRecord>,
    joined: bool,
    commissioned: bool,
    /// Status indications after `stimulus` ran.
    status: Vec<SensorStatus>,
}

impl BoundRun {
    fn after(&self) -> &[WaitRequest] {
        &self.waits[self.from..]
    }

    fn anomalies(&self, reason: sensor_sed_app::AnomalyReason) -> usize {
        self.diagnostics
            .iter()
            .filter(
                |event| matches!(event, DiagnosticEvent::Anomaly { reason: r, .. } if *r == reason),
            )
            .count()
    }
}

/// Restore a commissioned sensor, let the restored fast window expire, run
/// `stimulus` once against the joined device, then step `steps` times while
/// `each_step` may feed the device.
fn run_bounded<O>(
    policy: &'static SensorPolicy,
    profile: TestProfile,
    ota: O,
    stimulus: impl FnOnce(&mut ZigbeeDevice<MockMac, EndDevice>),
    steps: usize,
    each_step: impl FnMut(usize, &mut ZigbeeDevice<MockMac, EndDevice>),
) -> BoundRun
where
    O: for<'s> OtaLifecycle<MockMac, CountingStore<'s>, TestProfile>,
{
    run_bounded_with(policy, profile, ota, stimulus, steps, each_step, None)
}

/// [`run_bounded`] whose non-active waits fail with `failure` while the
/// shared count is non-zero (set it from `stimulus` to start after warm-up).
fn run_bounded_with<O>(
    policy: &'static SensorPolicy,
    profile: TestProfile,
    ota: O,
    stimulus: impl FnOnce(&mut ZigbeeDevice<MockMac, EndDevice>),
    steps: usize,
    mut each_step: impl FnMut(usize, &mut ZigbeeDevice<MockMac, EndDevice>),
    failing_sleeps: Option<(&Cell<u32>, WaitFailure)>,
) -> BoundRun
where
    O: for<'s> OtaLifecycle<MockMac, CountingStore<'s>, TestProfile>,
{
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x03), &store_calls);
    let mut profile = profile;
    let mut device = test_device(&profile, policy);
    let from;
    let record;
    let mut updates = Vec::new();
    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let mut wake = RecordingWake::new(0, Vec::new(), &waits, &poll_counts, &delay_calls);
        if let Some((count, failure)) = failing_sleeps {
            wake.failing_sleeps = Some(count);
            wake.failure = failure;
        }
        let mut app = SensorApp::new(
            node,
            policy,
            parts(
                wake,
                RecordingStatus { events: &status },
                ota,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .unwrap();
        block_on(app.initialize()).unwrap();
        for _ in 0..20 {
            block_on(app.step()).unwrap();
            updates.extend(app.take_anomaly_update());
        }
        assert!(app.device().is_joined());
        stimulus(app.device_mut());
        from = waits.borrow().len();
        status.borrow_mut().clear();
        for step in 0..steps {
            each_step(step, app.device_mut());
            block_on(app.step()).unwrap();
            updates.extend(app.take_anomaly_update());
        }
        record = *app.anomalies();
    }
    let commissioned = store
        .load()
        .unwrap()
        .is_some_and(|state| state.commissioned);
    BoundRun {
        waits: waits.into_inner(),
        from,
        diagnostics: diagnostics.into_inner(),
        record,
        updates,
        joined: device.is_joined(),
        commissioned,
        status: status.into_inner(),
    }
}

static OTA_BOUND_POLICY: SensorPolicy = SensorPolicy {
    fast_sleep_depth: SleepDepth::Idle,
    recovery: sensor_sed_app::RecoveryPolicy {
        max_ota_awake_ms: 200,
        ..DETERMINISTIC_RECOVERY
    },
    ..BASE_POLICY
};

#[test]
fn a_stuck_ota_session_is_aborted_after_its_awake_limit() {
    let active = Cell::new(false);
    let aborts = Cell::new(0);
    let run = run_bounded(
        &OTA_BOUND_POLICY,
        test_profile(),
        StuckOta {
            active: &active,
            aborts: &aborts,
        },
        |_| active.set(true),
        60,
        |_, _| {},
    );
    let after = run.after();
    let awake: Vec<_> = after
        .iter()
        .take_while(|wait| wait.sleep_depth == SleepDepth::Active)
        .collect();
    assert!(!awake.is_empty(), "OTA first keeps the radio awake");
    assert!(
        awake.iter().map(|wait| wait.timeout_ms).sum::<u32>() <= 200 + 10,
        "but only for max_ota_awake_ms: {after:?}"
    );
    assert_eq!(aborts.get(), 1, "the stuck session is aborted once");
    assert!(!active.get());
    assert!(
        after[awake.len()..]
            .iter()
            .all(|wait| wait.sleep_depth != SleepDepth::Active)
    );
    assert!(
        after
            .iter()
            .rev()
            .take(5)
            .all(|wait| wait.timeout_ms == 1_000),
        "back on the slow poll: {after:?}"
    );
    assert_eq!(run.anomalies(sensor_sed_app::AnomalyReason::Ota), 1);
    assert_eq!(run.record.count(sensor_sed_app::AnomalyReason::Ota), 1);
    assert_eq!(run.record.total, 1);
    assert_eq!(
        run.updates,
        vec![run.record],
        "one durable update per anomaly"
    );
    assert!(run.joined, "an aborted OTA is not parent-loss evidence");
}

static IDENTIFY_BOUND_POLICY: SensorPolicy = SensorPolicy {
    recovery: sensor_sed_app::RecoveryPolicy {
        max_identify_awake_ms: 500,
        ..DETERMINISTIC_RECOVERY
    },
    ..BASE_POLICY
};

fn identify_frame(seconds: u16, frame_counter: u32) -> MacFrame {
    let frame_control = ZclFrameHeader::build_frame_control(
        ZclFrameType::ClusterSpecific,
        false,
        ClusterDirection::ClientToServer,
        true,
    );
    zcl_data_frame(
        ClusterId::IDENTIFY,
        frame_control,
        frame_counter as u8,
        0x00,
        &seconds.to_le_bytes(),
        frame_counter,
    )
}

#[test]
fn identify_holds_fast_poll_only_for_its_awake_limit() {
    let run = run_bounded(
        &IDENTIFY_BOUND_POLICY,
        test_profile(),
        NoOta,
        |device| {
            device
                .mac_mut()
                .enqueue_poll_response(identify_frame(600, 0x50))
        },
        200,
        |_, _| {},
    );
    let after = run.after();
    let fast = after
        .iter()
        .filter(|wait| wait.timeout_ms == BASE_POLICY.fast_poll_ms)
        .count();
    assert!(fast > 10, "Identify first polls fast: {after:?}");
    let fast_ms: u32 = after
        .iter()
        .filter(|wait| wait.timeout_ms == BASE_POLICY.fast_poll_ms)
        .map(|wait| wait.timeout_ms)
        .sum();
    assert!(fast_ms <= 500 + 2 * BASE_POLICY.fast_poll_ms, "{after:?}");
    assert!(
        after
            .iter()
            .rev()
            .take(20)
            .all(|wait| wait.timeout_ms == 1_000),
        "the device still identifies, but on the slow poll: {after:?}"
    );
    assert_eq!(run.anomalies(sensor_sed_app::AnomalyReason::Identify), 1);
    assert_eq!(run.record.count(sensor_sed_app::AnomalyReason::Identify), 1);
    assert!(run.joined);
}

#[test]
fn a_short_identify_never_reaches_its_limit() {
    let run = run_bounded(
        &IDENTIFY_BOUND_POLICY,
        test_profile(),
        NoOta,
        |device| {
            device
                .mac_mut()
                .enqueue_poll_response(identify_frame(0, 0x50))
        },
        50,
        |_, _| {},
    );
    assert_eq!(run.record.total, 0, "{:?}", run.diagnostics);
    assert!(run.updates.is_empty());
}

static FAST_WINDOW_BOUND_POLICY: SensorPolicy = SensorPolicy {
    recovery: sensor_sed_app::RecoveryPolicy {
        max_fast_poll_ms: 3_000,
        ..DETERMINISTIC_RECOVERY
    },
    ..BASE_POLICY
};

#[test]
fn a_requested_fast_poll_window_is_cut_at_its_limit() {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x03), &store_calls);
    let mut profile = DeviceProfile::new(
        1,
        0x0104,
        DeviceId::TEMPERATURE_SENSOR,
        PolledEnvironment {
            inner: TemperatureHumidityBattery::new(
                TemperatureRange {
                    min_centi_celsius: -4_000,
                    max_centi_celsius: 12_500,
                },
                BatteryDescriptor {
                    size: 4,
                    quantity: 2,
                    rated_voltage_100mv: 15,
                },
                EnvironmentalReporting::default(),
            ),
            poll_control: PollControlCluster::with_config(PollControlConfig {
                // No check-in: only the requested window keeps the radio up.
                check_in_interval: 0,
                ..POLL_CONTROL_CONFIG
            }),
        },
    );
    let mut device = test_device(&profile, &FAST_WINDOW_BOUND_POLICY);
    let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
    let wake = RecordingWake::new(0, Vec::new(), &waits, &poll_counts, &delay_calls);
    let mut app = SensorApp::new(
        node,
        &FAST_WINDOW_BOUND_POLICY,
        parts(
            wake,
            RecordingStatus { events: &status },
            NoOta,
            &environment_samples,
            &battery_samples,
            &heartbeats,
            &diagnostics,
        ),
    )
    .unwrap();
    block_on(app.initialize()).unwrap();
    for _ in 0..20 {
        block_on(app.step()).unwrap();
    }
    // Check-in Response asking for 40 qs (10 s) of fast poll.
    app.device_mut()
        .mac_mut()
        .enqueue_poll_response(poll_control_frame(0x00, &[1, 40, 0], 0x40));
    let from = waits.borrow().len();
    for _ in 0..80 {
        block_on(app.step()).unwrap();
    }
    let record = *app.anomalies();
    drop(app);
    let waits = waits.borrow().clone();
    let after = &waits[from..];
    let fast_ms: u32 = after
        .iter()
        .filter(|wait| wait.timeout_ms == 250)
        .map(|wait| wait.timeout_ms)
        .sum();
    assert!(
        (2_750..=3_500).contains(&fast_ms),
        "fast poll lasts max_fast_poll_ms, not 10 s: {fast_ms} {after:?}"
    );
    assert!(
        after
            .iter()
            .rev()
            .take(10)
            .all(|wait| wait.timeout_ms == 2_000)
    );
    assert_eq!(record.count(sensor_sed_app::AnomalyReason::FastPoll), 1);
    assert!(diagnostics.borrow().iter().any(|event| matches!(
        event,
        DiagnosticEvent::Anomaly {
            reason: sensor_sed_app::AnomalyReason::FastPoll,
            total: 1
        }
    )));
}

#[test]
fn restored_fast_window_ending_on_time_is_not_an_anomaly() {
    static POLICY: SensorPolicy = SensorPolicy {
        restored_fast_ms: 400,
        recovery: sensor_sed_app::RecoveryPolicy {
            max_fast_poll_ms: 400,
            max_identify_awake_ms: 400,
            max_ota_awake_ms: 400,
            max_active_ms: 400,
            ..DETERMINISTIC_RECOVERY
        },
        ..BASE_POLICY
    };
    let run = run_bounded(&POLICY, test_profile(), NoOta, |_| {}, 30, |_, _| {});
    assert_eq!(run.record.total, 0, "{:?}", run.diagnostics);
    assert!(run.updates.is_empty());
}

/// Temperature reported at least every 2 s; the rest never periodically.
fn fast_reporting_profile() -> TestProfile {
    DeviceProfile::new(
        1,
        0x0104,
        DeviceId::TEMPERATURE_SENSOR,
        TemperatureHumidityBattery::new(
            TemperatureRange {
                min_centi_celsius: -4_000,
                max_centi_celsius: 12_500,
            },
            BatteryDescriptor {
                size: 4,
                quantity: 2,
                rated_voltage_100mv: 15,
            },
            EnvironmentalReporting {
                temperature_min_secs: 1,
                temperature_max_secs: 2,
                humidity_max_secs: 0xFFFF,
                battery_max_secs: 0xFFFF,
                ..EnvironmentalReporting::default()
            },
        ),
    )
}

static MISSED_REPORT_POLICY: SensorPolicy = SensorPolicy {
    secure_rejoin_failure_limit: 0,
    join_retry_ms: 6_000,
    recovery: sensor_sed_app::RecoveryPolicy {
        report_aps_ack: true,
        parent_loss_strikes: 2,
        missed_report_grace_ms: 1_000,
        ..DETERMINISTIC_RECOVERY
    },
    ..BASE_POLICY
};

#[test]
fn reports_that_are_never_acknowledged_count_as_parent_loss() {
    // The parent still ACKs polls at the MAC level, but nothing ever
    // returns end to end.
    let run = run_bounded(
        &MISSED_REPORT_POLICY,
        fast_reporting_profile(),
        NoOta,
        |_| {},
        2_000,
        |_, _| {},
    );
    assert!(
        run.anomalies(sensor_sed_app::AnomalyReason::MissedReport) >= 1,
        "{:?}",
        run.diagnostics
    );
    assert!(
        run.diagnostics
            .iter()
            .any(|event| matches!(event, DiagnosticEvent::ParentLossSuspected { .. })),
        "{:?}",
        run.diagnostics
    );
    assert!(run.record.count(sensor_sed_app::AnomalyReason::ParentLoss) >= 1);
    assert!(!run.joined, "the staged rejoin started");
    assert!(run.commissioned, "the network is kept");
}

/// Bind every report of the sensor to a group and to nothing else.
fn bind_reports_to_a_group(device: &mut ZigbeeDevice<MockMac, EndDevice>) {
    let table = device.bdb_mut().zdo_mut().aps_mut().binding_table_mut();
    for cluster in [
        ClusterId::TEMPERATURE,
        ClusterId::HUMIDITY,
        ClusterId::POWER_CONFIG,
    ] {
        table
            .add(zigbee_aps::binding::BindingEntry::group(
                LOCAL_IEEE, 1, cluster.0, 0x4321,
            ))
            .unwrap();
    }
}

/// Reports to a group are never acknowledged: that is no parent loss.
#[test]
fn reports_bound_to_a_group_are_not_missed() {
    let run = run_bounded(
        &MISSED_REPORT_POLICY,
        fast_reporting_profile(),
        NoOta,
        bind_reports_to_a_group,
        2_000,
        |_, _| {},
    );
    assert_eq!(
        run.anomalies(sensor_sed_app::AnomalyReason::MissedReport),
        0,
        "{:?}",
        run.diagnostics
    );
    assert!(run.joined);
}

#[test]
fn acknowledged_traffic_is_proof_and_never_a_missed_report() {
    let mut counter = 0x10u8;
    let run = run_bounded(
        &MISSED_REPORT_POLICY,
        fast_reporting_profile(),
        NoOta,
        |_| {},
        60,
        |step, device| {
            let aps = device.bdb_mut().zdo_mut().aps_mut();
            // Every pending ACK (reports included) comes back promptly.
            if step % 2 == 0 {
                counter = counter.wrapping_add(1);
                aps.register_ack_pending(counter, 0x0000, &[0, 1, 2]);
            } else {
                for c in 0..=u8::MAX {
                    aps.confirm_ack(0x0000, c);
                }
            }
        },
    );
    assert_eq!(
        run.anomalies(sensor_sed_app::AnomalyReason::MissedReport),
        0,
        "{:?}",
        run.diagnostics
    );
    assert!(run.joined);
}

/// OTA lifecycle that only records image confirmations; the first
/// `failures` attempts fail like a flash error.
struct ConfirmOta<'a> {
    calls: &'a Cell<u32>,
    failures: u32,
}

impl<M, S, P> OtaLifecycle<M, S, P> for ConfirmOta<'_>
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
{
    const ENABLED: bool = true;

    fn is_active(&self, _profile: &P) -> bool {
        false
    }

    fn next_deadline_ms(&self, _profile: &P) -> Option<u32> {
        None
    }

    async fn handle_event(
        &mut self,
        _node: &mut ZigbeeNode<'_, M, S, P>,
        _event: &StackEvent,
    ) -> OtaEventOutcome {
        OtaEventOutcome::NotHandled
    }

    async fn service(
        &mut self,
        _node: &mut ZigbeeNode<'_, M, S, P>,
        _elapsed_secs: u16,
    ) -> OtaServiceOutcome {
        OtaServiceOutcome::IDLE
    }

    fn activate(&mut self, _node: &mut ZigbeeNode<'_, M, S, P>) -> OtaActivationOutcome {
        unreachable!("nothing is staged");
    }

    fn abort(&mut self, _node: &mut ZigbeeNode<'_, M, S, P>) {}

    fn confirm_image(&mut self, _node: &mut ZigbeeNode<'_, M, S, P>) -> bool {
        self.calls.set(self.calls.get() + 1);
        self.calls.get() > self.failures
    }
}

/// Every pending APS ACK comes back on the next step.
fn ack_everything(counter: &mut u8, step: usize, device: &mut ZigbeeDevice<MockMac, EndDevice>) {
    let aps = device.bdb_mut().zdo_mut().aps_mut();
    if step.is_multiple_of(2) {
        *counter = counter.wrapping_add(1);
        aps.register_ack_pending(*counter, 0x0000, &[0, 1, 2]);
    } else {
        for c in 0..=u8::MAX {
            aps.confirm_ack(0x0000, c);
        }
    }
}

#[test]
fn the_first_aps_ack_confirms_the_image_once() {
    let calls = Cell::new(0);
    let mut counter = 0x10u8;
    let run = run_bounded(
        &MISSED_REPORT_POLICY,
        fast_reporting_profile(),
        ConfirmOta {
            calls: &calls,
            failures: 0,
        },
        |_| {},
        60,
        |step, device| ack_everything(&mut counter, step, device),
    );
    assert!(run.joined);
    assert_eq!(calls.get(), 1);
}

#[test]
fn a_failed_confirmation_retries_at_the_next_ack() {
    let calls = Cell::new(0);
    let mut counter = 0x10u8;
    run_bounded(
        &MISSED_REPORT_POLICY,
        fast_reporting_profile(),
        ConfirmOta {
            calls: &calls,
            failures: 2,
        },
        |_| {},
        60,
        |step, device| ack_everything(&mut counter, step, device),
    );
    assert_eq!(calls.get(), 3);
}

#[test]
fn unacknowledged_reports_never_confirm_the_image() {
    let calls = Cell::new(0);
    run_bounded(
        &MISSED_REPORT_POLICY,
        fast_reporting_profile(),
        ConfirmOta {
            calls: &calls,
            failures: 0,
        },
        |_| {},
        2_000,
        |_, _| {},
    );
    assert_eq!(calls.get(), 0);
}

/// What [`report_on_a_busy_channel`] saw, in seconds since the channel became
/// busy.
struct BusyReports {
    /// When an attempt started.
    attempts: Vec<u32>,
    /// When the value went on air.
    on_air: Vec<u32>,
    /// Share of the busy time spent waiting for an ACK.
    waiting_percent: u32,
}

/// A sensor with a constant value has to report it on a channel that is busy
/// for `busy_secs`.
fn report_on_a_busy_channel(min_secs: u16, busy_secs: u32, steps: usize) -> BusyReports {
    static POLICY: SensorPolicy = SensorPolicy {
        slow_poll_ms: 5_000,
        fast_poll_ms: 250,
        recovery: sensor_sed_app::RecoveryPolicy {
            report_aps_ack: true,
            ..DETERMINISTIC_RECOVERY
        },
        ..BASE_POLICY
    };
    let profile = DeviceProfile::new(
        1,
        0x0104,
        DeviceId::TEMPERATURE_SENSOR,
        TemperatureHumidityBattery::new(
            TemperatureRange {
                min_centi_celsius: -4_000,
                max_centi_celsius: 12_500,
            },
            BatteryDescriptor {
                size: 4,
                quantity: 2,
                rated_voltage_100mv: 15,
            },
            EnvironmentalReporting {
                temperature_min_secs: min_secs,
                temperature_max_secs: 0xFFFE,
                humidity_max_secs: 0xFFFF,
                battery_max_secs: 0xFFFF,
                ..EnvironmentalReporting::default()
            },
        ),
    );
    let start = Cell::new(0);
    let (mut attempts, mut on_air) = (Vec::new(), Vec::new());
    let (mut last_ms, mut was_pending, mut waited_ms) = (0, false, 0);
    // The 32-bit clock wraps after 71 minutes: nothing is noted once it is free.
    let mut free = false;
    run_bounded(
        &POLICY,
        profile,
        NoOta,
        |device| {
            start.set(device.mac().monotonic_micros());
            for counter in 0..=u8::MAX {
                device.aps_mut().confirm_ack(0x0000, counter);
            }
            device.mac_mut().clear_tx_history();
            device.mac_mut().set_busy_channel(u32::MAX);
            device.reporting_mut().force_all_due();
        },
        steps,
        |_, device| {
            let ms = device.mac().monotonic_micros().wrapping_sub(start.get()) / 1_000;
            let pending = device.aps().has_pending_ack();
            if ms <= busy_secs * 1_000 && !free {
                if was_pending {
                    waited_ms += ms - last_ms;
                }
                if pending && !was_pending {
                    attempts.push(last_ms / 1_000);
                }
                (last_ms, was_pending) = (ms, pending);
            } else {
                free = true;
                device.mac_mut().set_busy_channel(0);
            }
            let values = device
                .mac()
                .tx_history()
                .iter()
                .filter_map(|tx| transmitted_aps(tx.payload.as_slice()))
                .filter(|(header, zcl)| {
                    header.cluster_id == Some(ClusterId::TEMPERATURE.0)
                        && zcl.ends_with(&2_125i16.to_le_bytes())
                })
                .count();
            on_air.extend(std::iter::repeat_n(ms / 1_000, values));
            device.mac_mut().clear_tx_history();
        },
    );
    BusyReports {
        attempts,
        on_air,
        waiting_percent: waited_ms / (busy_secs * 10),
    }
}

/// The channel is free again after ten seconds, longer than the first attempt
/// takes with its retries: the value still arrives, soon after that.
#[test]
fn a_value_that_a_busy_channel_kept_off_the_air_is_reported_later() {
    let run = report_on_a_busy_channel(1, 10, 200);
    assert_eq!(run.attempts.first(), Some(&0), "{:?}", run.attempts);
    let first = *run.on_air.first().expect("the value arrives");
    assert!((10..=20).contains(&first), "{:?}", run.on_air);
}

/// A channel that is busy for an hour: one attempt at a time and the minimum
/// interval after each, so the device still sleeps.
#[test]
fn an_hour_of_a_busy_channel_is_no_loop_of_reports() {
    for (min_secs, most, waiting) in [(0, 340, 60), (1, 340, 60), (60, 56, 10), (600, 7, 2)] {
        let run = report_on_a_busy_channel(min_secs, 3_600, 40_000);
        let attempts = run.attempts;
        assert!(attempts.len() <= most, "{min_secs}: {}", attempts.len());
        assert!(attempts.len() > 3, "{min_secs}: it does not give up");
        assert!(run.waiting_percent <= waiting, "{}", run.waiting_percent);
        for pair in attempts.windows(2) {
            assert!(
                pair[1] - pair[0] >= u32::from(min_secs).max(6),
                "{min_secs}: {pair:?}"
            );
        }
        assert!(!run.on_air.is_empty(), "{min_secs}: it arrives at last");
    }
}

/// Reports that a busy channel kept off the air were not delivered either.
#[test]
fn reports_on_a_busy_channel_never_confirm_the_image() {
    let calls = Cell::new(0);
    run_bounded(
        &MISSED_REPORT_POLICY,
        fast_reporting_profile(),
        ConfirmOta {
            calls: &calls,
            failures: 0,
        },
        |_| {},
        2_000,
        |_, device| device.mac_mut().set_busy_channel(u32::MAX),
    );
    assert_eq!(calls.get(), 0);
}

/// Reports that go only to a group cannot confirm the image; staying on the
/// network does.
#[test]
fn a_sensor_bound_to_a_group_confirms_the_image() {
    let calls = Cell::new(0);
    run_bounded(
        &MISSED_REPORT_POLICY,
        fast_reporting_profile(),
        ConfirmOta {
            calls: &calls,
            failures: 0,
        },
        |device| {
            assert_eq!(calls.get(), 0);
            bind_reports_to_a_group(device);
        },
        10,
        |_, _| {},
    );
    assert_eq!(calls.get(), 1);
}

/// Without report ACKs, being joined is the proof.
#[test]
fn without_report_acks_joining_confirms_the_image() {
    let calls = Cell::new(0);
    let run = run_bounded(
        &BASE_POLICY,
        test_profile(),
        ConfirmOta {
            calls: &calls,
            failures: 0,
        },
        |_| {},
        20,
        |_, _| {},
    );
    assert!(run.joined);
    assert_eq!(calls.get(), 1);
}

#[test]
fn pending_work_bound_and_restore_feed_the_anomaly_record() {
    static POLICY: SensorPolicy = SensorPolicy {
        fast_sleep_depth: SleepDepth::Idle,
        recovery: sensor_sed_app::RecoveryPolicy {
            parent_loss_strikes: 0,
            max_active_ms: 50,
            ..DETERMINISTIC_RECOVERY
        },
        ..BASE_POLICY
    };
    let run = run_bounded(
        &POLICY,
        test_profile(),
        NoOta,
        |device| {
            device
                .bdb_mut()
                .zdo_mut()
                .aps_mut()
                .register_ack_pending(0x77, 0x0000, &[0, 1, 2]);
        },
        20,
        |_, _| {},
    );
    assert_eq!(run.anomalies(sensor_sed_app::AnomalyReason::PendingWork), 1);
    assert_eq!(run.updates.len(), 1);
    let record = run.updates[0];
    let bytes: [u8; sensor_sed_app::ANOMALY_RECORD_LEN] = record.encode();
    assert_eq!(sensor_sed_app::AnomalyRecord::decode(&bytes), Some(record));
}

static SLEEP_FAILURE_POLICY: SensorPolicy = SensorPolicy {
    slow_sleep_depth: SleepDepth::Idle,
    fast_sleep_depth: SleepDepth::Idle,
    recovery: sensor_sed_app::RecoveryPolicy {
        sleep_failure_limit: 3,
        ..DETERMINISTIC_RECOVERY
    },
    ..BASE_POLICY
};

const RECOVERABLE: WaitFailure = WaitFailure {
    recoverable: true,
    code: 0x0400_0003,
};

#[test]
fn isolated_sleep_failures_finish_the_iteration_awake_without_reset() {
    let failing = Cell::new(0);
    let run = run_bounded_with(
        &SLEEP_FAILURE_POLICY,
        test_profile(),
        NoOta,
        |_| failing.set(2),
        10,
        |_, _| {},
        Some((&failing, RECOVERABLE)),
    );
    let after = run.after();
    // Each failed sleep is retried as an active wait of the same length.
    assert_eq!(after[0].sleep_depth, SleepDepth::Idle);
    assert_eq!(after[1].sleep_depth, SleepDepth::Active);
    assert_eq!(after[1].timeout_ms, after[0].timeout_ms);
    assert_eq!(after[2].sleep_depth, SleepDepth::Idle);
    assert_eq!(after[3].sleep_depth, SleepDepth::Active);
    // Below the limit sleep resumes and nothing is recorded.
    assert!(after[4..].iter().all(|w| w.sleep_depth == SleepDepth::Idle));
    assert_eq!(
        run.anomalies(sensor_sed_app::AnomalyReason::SleepDisabled),
        0
    );
    assert_eq!(
        run.diagnostics
            .iter()
            .filter(|e| matches!(e, DiagnosticEvent::WakeFailed))
            .count(),
        2
    );
    assert!(run.joined);
}

#[test]
fn consecutive_sleep_failures_disable_sleep_and_record_the_error() {
    let failing = Cell::new(0);
    let run = run_bounded_with(
        &SLEEP_FAILURE_POLICY,
        test_profile(),
        NoOta,
        |_| failing.set(u32::MAX),
        10,
        |_, _| {},
        Some((&failing, RECOVERABLE)),
    );
    let after = run.after();
    // Three failed attempts, each followed by an active retry; afterwards
    // every wait is active and the device keeps running.
    let idle = after
        .iter()
        .filter(|w| w.sleep_depth == SleepDepth::Idle)
        .count();
    assert_eq!(idle, 3);
    assert!(
        after[6..]
            .iter()
            .all(|w| w.sleep_depth == SleepDepth::Active)
    );
    assert_eq!(
        run.anomalies(sensor_sed_app::AnomalyReason::SleepDisabled),
        1
    );
    assert_eq!(run.updates.len(), 1);
    assert_eq!(
        run.record.last,
        Some(sensor_sed_app::AnomalyReason::SleepDisabled)
    );
    assert_eq!(
        run.record.last_cause,
        sensor_sed_app::ResetCause::wake(RECOVERABLE.code).word()
    );
    assert!(run.joined);
}

#[test]
#[should_panic(expected = "reset with cause 0x17000000")]
fn unrecoverable_sleep_failure_resets_with_its_code() {
    let failing = Cell::new(0);
    run_bounded_with(
        &SLEEP_FAILURE_POLICY,
        test_profile(),
        NoOta,
        |device| {
            failing.set(1);
            // The pause before the reset polls the clock.
            device.mac_mut().set_clock_step_us(1_000);
        },
        4,
        |_, _| {},
        Some((
            &failing,
            WaitFailure {
                recoverable: false,
                code: 0x0700_0000,
            },
        )),
    );
}

#[test]
#[should_panic(expected = "reset with cause 0x14000003")]
fn a_zero_failure_limit_keeps_the_legacy_reset() {
    static POLICY: SensorPolicy = SensorPolicy {
        recovery: sensor_sed_app::RecoveryPolicy {
            sleep_failure_limit: 0,
            ..DETERMINISTIC_RECOVERY
        },
        ..SLEEP_FAILURE_POLICY
    };
    let failing = Cell::new(0);
    run_bounded_with(
        &POLICY,
        test_profile(),
        NoOta,
        |device| {
            failing.set(1);
            // The pause before the reset polls the clock.
            device.mac_mut().set_clock_step_us(1_000);
        },
        4,
        |_, _| {},
        Some((&failing, RECOVERABLE)),
    );
}

/// Gives up on the stored network after the first failed secure rejoin.
static ONE_REJOIN_POLICY: SensorPolicy = SensorPolicy {
    secure_rejoin_failure_limit: 1,
    ..BASE_POLICY
};

/// Failed data requests that make one restored-network rejoin fail without
/// polling the parent: the secured rejoin request, its retry and the
/// Trust Center rejoin request. Later transmissions (Device_annce of the
/// fresh join) succeed.
const ONE_REJOIN_TX_FAILURES: u32 = 3;

fn position(run: &Scenario, wanted: impl Fn(&DiagnosticEvent) -> bool) -> usize {
    run.diagnostics
        .iter()
        .position(wanted)
        .unwrap_or_else(|| panic!("event missing: {:?}", run.diagnostics))
}

/// The fallback scheduled by the cold start's failed rejoin runs once the
/// initial join attempt has returned, joins afresh and only then configures
/// default reporting for the new network.
#[test]
fn rejoin_limit_in_the_cold_start_joins_afresh_after_the_attempt_returns() {
    let mut stored = commissioned_state(0x02);
    stored.rejoin_pending = true;
    let mut script = Script::new(&ONE_REJOIN_POLICY, 2).with_beacon();
    script.stored = Some(stored);
    script.tx_failures = ONE_REJOIN_TX_FAILURES;
    // The parent delivers the Transport-Key to the fresh join; the failed
    // rejoin never polls, so it cannot consume it.
    script.preload = vec![transport_key_frame()];
    let run = run_scenario::<_, { 1 << 32 }>(script, NoUserAction);

    assert!(run.joined, "{:?}", run.diagnostics);
    let limit = position(&run, |event| {
        *event == DiagnosticEvent::SecureRejoinLimitReached { failures: 1 }
    });
    let joined = position(&run, |event| {
        matches!(event, DiagnosticEvent::JoinedOrResumed { .. })
    });
    let reporting = position(&run, |event| {
        *event == DiagnosticEvent::DefaultReportingConfigured
    });
    assert!(
        limit < joined && joined < reporting,
        "{:?}",
        run.diagnostics
    );
    assert_eq!(
        run.count(|event| matches!(event, DiagnosticEvent::SecureRejoinPending { .. })),
        0
    );
    assert_eq!(run.attempts(), 0, "no backoff retry was needed");
    // The fresh join starts its fast-poll window.
    assert_eq!(run.waits[0].sleep_depth, SleepDepth::Active);
}

/// A limit reached inside a step (runtime-driven rejoin retry) is serviced
/// after that step's own failure handling returned: the step first records
/// its join backoff, then the fresh join supersedes that backoff.
#[test]
fn rejoin_limit_in_a_step_joins_afresh_after_the_step_handled_the_failure() {
    let mut stored = commissioned_state(0x02);
    stored.rejoin_pending = true;
    let mut script = Script::new(&BASE_POLICY, 8).with_beacon();
    script.stored = Some(stored);
    // Both counted rejoins (cold start and the retry) fail without polling.
    script.tx_failures = 2 * ONE_REJOIN_TX_FAILURES;
    script.batches = (0..8).map(|_| vec![transport_key_frame()]).collect();
    let run = run_scenario::<_, { 1 << 32 }>(script, NoUserAction);

    assert!(run.joined, "{:?}", run.diagnostics);
    let limit = position(&run, |event| {
        *event == DiagnosticEvent::SecureRejoinLimitReached { failures: 2 }
    });
    let step_backoff = limit
        + run.diagnostics[limit..]
            .iter()
            .position(|event| matches!(event, DiagnosticEvent::JoinBackoff { .. }))
            .expect("the failing step schedules its backoff");
    let joined = position(&run, |event| {
        matches!(event, DiagnosticEvent::JoinedOrResumed { .. })
    });
    assert!(
        limit < step_backoff && step_backoff < joined,
        "{:?}",
        run.diagnostics
    );
    assert_eq!(
        run.count(|event| matches!(event, DiagnosticEvent::JoinedOrResumed { .. })),
        1
    );
    // The backoff the failing step scheduled is never slept: the device
    // fast-polls its new parent instead.
    let DiagnosticEvent::JoinBackoff { delay_ms } = run.diagnostics[step_backoff] else {
        unreachable!()
    };
    assert!(
        run.waits.iter().all(|wait| wait.timeout_ms != delay_ms),
        "{:?}",
        run.waits
    );
    assert_eq!(
        run.waits.last().map(|wait| wait.sleep_depth),
        Some(SleepDepth::Active),
        "{:?}",
        run.waits
    );
}

/// A fallback join that fails leaves a factory-new device on the ordinary
/// unjoined backoff. The fallback runs once per reached limit; it is not
/// re-armed by the retries that follow.
#[test]
fn failed_fallback_join_falls_back_to_the_unjoined_backoff_once() {
    let mut stored = commissioned_state(0x02);
    stored.rejoin_pending = true;
    let mut script = Script::new(&ONE_REJOIN_POLICY, 3).with_beacon();
    script.stored = Some(stored);
    // No Transport-Key is ever delivered, so every fresh join fails.
    let run = run_scenario::<_, { 1 << 32 }>(script, NoUserAction);

    assert!(!run.joined);
    assert_eq!(
        run.commissioned,
        Some(false),
        "the stored network was reset"
    );
    assert_eq!(
        run.count(|event| matches!(event, DiagnosticEvent::SecureRejoinLimitReached { .. })),
        1,
        "{:?}",
        run.diagnostics
    );
    assert_eq!(
        run.count(|event| matches!(event, DiagnosticEvent::JoinedOrResumed { .. })),
        0
    );
    assert_eq!(&run.backoffs()[..3], &[100, 200, 400]);
}

// ---------------------------------------------------------------------------
// APS-ACK waits and the OTA session window
// ---------------------------------------------------------------------------

/// Only an outstanding APS ACK is "ACK-only" work; any other exchange keeps
/// the CPU-awake classification.
#[test]
fn only_an_outstanding_aps_ack_is_ack_only_work() {
    let profile = test_profile();
    let mut device = test_device(&profile, &BASE_POLICY);
    assert!(!device.has_pending_protocol_work());
    assert!(!device.awaits_aps_ack_only());

    assert!(
        device
            .bdb_mut()
            .zdo_mut()
            .aps_mut()
            .register_ack_pending(0x77, 0x0000, &[0, 1, 2])
            .is_some()
    );
    assert!(device.has_pending_protocol_work());
    assert!(device.awaits_aps_ack_only());

    device.user_action(zigbee_runtime::UserAction::Rejoin);
    assert!(device.has_pending_protocol_work());
    assert!(
        !device.awaits_aps_ack_only(),
        "a queued user action needs the CPU"
    );
}

fn ack_wait_policy(fast_sleep_depth: SleepDepth) -> &'static SensorPolicy {
    Box::leak(Box::new(SensorPolicy {
        fast_sleep_depth,
        ..BASE_POLICY
    }))
}

/// Waiting for an APS ACK keeps the fast poll cadence that fetches it, but
/// sleeps at the fast-poll depth (never deeper than Idle) between polls.
#[test]
fn an_aps_ack_wait_sleeps_between_fast_polls() {
    for (fast_depth, expected) in [
        (SleepDepth::Idle, SleepDepth::Idle),
        (SleepDepth::Active, SleepDepth::Active),
        (SleepDepth::Retention, SleepDepth::Idle),
    ] {
        let policy = ack_wait_policy(fast_depth);
        let run = run_bounded(
            policy,
            test_profile(),
            NoOta,
            |device| {
                assert!(
                    device
                        .bdb_mut()
                        .zdo_mut()
                        .aps_mut()
                        .register_ack_pending(0x77, 0x0000, &[0, 1, 2])
                        .is_some()
                );
            },
            3,
            |_, _| {},
        );
        let after = run.after();
        assert_eq!(after.len(), 3, "{after:?}");
        for wait in after {
            assert_eq!(
                *wait,
                WaitRequest {
                    timeout_ms: BASE_POLICY.fast_poll_ms,
                    sleep_depth: expected,
                },
                "{fast_depth:?}: {after:?}"
            );
        }
    }
}

/// An ACK wait polls the parent on every fast-cadence timer wake, so the
/// acknowledgement is fetched; once it has arrived the device returns to
/// the slow poll.
#[test]
fn an_aps_ack_wait_polls_on_every_fast_wake() {
    let policy = ack_wait_policy(SleepDepth::Idle);
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x03), &store_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, policy);
    let from;
    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake = RecordingWake::new(0, Vec::new(), &waits, &poll_counts, &delay_calls);
        let mut app = SensorApp::new(
            node,
            policy,
            parts(
                wake,
                RecordingStatus { events: &status },
                NoOta,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .unwrap();
        block_on(app.initialize()).unwrap();
        for _ in 0..20 {
            block_on(app.step()).unwrap();
        }
        assert!(
            app.device_mut()
                .bdb_mut()
                .zdo_mut()
                .aps_mut()
                .register_ack_pending(0x77, 0x0000, &[0, 1, 2])
                .is_some()
        );
        from = waits.borrow().len();
        for _ in 0..3 {
            block_on(app.step()).unwrap();
        }
        // The ACK arrives with the third poll.
        assert!(
            app.device_mut()
                .bdb_mut()
                .zdo_mut()
                .aps_mut()
                .confirm_ack(0x0000, 0x77)
        );
        for _ in 0..2 {
            block_on(app.step()).unwrap();
        }
    }
    let waits = waits.into_inner();
    let polls = poll_counts.into_inner();
    let after = &waits[from..];
    assert!(
        after[..3]
            .iter()
            .all(|wait| wait.timeout_ms == policy.fast_poll_ms
                && wait.sleep_depth == SleepDepth::Idle),
        "{after:?}"
    );
    for index in from + 1..from + 3 {
        assert!(
            polls[index] > polls[index - 1],
            "every fast timer wake polls the parent: {polls:?}"
        );
    }
    assert!(
        after[3..]
            .iter()
            .all(|wait| wait.timeout_ms == policy.slow_poll_ms
                && wait.sleep_depth == policy.slow_sleep_depth),
        "the acknowledged device is back on the slow poll: {after:?}"
    );
}

/// An OTA session keeps the CPU awake only while it is active: when the
/// server answers Query Next Image with NO_IMAGE_AVAILABLE (or any failure)
/// the session goes idle and the slow poll resumes at once, without a tail.
#[test]
fn an_ended_ota_session_leaves_no_fast_poll_tail() {
    let active = Cell::new(false);
    let aborts = Cell::new(0);
    let run = run_bounded(
        &BASE_POLICY,
        test_profile(),
        StuckOta {
            active: &active,
            aborts: &aborts,
        },
        // Image Notify: the session queries the server.
        |_| active.set(true),
        8,
        // The server's NO_IMAGE_AVAILABLE response ends the session.
        |step, _| {
            if step == 3 {
                active.set(false);
            }
        },
    );
    let after = run.after();
    assert!(
        after[..3].iter().all(|wait| *wait
            == WaitRequest {
                timeout_ms: BASE_POLICY.fast_poll_ms,
                sleep_depth: SleepDepth::Active,
            }),
        "the active session fast-polls awake: {after:?}"
    );
    assert!(
        after[3..].iter().all(|wait| *wait
            == WaitRequest {
                timeout_ms: BASE_POLICY.slow_poll_ms,
                sleep_depth: BASE_POLICY.slow_sleep_depth,
            }),
        "no window outlives the session: {after:?}"
    );
    assert_eq!(aborts.get(), 0);
    assert_eq!(run.record.total, 0, "an ended session is no anomaly");
}

/// Cold-join the sensor, leave it in the unique-TCLK window (the TC never
/// answers), make the next `poll_failures` polls and `tx_failures`
/// transmissions to the parent go unacknowledged, then step it for about
/// `run_ms` of simulated time.
///
/// Hardware reproduction (ESP32-C6 sensor joining the H2 NCP): the TC's
/// flash commit after Request-Key stopped its MAC ACKs for ~250 ms; three
/// unacknowledged polls armed the keepalive secure-rejoin retry, which ran
/// 5 s later inside the TCLK window, found the deliberately uncommissioned
/// staged record and halted the sensor with `SecurityFailure(Corrupt)`.
fn run_tclk_window_with_parent_failures(
    poll_failures: u32,
    tx_failures: u32,
    run_ms: u32,
) -> (
    bool,
    bool,
    Option<PersistentSecurityState>,
    Vec<DiagnosticEvent>,
) {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::empty(&store_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, &BASE_POLICY);
    script_cold_join(&mut device);
    let (joined, rejoin_pending) = {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake = RecordingWake::new(0, Vec::new(), &waits, &poll_counts, &delay_calls);
        let mut app = SensorApp::new(
            node,
            &BASE_POLICY,
            parts(
                wake,
                RecordingStatus { events: &status },
                NoOta,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .expect("construct sensor app");
        assert_eq!(block_on(app.initialize()), Ok(()));
        assert!(app.device().bdb().tclk_exchange_active());
        let mac = app.device_mut().mac_mut();
        mac.set_poll_failures(poll_failures);
        mac.set_tx_failures(tx_failures);
        let start = app.device().mac().monotonic_micros();
        while app.device().mac().monotonic_micros().wrapping_sub(start) < run_ms * 1_000 {
            assert_eq!(block_on(app.step()), Ok(()));
        }
        (
            app.device().is_joined(),
            app.device().secure_rejoin_pending(),
        )
    };
    let persisted = store.load().unwrap();
    let events = diagnostics.borrow().clone();
    (joined, rejoin_pending, persisted, events)
}

/// A parent that stays silent during the TCLK window abandons the
/// uncommitted join (fresh steering follows) instead of halting the node.
#[test]
fn a_silent_parent_during_the_tclk_window_abandons_the_join_without_halting() {
    let (joined, rejoin_pending, persisted, events) =
        run_tclk_window_with_parent_failures(u32::MAX, u32::MAX, 7_000);
    assert!(!joined, "the uncommitted join is abandoned: {events:#?}");
    assert!(
        !rejoin_pending,
        "no secure rejoin of an uncommitted network"
    );
    assert!(
        persisted.is_none_or(|state| !state.commissioned),
        "nothing commissioned was left behind"
    );
    assert!(events.iter().any(|event| matches!(
        event,
        DiagnosticEvent::CommissioningComplete { success: false }
    )));
    assert!(
        !events
            .iter()
            .any(|event| matches!(event, DiagnosticEvent::SecurityFailure(_)))
    );
}

/// A parent that only briefly missed its ACKs (here: three polls) and then
/// answers again cancels the keepalive rejoin it had armed, so the TCLK
/// exchange keeps running on the joined network.
#[test]
fn a_parent_that_answers_again_cancels_the_keepalive_rejoin() {
    let (joined, rejoin_pending, persisted, events) =
        run_tclk_window_with_parent_failures(3, 0, 7_000);
    assert!(joined, "the join survives a transient parent stall");
    assert!(
        !rejoin_pending,
        "the parent answered: no rejoin remains armed"
    );
    assert!(persisted.is_some_and(|state| !state.commissioned));
    assert!(
        !events
            .iter()
            .any(|event| matches!(event, DiagnosticEvent::SecurityFailure(_)))
    );
}

/// Device_annce retries after a cold join, with or without the coordinator
/// reaching the device first (a Configure Reporting from `0x0000` delivered
/// at the first poll). Returns the retries sent.
fn announce_retries_after_cold_join(coordinator_contact: bool) -> usize {
    static POLICY: SensorPolicy = SensorPolicy {
        announce_retries: 3,
        announce_retry_ms: 50,
        ..BASE_POLICY
    };
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::empty(&store_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, &POLICY);
    script_cold_join(&mut device);
    let batches = if coordinator_contact {
        vec![vec![configure_reporting_frame(
            ClusterId::TEMPERATURE,
            0x0000,
            0x29,
            &1i16.to_le_bytes(),
            1,
        )]]
    } else {
        Vec::new()
    };
    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake = RecordingWake::new(0, batches, &waits, &poll_counts, &delay_calls);
        let mut app = SensorApp::new(
            node,
            &POLICY,
            parts(
                wake,
                RecordingStatus { events: &status },
                NoOta,
                &environment_samples,
                &battery_samples,
                &heartbeats,
                &diagnostics,
            ),
        )
        .expect("construct sensor app");
        assert_eq!(block_on(app.initialize()), Ok(()));
        let start = app.device().mac().monotonic_micros();
        while app.device().mac().monotonic_micros().wrapping_sub(start) < 400_000 {
            assert_eq!(block_on(app.step()), Ok(()));
        }
        assert!(app.device().is_joined());
    }
    let events = diagnostics.borrow();
    if coordinator_contact {
        assert!(
            events
                .iter()
                .any(|event| matches!(event, DiagnosticEvent::ReportingConfigured { .. })),
            "{events:?}"
        );
    }
    events
        .iter()
        .filter(|event| matches!(event, DiagnosticEvent::DeviceAnnounceRetry { .. }))
        .count()
}

/// The Device_annce retries only exist so the coordinator learns the short
/// address; once it has reached the device by unicast they stop (the ESP32-C6
/// sensor announced itself 7 times during one HA-style interview).
#[test]
fn coordinator_contact_stops_the_device_announce_retries() {
    assert_eq!(announce_retries_after_cold_join(false), 3);
    assert_eq!(announce_retries_after_cold_join(true), 0);
}

fn identify_trigger_effect_frame(effect: u8, frame_counter: u32) -> MacFrame {
    let frame_control = ZclFrameHeader::build_frame_control(
        ZclFrameType::ClusterSpecific,
        false,
        ClusterDirection::ClientToServer,
        true,
    );
    zcl_data_frame(
        ClusterId::IDENTIFY,
        frame_control,
        frame_counter as u8,
        0x40,
        &[effect, 0x00],
        frame_counter,
    )
}

/// Identify is served by the stack: the app records it as Identify (not as
/// an unhandled command) and the status indicator blinks while it runs.
#[test]
fn identify_is_recorded_and_blinks_the_status_indicator() {
    let run = run_bounded(
        &BASE_POLICY,
        test_profile(),
        NoOta,
        |device| {
            device
                .mac_mut()
                .enqueue_poll_response(identify_frame(3, 0x50))
        },
        // 10 ms fast polls: past the 3 s IdentifyTime.
        500,
        |_, _| {},
    );
    assert!(run.diagnostics.iter().any(|event| matches!(
        event,
        DiagnosticEvent::Identify {
            command_id: 0x00,
            argument: 3
        }
    )));
    assert!(!run.diagnostics.iter().any(|event| matches!(
        event,
        DiagnosticEvent::UnhandledCommand {
            cluster_id: 0x0003,
            ..
        }
    )));
    let blinks: Vec<bool> = run
        .status
        .iter()
        .filter_map(|status| match status {
            SensorStatus::Identifying { on } => Some(*on),
            _ => None,
        })
        .collect();
    assert!(
        blinks.contains(&true) && blinks.contains(&false),
        "{:?}",
        run.status
    );
    assert!(
        matches!(run.status.last(), Some(SensorStatus::Joined { .. })),
        "IdentifyTime ran out: {:?}",
        run.status
    );
}

/// Trigger Effect (ZCL 3.5.2.3.3): a breathe is shown with the Identify
/// blink although IdentifyTime stays 0, and a Stop effect ends it.
#[test]
fn trigger_effect_blinks_until_it_ends_or_is_stopped() {
    let run = run_bounded(
        &BASE_POLICY,
        test_profile(),
        NoOta,
        |device| {
            device
                .mac_mut()
                .enqueue_poll_response(identify_trigger_effect_frame(0x01, 0x50))
        },
        20,
        |step, device| {
            if step == 8 {
                device
                    .mac_mut()
                    .enqueue_poll_response(identify_trigger_effect_frame(0xFF, 0x51));
            }
        },
    );
    assert!(run.diagnostics.iter().any(|event| matches!(
        event,
        DiagnosticEvent::Identify {
            command_id: 0x40,
            argument: 0x0001
        }
    )));
    let first = run
        .status
        .iter()
        .position(|status| matches!(status, SensorStatus::Identifying { .. }))
        .expect("the breathe effect blinks");
    assert!(
        run.status[first..]
            .iter()
            .any(|status| matches!(status, SensorStatus::Joined { .. })),
        "Stop ended the effect: {:?}",
        run.status
    );
}

// ── Hub interview simulation ────────────────────────────────────────────

/// A ZDO request from the coordinator (profile 0, endpoint 0).
fn zdo_request_frame(cluster_id: u16, payload: &[u8], frame_counter: u32) -> MacFrame {
    let aps_header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Data as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            ..Default::default()
        },
        dst_endpoint: Some(0),
        cluster_id: Some(cluster_id),
        profile_id: Some(0x0000),
        src_endpoint: Some(0),
        aps_counter: frame_counter as u8,
        ..Default::default()
    };
    let mut aps = [0u8; 96];
    let aps_len = aps_header.serialize(&mut aps);
    aps[aps_len..aps_len + payload.len()].copy_from_slice(payload);
    secured_nwk_frame(
        NwkFrameType::Data,
        OLD_SHORT,
        COORDINATOR,
        None,
        None,
        frame_counter,
        frame_counter as u8,
        &aps[..aps_len + payload.len()],
    )
}

/// ZCL Read Attributes (global 0x00, client to server).
fn read_attributes_frame(
    cluster_id: ClusterId,
    attributes: &[u16],
    frame_counter: u32,
) -> MacFrame {
    let frame_control = ZclFrameHeader::build_frame_control(
        ZclFrameType::Global,
        false,
        ClusterDirection::ClientToServer,
        false,
    );
    let payload: Vec<u8> = attributes
        .iter()
        .flat_map(|attribute| attribute.to_le_bytes())
        .collect();
    zcl_data_frame(
        cluster_id,
        frame_control,
        frame_counter as u8,
        0x00,
        &payload,
        frame_counter,
    )
}

/// The coordinator's APS acknowledgement of `acked` (a data frame the
/// device sent with the ACK request bit).
fn aps_ack_frame(acked: &ApsHeader, frame_counter: u32) -> MacFrame {
    let header = ApsHeader {
        frame_control: ApsFrameControl {
            frame_type: ApsFrameType::Ack as u8,
            delivery_mode: ApsDeliveryMode::Unicast as u8,
            ..Default::default()
        },
        dst_endpoint: acked.src_endpoint,
        cluster_id: acked.cluster_id,
        profile_id: acked.profile_id,
        src_endpoint: acked.dst_endpoint,
        aps_counter: acked.aps_counter,
        ..Default::default()
    };
    let mut aps = [0u8; 32];
    let aps_len = header.serialize(&mut aps);
    secured_nwk_frame(
        NwkFrameType::Data,
        OLD_SHORT,
        COORDINATOR,
        None,
        None,
        frame_counter,
        frame_counter as u8,
        &aps[..aps_len],
    )
}

/// APS header of a NWK data frame the device transmitted.
fn transmitted_aps_header(bytes: &[u8]) -> Option<ApsHeader> {
    transmitted_aps(bytes).map(|(header, _)| header)
}

/// APS header and payload of a NWK data frame the device transmitted.
fn transmitted_aps(bytes: &[u8]) -> Option<(ApsHeader, Vec<u8>)> {
    let (nwk, nwk_len) = NwkHeader::parse(bytes)?;
    if nwk.frame_control.frame_type != NwkFrameType::Data as u8 || !nwk.frame_control.security {
        return None;
    }
    let (security_header, security_len) = NwkSecurityHeader::parse(&bytes[nwk_len..])?;
    let aad_len = nwk_len + security_len;
    let mut aad = [0u8; 64];
    aad[..aad_len].copy_from_slice(&bytes[..aad_len]);
    aad[nwk_len] = (aad[nwk_len] & !0x07) | 0x05;
    let plaintext = NwkSecurity::new().decrypt(
        &aad[..aad_len],
        &bytes[aad_len..],
        &NETWORK_KEY,
        &security_header,
    )?;
    ApsHeader::parse(&plaintext).map(|(header, len)| (header, plaintext[len..].to_vec()))
}

/// One hub request, built with the coordinator's next NWK frame counter.
type HubRequest = Box<dyn Fn(u32) -> MacFrame>;

/// The requests of a typical hub interview of this sensor, in order:
/// descriptors, Basic and Power Configuration reads, reporting
/// configuration, and the initial measurement reads (twelve exchanges).
fn hub_interview_requests() -> Vec<HubRequest> {
    let [lo, hi] = OLD_SHORT.0.to_le_bytes();
    vec![
        Box::new(move |fc| zdo_request_frame(0x0002, &[fc as u8, lo, hi], fc)),
        Box::new(move |fc| zdo_request_frame(0x0005, &[fc as u8, lo, hi], fc)),
        Box::new(move |fc| zdo_request_frame(0x0004, &[fc as u8, lo, hi, 1], fc)),
        Box::new(|fc| read_attributes_frame(ClusterId::BASIC, &[0x0004, 0x0005], fc)),
        Box::new(|fc| read_attributes_frame(ClusterId::BASIC, &[0x0007, 0x0000], fc)),
        Box::new(|fc| read_attributes_frame(ClusterId::BASIC, &[0x4000], fc)),
        Box::new(|fc| read_attributes_frame(ClusterId::POWER_CONFIG, &[0x0020, 0x0021], fc)),
        Box::new(|fc| {
            configure_reporting_frame(
                ClusterId::TEMPERATURE,
                0x0000,
                0x29,
                &1i16.to_le_bytes(),
                fc,
            )
        }),
        Box::new(|fc| {
            configure_reporting_frame(ClusterId::HUMIDITY, 0x0000, 0x21, &1u16.to_le_bytes(), fc)
        }),
        Box::new(|fc| configure_reporting_frame(ClusterId::POWER_CONFIG, 0x0021, 0x20, &[1], fc)),
        Box::new(|fc| read_attributes_frame(ClusterId::TEMPERATURE, &[0x0000], fc)),
        Box::new(|fc| read_attributes_frame(ClusterId::HUMIDITY, &[0x0000], fc)),
    ]
}

/// Wake controller that also plays the hub and the parent's indirect queue.
///
/// The hub sends one request at a time: the next one reaches the parent
/// `latency_ms` after the device fetched (and, in the same service
/// iteration, answered) the previous one. The coordinator acknowledges
/// every device frame that requests an APS ACK at once. The parent holds
/// both until the device polls. Time advances only by the waits the device
/// requests.
struct HubWake<'a> {
    now: u32,
    requests: std::collections::VecDeque<HubRequest>,
    next_ready_at: Option<u32>,
    latency_ms: u32,
    /// The coordinator's next NWK frame counter.
    frame_counter: u32,
    /// Frames queued at the parent so far, and the queue position of the
    /// outstanding request.
    queued: usize,
    outstanding: Option<usize>,
    /// When each request reached the parent and when the device fetched it.
    ready: &'a RefCell<Vec<u32>>,
    delivered: &'a RefCell<Vec<u32>>,
    waits: &'a RefCell<Vec<(u32, WaitRequest)>>,
}

impl HubWake<'_> {
    fn queue(&mut self, mac: &mut MockMac, frame: MacFrame) -> usize {
        self.frame_counter += 1;
        mac.enqueue_poll_response(frame);
        self.queued += 1;
        self.queued - 1
    }
}

impl WakeController<MockMac> for HubWake<'_> {
    type Mark = u32;
    type Error = WaitFailure;

    fn is_recoverable(error: &WaitFailure) -> bool {
        error.recoverable
    }

    fn error_code(error: &WaitFailure) -> u32 {
        error.code
    }

    fn mark(&self) -> u32 {
        self.now
    }

    fn add_ms(mark: u32, duration_ms: u32) -> u32 {
        mark.wrapping_add(duration_ms)
    }

    fn elapsed_ms(later: u32, earlier: u32) -> u32 {
        later.wrapping_sub(earlier)
    }

    async fn wait(
        &mut self,
        mac: &mut MockMac,
        request: WaitRequest,
    ) -> Result<WakeReason, WaitFailure> {
        self.waits.borrow_mut().push((self.now, request));
        // The device polled right after the previous wait: a fetched request
        // was answered then.
        let fetched = self.queued - mac.queued_poll_responses();
        if let Some(position) = self.outstanding
            && fetched > position
        {
            self.outstanding = None;
            self.delivered.borrow_mut().push(self.now);
            if !self.requests.is_empty() {
                self.next_ready_at = Some(self.now + self.latency_ms);
            }
        }
        // The coordinator acknowledges what the device sent meanwhile.
        let acked: Vec<ApsHeader> = mac
            .tx_history()
            .iter()
            .filter(|record| record.dst == MacAddress::Short(PAN_ID, COORDINATOR))
            .filter_map(|record| transmitted_aps_header(record.payload.as_slice()))
            .filter(|header| {
                header.frame_control.ack_request
                    && header.frame_control.frame_type == ApsFrameType::Data as u8
            })
            .collect();
        mac.clear_tx_history();
        for header in acked {
            let frame = aps_ack_frame(&header, self.frame_counter);
            self.queue(mac, frame);
        }
        let end = self.now + request.timeout_ms;
        if self.outstanding.is_none()
            && let Some(ready_at) = self.next_ready_at
            && ready_at <= end
            && let Some(build) = self.requests.pop_front()
        {
            self.next_ready_at = None;
            self.ready.borrow_mut().push(ready_at);
            let frame = build(self.frame_counter);
            self.outstanding = Some(self.queue(mac, frame));
        }
        self.now = end;
        mac.delay_micros(request.timeout_ms.saturating_mul(1_000))
            .await;
        Ok(WakeReason::Timer)
    }

    async fn button_held_for(&mut self, _duration_ms: u32) -> bool {
        false
    }

    async fn delay_ms(&mut self, duration_ms: u32) {
        self.now = self.now.wrapping_add(duration_ms);
    }
}

/// Result of [`simulate_interview`].
#[derive(Debug)]
struct InterviewRun {
    /// When each request reached the parent / was fetched by the device.
    ready: Vec<u32>,
    delivered: Vec<u32>,
    /// Every wait the device requested: (start, request).
    waits: Vec<(u32, WaitRequest)>,
    diagnostics: Vec<DiagnosticEvent>,
    record: sensor_sed_app::AnomalyRecord,
}

impl InterviewRun {
    /// From the first request reaching the parent to the device fetching
    /// the last one.
    fn duration_ms(&self) -> u32 {
        self.delivered.last().unwrap() - self.ready.first().unwrap()
    }

    /// How long each request waited at the parent for the device's poll.
    fn hold_ms(&self) -> Vec<u32> {
        self.ready
            .iter()
            .zip(&self.delivered)
            .map(|(ready, delivered)| delivered - ready)
            .collect()
    }

    /// Time spent in waits of `timeout_ms` that started in `from..to`.
    fn time_in_waits_ms(&self, timeout_ms: u32, from: u32, to: u32) -> u32 {
        self.waits
            .iter()
            .filter(|(at, wait)| (from..to).contains(at) && wait.timeout_ms == timeout_ms)
            .map(|(_, wait)| wait.timeout_ms)
            .sum()
    }
}

/// Run a warm-resumed sensor while a hub interviews it from `start_ms` on,
/// for `steps` service iterations.
fn simulate_interview(
    policy: &'static SensorPolicy,
    requests: Vec<HubRequest>,
    start_ms: u32,
    latency_ms: u32,
    steps: usize,
) -> InterviewRun {
    let ready = RefCell::new(Vec::new());
    let delivered = RefCell::new(Vec::new());
    let waits = RefCell::new(Vec::new());
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x03), &store_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, policy);
    let total = requests.len();
    let record;
    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake = HubWake {
            now: 0,
            requests: requests.into(),
            next_ready_at: Some(start_ms),
            latency_ms,
            frame_counter: 0x100,
            queued: 0,
            outstanding: None,
            ready: &ready,
            delivered: &delivered,
            waits: &waits,
        };
        let mut app = SensorApp::new(
            node,
            policy,
            SensorSedParts {
                wake,
                status: NoStatus,
                environment: CountingEnvironment {
                    samples: &environment_samples,
                },
                battery: CountingBattery {
                    samples: &battery_samples,
                },
                ota: NoOta,
                actions: NoUserAction,
                supervisor: RecordingSupervisor {
                    heartbeats: &heartbeats,
                },
                diagnostics: RecordingDiagnostics {
                    events: &diagnostics,
                },
            },
        )
        .expect("valid interview policy");
        block_on(app.initialize()).unwrap();
        for _ in 0..steps {
            block_on(app.step()).unwrap();
        }
        record = *app.anomalies();
    }
    let run = InterviewRun {
        ready: ready.into_inner(),
        delivered: delivered.into_inner(),
        waits: waits.into_inner(),
        diagnostics: diagnostics.into_inner(),
        record,
    };
    assert!(run.delivered.len() <= total);
    run
}

/// The ESP32-C6 light-sleep sensor product's policy: 250 ms fast and 5 s
/// slow polls, a 60 s window after a silent resume and 120 s after a join,
/// 30 s activity windows and the default recovery (5 min/h budget).
static C6_LIGHT_SLEEP_POLICY: SensorPolicy = SensorPolicy {
    sample_interval_ms: 60_000,
    fast_poll_ms: 250,
    slow_poll_ms: 5_000,
    fresh_join_fast_ms: 120_000,
    restored_fast_ms: 60_000,
    interview_complete_grace_ms: 5_000,
    activity_fast_ms: 30_000,
    recovery: sensor_sed_app::RecoveryPolicy::DEFAULT,
    ..BASE_POLICY
};

/// The same product without activity windows or a budget (the behavior
/// before them).
static C6_WITHOUT_ACTIVITY_POLICY: SensorPolicy = SensorPolicy {
    activity_fast_ms: 0,
    recovery: sensor_sed_app::RecoveryPolicy {
        fast_poll_budget_ms: 0,
        ..sensor_sed_app::RecoveryPolicy::DEFAULT
    },
    ..C6_LIGHT_SLEEP_POLICY
};

/// Measured with this simulation (twelve sequential exchanges, 100 ms hub
/// latency) on the C6 light-sleep cadence: a hub that starts after the
/// resume window has closed took 21.75 s (first request at a poll) to
/// 24.35 s before activity windows, because every request answered without
/// an APS ACK request (Read Attributes) waited one 5 s slow poll at the
/// parent. With them the first request waits for the slow poll and every
/// later one for one fast poll: 2.75 s to 5.35 s.
#[test]
fn a_hub_interview_after_the_fast_windows_closed_runs_at_the_fast_cadence() {
    // The resume window (60 s) has long closed: the hub learned of the
    // device late (a Device_annce it never saw), or re-interviews it.
    let run = simulate_interview(
        &C6_LIGHT_SLEEP_POLICY,
        hub_interview_requests(),
        121_400,
        100,
        600,
    );
    assert_eq!(run.delivered.len(), 12, "{run:?}");
    let holds = run.hold_ms();
    assert_eq!(holds[0], 2_600, "the first request waits for the slow poll");
    assert!(holds[1..].iter().all(|hold| *hold <= 250), "{holds:?}");
    assert_eq!(run.duration_ms(), 2_600 + 11 * 250);
    assert_eq!(run.record.total, 0, "{:?}", run.diagnostics);

    // The same interview without activity windows: every Read Attributes
    // (its response requests no APS ACK, so nothing keeps the poll fast)
    // waits one slow poll.
    let before = simulate_interview(
        &C6_WITHOUT_ACTIVITY_POLICY,
        hub_interview_requests(),
        121_400,
        100,
        600,
    );
    assert_eq!(before.delivered.len(), 12);
    assert_eq!(before.duration_ms(), 24_350, "{:?}", before.hold_ms());
}

/// Once the hub goes quiet the device fast-polls for `activity_fast_ms`
/// after the last frame and then returns to the slow poll.
#[test]
fn the_activity_window_ends_activity_fast_ms_after_the_last_frame() {
    let run = simulate_interview(
        &C6_LIGHT_SLEEP_POLICY,
        hub_interview_requests(),
        122_400,
        100,
        600,
    );
    assert_eq!(run.delivered.len(), 12);
    let last = *run.delivered.last().unwrap();
    let window_end = last + 30_000;
    let tail: Vec<_> = run.waits.iter().filter(|(at, _)| *at >= last).collect();
    assert!(
        tail.iter()
            .take_while(|(at, _)| *at < window_end)
            .all(|(_, wait)| wait.timeout_ms == 250),
        "{tail:?}"
    );
    assert_eq!(
        tail.iter().find(|(at, _)| *at >= window_end),
        Some(&&(
            window_end,
            WaitRequest {
                timeout_ms: 5_000,
                sleep_depth: SleepDepth::Retention,
            }
        )),
        "{tail:?}"
    );
}

/// A peer that never stops talking (a read every 8 s, inside the 10 s
/// activity window) would keep the device fast-polling for good; the
/// hourly budget caps it at one budget per hour after the first, full
/// burst, records the anomaly, and leaves the requests to the slow poll.
#[test]
fn the_hourly_budget_bounds_fast_polling_under_endless_traffic() {
    static POLICY: SensorPolicy = SensorPolicy {
        sample_interval_ms: 60_000,
        fast_poll_ms: 250,
        slow_poll_ms: 5_000,
        fresh_join_fast_ms: 1_000,
        restored_fast_ms: 1_000,
        interview_complete_grace_ms: 1_000,
        activity_fast_ms: 10_000,
        recovery: sensor_sed_app::RecoveryPolicy {
            fast_poll_budget_ms: 60_000,
            ..DETERMINISTIC_RECOVERY
        },
        ..BASE_POLICY
    };
    const HOUR: u32 = 3_600_000;
    let reads = (0..1_400)
        .map(|_| -> HubRequest {
            Box::new(|fc| read_attributes_frame(ClusterId::BASIC, &[0x0004], fc))
        })
        .collect();
    let run = simulate_interview(&POLICY, reads, 10_000, 8_000, 4_000);
    let end = run.waits.last().unwrap().0;
    assert!(end > 3 * HOUR, "simulated {end} ms");
    let first_hour = run.time_in_waits_ms(250, 0, HOUR);
    let later_hours = [
        run.time_in_waits_ms(250, HOUR, 2 * HOUR),
        run.time_in_waits_ms(250, 2 * HOUR, 3 * HOUR),
    ];
    // A full bucket plus the hour's refill, then one refill per hour; the
    // ±2 s slack is the per-iteration accounting granularity.
    assert!(
        first_hour <= 2 * 60_000 + 2_000,
        "first hour: {first_hour} ms"
    );
    for fast in later_hours {
        assert!(
            (45_000..=62_000).contains(&fast),
            "later hours: {later_hours:?}"
        );
    }
    assert!(run.record.count(sensor_sed_app::AnomalyReason::FastPoll) >= 1);
    // The traffic itself still gets through on the slow poll.
    assert!(
        run.delivered.len() > 1_000,
        "{} delivered",
        run.delivered.len()
    );
}

/// Poll Control (0x0020) Fast Poll Stop: the client tells the device to
/// stop fast polling, so the activity window its own frame opened closes
/// at once instead of 30 s later.
#[test]
fn poll_control_fast_poll_stop_closes_the_activity_window() {
    static POLICY: SensorPolicy = SensorPolicy {
        activity_fast_ms: 30_000,
        recovery: sensor_sed_app::RecoveryPolicy {
            max_fast_poll_ms: 0,
            ..FAST_WINDOW_BOUND_POLICY.recovery
        },
        ..FAST_WINDOW_BOUND_POLICY
    };
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let status = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x03), &store_calls);
    let mut profile = DeviceProfile::new(
        1,
        0x0104,
        DeviceId::TEMPERATURE_SENSOR,
        PolledEnvironment {
            inner: TemperatureHumidityBattery::new(
                TemperatureRange {
                    min_centi_celsius: -4_000,
                    max_centi_celsius: 12_500,
                },
                BatteryDescriptor {
                    size: 4,
                    quantity: 2,
                    rated_voltage_100mv: 15,
                },
                EnvironmentalReporting::default(),
            ),
            poll_control: PollControlCluster::with_config(PollControlConfig {
                check_in_interval: 0,
                ..POLL_CONTROL_CONFIG
            }),
        },
    );
    let mut device = test_device(&profile, &POLICY);
    let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
    let wake = RecordingWake::new(0, Vec::new(), &waits, &poll_counts, &delay_calls);
    let mut app = SensorApp::new(
        node,
        &POLICY,
        parts(
            wake,
            RecordingStatus { events: &status },
            NoOta,
            &environment_samples,
            &battery_samples,
            &heartbeats,
            &diagnostics,
        ),
    )
    .unwrap();
    block_on(app.initialize()).unwrap();
    for _ in 0..20 {
        block_on(app.step()).unwrap();
    }
    let slow = waits.borrow().last().unwrap().timeout_ms;
    assert_eq!(slow, 2_000, "the resume window closed");

    // Any unicast frame (here an Identify Query) opens the activity window.
    app.device_mut()
        .mac_mut()
        .enqueue_poll_response(identify_query_frame(0x40));
    block_on(app.step()).unwrap();
    block_on(app.step()).unwrap();
    assert_eq!(waits.borrow().last().unwrap().timeout_ms, 250);

    // Fast Poll Stop closes it on the iteration that received it.
    app.device_mut()
        .mac_mut()
        .enqueue_poll_response(poll_control_frame(0x01, &[], 0x41));
    block_on(app.step()).unwrap();
    block_on(app.step()).unwrap();
    assert_eq!(waits.borrow().last().unwrap().timeout_ms, slow);

    // A Check-in Response asking for 2 s of fast polling gets 2 s: the
    // client's timeout governs, not the activity window of its frame.
    app.device_mut()
        .mac_mut()
        .enqueue_poll_response(poll_control_frame(0x00, &[1, 8, 0], 0x42));
    let from = waits.borrow().len();
    for _ in 0..20 {
        block_on(app.step()).unwrap();
    }
    let fast_ms: u32 = waits.borrow()[from..]
        .iter()
        .filter(|wait| wait.timeout_ms == 250)
        .map(|wait| wait.timeout_ms)
        .sum();
    assert!((2_000..=2_250).contains(&fast_ms), "{fast_ms} ms");
}

/// An OTA session holds the fast poll by itself: its frames (blocks,
/// responses) do not open activity windows that would outlive it or drain
/// the hourly budget during a long download.
#[test]
fn ota_session_frames_leave_no_activity_tail() {
    static POLICY: SensorPolicy = SensorPolicy {
        activity_fast_ms: 500,
        recovery: sensor_sed_app::RecoveryPolicy {
            fast_poll_budget_ms: 1_000,
            ..DETERMINISTIC_RECOVERY
        },
        ..BASE_POLICY
    };
    let active = Cell::new(false);
    let aborts = Cell::new(0);
    let run = run_bounded(
        &POLICY,
        test_profile(),
        StuckOta {
            active: &active,
            aborts: &aborts,
        },
        |_| active.set(true),
        8,
        |step, device| {
            if step < 3 {
                device
                    .mac_mut()
                    .enqueue_poll_response(identify_query_frame(0x60 + step as u32));
            } else if step == 3 {
                active.set(false);
            }
        },
    );
    let after = run.after();
    assert!(
        after[4..].iter().all(|wait| *wait
            == WaitRequest {
                timeout_ms: POLICY.slow_poll_ms,
                sleep_depth: POLICY.slow_sleep_depth,
            }),
        "no window outlives the session: {after:?}"
    );
    assert_eq!(run.record.total, 0, "{:?}", run.diagnostics);
}

/// OTA client whose session starts when the server's (raw) OTA command
/// arrives, like an Image Notify, and ends when the test says so.
struct NotifiedOta<'a> {
    active: &'a Cell<bool>,
}

impl<M, S, P> OtaLifecycle<M, S, P> for NotifiedOta<'_>
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
{
    const ENABLED: bool = true;

    fn is_active(&self, _profile: &P) -> bool {
        self.active.get()
    }

    fn next_deadline_ms(&self, _profile: &P) -> Option<u32> {
        None
    }

    async fn handle_event(
        &mut self,
        _node: &mut ZigbeeNode<'_, M, S, P>,
        event: &StackEvent,
    ) -> OtaEventOutcome {
        if matches!(
            event,
            StackEvent::CommandReceived { cluster_id, .. }
                if *cluster_id == ClusterId::OTA_UPGRADE.0
        ) {
            self.active.set(true);
            OtaEventOutcome::Handled {
                activation_pending: false,
            }
        } else {
            OtaEventOutcome::NotHandled
        }
    }

    async fn service(
        &mut self,
        _node: &mut ZigbeeNode<'_, M, S, P>,
        _elapsed_secs: u16,
    ) -> OtaServiceOutcome {
        OtaServiceOutcome::IDLE
    }

    fn activate(&mut self, _node: &mut ZigbeeNode<'_, M, S, P>) -> OtaActivationOutcome {
        unreachable!("nothing is staged");
    }

    fn abort(&mut self, _node: &mut ZigbeeNode<'_, M, S, P>) {}
}

/// The frame that starts an OTA session (the notify) hands the fast poll to
/// the session: when the server then has no image, no activity tail is left.
#[test]
fn an_ota_notify_leaves_no_activity_tail_after_its_session() {
    static POLICY: SensorPolicy = SensorPolicy {
        activity_fast_ms: 500,
        ..BASE_POLICY
    };
    let active = Cell::new(false);
    let run = run_bounded(
        &POLICY,
        test_profile(),
        NotifiedOta { active: &active },
        |device| {
            device
                .mac_mut()
                .enqueue_poll_response(raw_ota_command(0x70))
        },
        8,
        |step, _| {
            if step == 3 {
                active.set(false);
            }
        },
    );
    let after = run.after();
    assert_eq!(
        after[1],
        WaitRequest {
            timeout_ms: POLICY.fast_poll_ms,
            sleep_depth: SleepDepth::Active,
        },
        "the session fast-polls awake: {after:?}"
    );
    assert!(
        after[4..].iter().all(|wait| *wait
            == WaitRequest {
                timeout_ms: POLICY.slow_poll_ms,
                sleep_depth: POLICY.slow_sleep_depth,
            }),
        "no window outlives the session: {after:?}"
    );
}

/// Each Device_annce retry opens the activity window: a coordinator that
/// hears the announcement starts its interview now.
#[test]
fn a_device_announce_retry_opens_the_activity_window() {
    fn fast_waits_after_cold_join(activity_fast_ms: u32) -> usize {
        static WITH: SensorPolicy = SensorPolicy {
            announce_retries: 2,
            announce_retry_ms: 1_000,
            activity_fast_ms: 300,
            // The scripted join leaves its link-key exchange pending; bound
            // it so the device reaches its slow poll.
            recovery: sensor_sed_app::RecoveryPolicy {
                max_active_ms: 300,
                ..DETERMINISTIC_RECOVERY
            },
            ..BASE_POLICY
        };
        static WITHOUT: SensorPolicy = SensorPolicy {
            activity_fast_ms: 0,
            ..WITH
        };
        let policy = if activity_fast_ms == 0 {
            &WITHOUT
        } else {
            &WITH
        };
        let mut script = Script::new(policy, 0);
        script.beacon = true;
        let waits = RefCell::new(Vec::new());
        let poll_counts = RefCell::new(Vec::new());
        let delay_calls = Cell::new(0);
        let environment_samples = Cell::new(0);
        let battery_samples = Cell::new(0);
        let heartbeats = Cell::new(0);
        let diagnostics = RefCell::new(Vec::new());
        let status = RefCell::new(Vec::new());
        let store_calls = Cell::new(0);
        let mut store = CountingStore::empty(&store_calls);
        let mut profile = test_profile();
        let mut device = test_device(&profile, policy);
        script_cold_join(&mut device);
        {
            let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
            let wake = RecordingWake::new(0, Vec::new(), &waits, &poll_counts, &delay_calls);
            let mut app = SensorApp::new(
                node,
                policy,
                parts(
                    wake,
                    RecordingStatus { events: &status },
                    NoOta,
                    &environment_samples,
                    &battery_samples,
                    &heartbeats,
                    &diagnostics,
                ),
            )
            .unwrap();
            block_on(app.initialize()).unwrap();
            assert!(app.device().is_joined());
            for _ in 0..200 {
                block_on(app.step()).unwrap();
            }
        }
        let retries = diagnostics
            .borrow()
            .iter()
            .filter(|event| matches!(event, DiagnosticEvent::DeviceAnnounceRetry { .. }))
            .count();
        assert_eq!(retries, 2);
        // Fast waits after the 100 ms join window.
        waits
            .borrow()
            .iter()
            .skip_while(|wait| wait.timeout_ms == 10)
            .filter(|wait| wait.timeout_ms == 10)
            .count()
    }
    assert_eq!(fast_waits_after_cold_join(0), 0);
    // Two retries, 300 ms of 10 ms polls each.
    assert_eq!(fast_waits_after_cold_join(300), 2 * 30);
}

// ── User windows and an exhausted fast-poll budget ──────────────────────

/// Wake controller with a button the test presses between steps; time
/// advances by each timer wait.
struct ButtonWake<'a> {
    now: &'a Cell<u32>,
    press: &'a Cell<bool>,
    waits: &'a RefCell<Vec<(u32, WaitRequest)>>,
}

impl WakeController<MockMac> for ButtonWake<'_> {
    type Mark = u32;
    type Error = WaitFailure;

    fn is_recoverable(error: &WaitFailure) -> bool {
        error.recoverable
    }

    fn error_code(error: &WaitFailure) -> u32 {
        error.code
    }

    fn mark(&self) -> u32 {
        self.now.get()
    }

    fn add_ms(mark: u32, duration_ms: u32) -> u32 {
        mark.wrapping_add(duration_ms)
    }

    fn elapsed_ms(later: u32, earlier: u32) -> u32 {
        later.wrapping_sub(earlier)
    }

    async fn wait(
        &mut self,
        mac: &mut MockMac,
        request: WaitRequest,
    ) -> Result<WakeReason, WaitFailure> {
        self.waits.borrow_mut().push((self.now.get(), request));
        if self.press.take() {
            return Ok(WakeReason::Button);
        }
        self.now
            .set(self.now.get().wrapping_add(request.timeout_ms));
        mac.delay_micros(request.timeout_ms.saturating_mul(1_000))
            .await;
        Ok(WakeReason::Timer)
    }

    async fn button_held_for(&mut self, _duration_ms: u32) -> bool {
        false
    }

    async fn delay_ms(&mut self, duration_ms: u32) {
        self.now.set(self.now.get().wrapping_add(duration_ms));
    }
}

/// Small-scale policy whose 2 s hourly budget a talkative peer exhausts
/// within a few hundred 10 ms fast polls (activity windows of 100 ms). The
/// join window (2 s) outlasts the bounded pending work of the scripted cold
/// join (300 ms), so the waits after a join show whether it opened.
const fn budget_policy() -> SensorPolicy {
    SensorPolicy {
        fresh_join_fast_ms: 2_000,
        restored_fast_ms: 100,
        interview_complete_grace_ms: 500,
        activity_fast_ms: 100,
        join_retry_ms: 100,
        recovery: sensor_sed_app::RecoveryPolicy {
            fast_poll_budget_ms: 2_000,
            max_active_ms: 300,
            ..DETERMINISTIC_RECOVERY
        },
        ..BASE_POLICY
    }
}

/// Fast-poll time in the waits that started at or after `from` (ms of the
/// wake clock), up to `span` later.
fn fast_ms_after(waits: &RefCell<Vec<(u32, WaitRequest)>>, from: u32, span: u32) -> u32 {
    waits
        .borrow()
        .iter()
        .filter(|(at, wait)| (from..from + span).contains(at) && wait.timeout_ms == 10)
        .map(|(_, wait)| wait.timeout_ms)
        .sum()
}

/// Run a resumed sensor with `actions` until a peer that never stops
/// talking (an Identify Query every iteration) has exhausted its fast-poll
/// budget, then let it go quiet; `then` continues the run.
fn with_exhausted_budget<A: sensor_sed_app::UserActionPolicy>(
    policy: &'static SensorPolicy,
    actions: A,
    then: impl FnOnce(
        &mut dyn FnMut(),
        &mut dyn FnMut(&mut dyn FnMut(&mut ZigbeeDevice<MockMac, EndDevice>)),
        &Cell<bool>,
        &dyn Fn() -> u32,
    ),
) -> (Vec<(u32, WaitRequest)>, Vec<DiagnosticEvent>) {
    let press = Cell::new(false);
    let clock = Cell::new(0);
    let waits = RefCell::new(Vec::new());
    let environment_samples = Cell::new(0);
    let battery_samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x02), &store_calls);
    let mut profile = test_profile();
    let mut device = test_device(&profile, policy);
    {
        let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
        let wake = ButtonWake {
            now: &clock,
            press: &press,
            waits: &waits,
        };
        let app = RefCell::new(
            SensorApp::new(
                node,
                policy,
                SensorSedParts {
                    wake,
                    status: NoStatus,
                    environment: CountingEnvironment {
                        samples: &environment_samples,
                    },
                    battery: CountingBattery {
                        samples: &battery_samples,
                    },
                    ota: NoOta,
                    actions,
                    supervisor: RecordingSupervisor {
                        heartbeats: &heartbeats,
                    },
                    diagnostics: RecordingDiagnostics {
                        events: &diagnostics,
                    },
                },
            )
            .expect("valid budget policy"),
        );
        block_on(app.borrow_mut().initialize()).unwrap();
        let exhausted = |events: &RefCell<Vec<DiagnosticEvent>>| {
            events.borrow().iter().any(|event| {
                matches!(
                    event,
                    DiagnosticEvent::Anomaly {
                        reason: sensor_sed_app::AnomalyReason::FastPoll,
                        ..
                    }
                )
            })
        };
        let mut counter = 0x100u32;
        for _ in 0..2_000 {
            if exhausted(&diagnostics) {
                break;
            }
            counter += 1;
            app.borrow_mut()
                .device_mut()
                .mac_mut()
                .enqueue_poll_response(identify_query_frame(counter));
            block_on(app.borrow_mut().step()).unwrap();
        }
        assert!(exhausted(&diagnostics), "the peer exhausted the budget");
        // Quiet: only slow polls are left (the budget refills 2 s per hour).
        for _ in 0..5 {
            block_on(app.borrow_mut().step()).unwrap();
        }
        let quiet = waits.borrow().last().unwrap().1;
        assert_eq!(quiet.timeout_ms, policy.slow_poll_ms, "{quiet:?}");
        let mut step = || block_on(app.borrow_mut().step()).unwrap();
        let mut with_device = |f: &mut dyn FnMut(&mut ZigbeeDevice<MockMac, EndDevice>)| {
            f(app.borrow_mut().device_mut())
        };
        let now = || clock.get();
        then(&mut step, &mut with_device, &press, &now);
    }
    (waits.into_inner(), diagnostics.into_inner())
}

/// ForceReport is how a product with a slow poll is reached for an OTA
/// install (`SensorPolicy::ota_reachable`): its window opens even when the
/// budget is empty (it is charged, not blocked).
#[test]
fn a_force_report_press_opens_its_window_with_an_exhausted_budget() {
    static POLICY: SensorPolicy = budget_policy();
    let pressed_at = Cell::new(0);
    let (waits, _) = with_exhausted_budget(
        &POLICY,
        sensor_sed_app::ForceReportAction,
        |step, _, press, now| {
            pressed_at.set(now());
            press.set(true);
            for _ in 0..80 {
                step();
            }
        },
    );
    let waits = RefCell::new(waits);
    let fast = fast_ms_after(&waits, pressed_at.get(), 2_000);
    assert!(
        (490..=520).contains(&fast),
        "the 500 ms force-report window: {fast} ms of fast polls"
    );
}

/// Ordinary troubleshooting: the hub removes a device whose interview
/// failed (a Leave), the user pairs it again with the button. The new join
/// gets its join window although the previous session had used up the
/// budget.
#[test]
fn a_button_join_after_a_removal_gets_its_join_window_with_an_exhausted_budget() {
    static POLICY: SensorPolicy = budget_policy();
    let joined_at = Cell::new(0);
    let (waits, diagnostics) = with_exhausted_budget(
        &POLICY,
        sensor_sed_app::ToggleJoinAction,
        |step, with_device, press, now| {
            with_device(&mut |device| {
                device
                    .mac_mut()
                    .enqueue_poll_response(leave_request(false, 0x900))
            });
            for _ in 0..3 {
                step();
            }
            with_device(&mut |device| {
                assert!(!device.is_joined(), "the hub removed it");
                script_cold_join(device);
            });
            press.set(true);
            step();
            with_device(&mut |device| assert!(device.is_joined(), "the button joined it"));
            joined_at.set(now());
            for _ in 0..400 {
                step();
            }
        },
    );
    assert!(
        diagnostics
            .iter()
            .any(|event| matches!(event, DiagnosticEvent::ButtonJoin))
    );
    let waits = RefCell::new(waits);
    let fast = fast_ms_after(&waits, joined_at.get(), 3_000);
    assert!(
        fast >= 1_900,
        "the 2 s join window, not only the 300 ms of pending work: {fast} ms"
    );
}

/// The same removal on a product without a commissioning button: the
/// device joins again on its own after the backoff, and that join also
/// gets its window (a Leave ends the session and refills the budget).
#[test]
fn an_automatic_join_after_a_removal_gets_its_join_window() {
    static POLICY: SensorPolicy = budget_policy();
    let joined_at = Cell::new(None);
    let (waits, _) = with_exhausted_budget(&POLICY, NoUserAction, |step, with_device, _, now| {
        with_device(&mut |device| {
            device
                .mac_mut()
                .enqueue_poll_response(leave_request(false, 0x900))
        });
        step();
        with_device(&mut |device| {
            assert!(!device.is_joined(), "the hub removed it");
            script_cold_join(device);
        });
        for _ in 0..400 {
            step();
            let mut joined = false;
            with_device(&mut |device| joined = device.is_joined());
            if joined && joined_at.get().is_none() {
                joined_at.set(Some(now()));
            }
        }
    });
    let joined_at = joined_at.get().expect("the backoff joined it again");
    let waits = RefCell::new(waits);
    let fast = fast_ms_after(&waits, joined_at, 3_000);
    assert!(fast >= 1_900, "the 2 s join window: {fast} ms");
}

/// No Leave in between: the parent asked for a rejoin that failed, so the
/// device is off the network with its budget still exhausted. The user's
/// button join (here the pending secure rejoin) still gets the join window.
#[test]
fn a_button_join_without_a_leave_gets_its_join_window_with_an_exhausted_budget() {
    static POLICY: SensorPolicy = SensorPolicy {
        secure_rejoin_failure_limit: 0,
        // Not before the button: the device stays off the network.
        join_retry_ms: 60_000,
        recovery: sensor_sed_app::RecoveryPolicy {
            join_retry_max_ms: 60_000,
            ..budget_policy().recovery
        },
        ..budget_policy()
    };
    let joined_at = Cell::new(0);
    let (waits, diagnostics) = with_exhausted_budget(
        &POLICY,
        sensor_sed_app::JoinOnlyAction,
        |step, with_device, press, now| {
            with_device(&mut |device| {
                device.mac_mut().add_beacon(join_beacon(false));
                device
                    .mac_mut()
                    .enqueue_poll_response(leave_request(true, 0x900));
            });
            step();
            with_device(&mut |device| {
                assert!(!device.is_joined(), "the rejoin got no response");
                assert!(device.secure_rejoin_pending());
                device
                    .mac_mut()
                    .enqueue_poll_response(secured_rejoin_response(0x901));
            });
            press.set(true);
            step();
            with_device(&mut |device| {
                assert!(device.is_joined(), "the button rejoined it");
                assert_eq!(device.short_address(), NEW_SHORT.0);
            });
            joined_at.set(now());
            for _ in 0..400 {
                step();
            }
        },
    );
    assert!(
        diagnostics
            .iter()
            .any(|event| matches!(event, DiagnosticEvent::ButtonJoin))
    );
    let waits = RefCell::new(waits);
    let fast = fast_ms_after(&waits, joined_at.get(), 3_000);
    assert!(fast >= 1_900, "the 2 s join window: {fast} ms");
}

/// A product that gives its network up after failed secure rejoins
/// (`secure_rejoin_failure_limit`) joins afresh: a new session, whose
/// interview gets the join window although the old one used the budget up.
#[test]
fn a_fresh_join_after_giving_the_network_up_gets_its_join_window() {
    static POLICY: SensorPolicy = SensorPolicy {
        secure_rejoin_failure_limit: 1,
        ..budget_policy()
    };
    let joined_at = Cell::new(0);
    let (waits, diagnostics) =
        with_exhausted_budget(&POLICY, NoUserAction, |step, with_device, _, now| {
            // The parent asks for a rejoin; the secure rejoin then fails
            // without polling, which reaches the limit.
            with_device(&mut |device| {
                device
                    .mac_mut()
                    .enqueue_poll_response(leave_request(true, 0x900));
                device.mac_mut().set_tx_failures(ONE_REJOIN_TX_FAILURES);
                script_cold_join(device);
            });
            for _ in 0..3 {
                step();
                let mut joined = false;
                with_device(&mut |device| joined = device.is_joined());
                if joined {
                    break;
                }
            }
            with_device(&mut |device| assert!(device.is_joined(), "joined afresh"));
            joined_at.set(now());
            for _ in 0..400 {
                step();
            }
        });
    assert!(
        diagnostics
            .iter()
            .any(|event| matches!(event, DiagnosticEvent::SecureRejoinLimitReached { .. }))
    );
    let waits = RefCell::new(waits);
    let fast = fast_ms_after(&waits, joined_at.get(), 3_000);
    assert!(fast >= 1_900, "the 2 s join window: {fast} ms");
}

// ---------------------------------------------------------------------------
// What a client sees: fresh values, punctual Check-ins, its own settings
// ---------------------------------------------------------------------------

/// Every sample is one degree above the previous one.
struct RisingEnvironment<'a> {
    samples: &'a Cell<i16>,
}

impl EnvironmentSource for RisingEnvironment<'_> {
    type Error = ();

    async fn sample(&mut self) -> Result<EnvironmentReading, Self::Error> {
        self.samples.set(self.samples.get() + 1);
        Ok(EnvironmentReading {
            temperature_centi_celsius: self.samples.get() * 100,
            humidity_centi_percent: 5_050,
            pressure_tenth_kpa: None,
        })
    }
}

/// A battery at 50 %.
struct HalfBattery;

impl BatterySource for HalfBattery {
    type Error = ();

    async fn sample(&mut self) -> Result<Option<sensor_sed_app::BatteryReading>, Self::Error> {
        Ok(Some(sensor_sed_app::BatteryReading {
            millivolts: 2_900,
            measurement: BatteryMeasurement {
                voltage_100mv: 29,
                percentage_remaining: 100,
            },
        }))
    }
}

/// What a step of [`run_client_view`] left behind.
struct ClientView<'a> {
    step: usize,
    device: &'a mut ZigbeeDevice<MockMac, EndDevice>,
    poll_control: &'a mut PollControlCluster,
    /// Time slept since the start.
    slept_ms: u32,
    samples: i16,
}

impl ClientView<'_> {
    /// ZCL frames of `cluster` transmitted since the last call.
    fn take_frames(&mut self, cluster: ClusterId) -> Vec<Vec<u8>> {
        let frames = self
            .device
            .mac()
            .tx_history()
            .iter()
            .filter_map(|tx| transmitted_aps(tx.payload.as_slice()))
            .filter(|(header, _)| header.cluster_id == Some(cluster.0))
            .map(|(_, payload)| payload)
            .collect();
        self.device.mac_mut().clear_tx_history();
        frames
    }

    /// Reporting configuration of the measured value of `cluster`.
    fn reporting(&self, cluster: ClusterId) -> zigbee_zcl::foundation::reporting::ReportingConfig {
        self.device
            .reporting()
            .configs()
            .find(|(_, id, _)| *id == cluster.0)
            .expect("reporting configured")
            .2
            .clone()
    }
}

static CLIENT_VIEW_POLICY: SensorPolicy = SensorPolicy {
    sample_interval_ms: 30_000,
    fast_poll_ms: 250,
    slow_poll_ms: 30_000,
    restored_fast_ms: 250,
    ..NO_STATUS_POLICY
};

const THIRTY_SECOND_POLLS: PollControlConfig = PollControlConfig {
    check_in_interval: 0,
    long_poll_interval: 120,
    short_poll_interval: 1,
    fast_poll_timeout: 8,
    check_in_interval_min: 0,
    long_poll_interval_min: 4,
    fast_poll_timeout_max: 40,
    long_poll_interval_max: 0,
    check_in_response_timeout: 4,
};

/// A resumed, joined sensor that polls and samples every 30 s; `batches` are
/// the frames the parent holds at each wait.
fn run_client_view<A: sensor_sed_app::UserActionPolicy>(
    reporting: EnvironmentalReporting,
    poll_control: PollControlConfig,
    actions: A,
    batches: Vec<Vec<MacFrame>>,
    steps: usize,
    mut each_step: impl FnMut(ClientView<'_>),
) {
    let waits = RefCell::new(Vec::new());
    let poll_counts = RefCell::new(Vec::new());
    let delay_calls = Cell::new(0);
    let samples = Cell::new(0);
    let heartbeats = Cell::new(0);
    let diagnostics = RefCell::new(Vec::new());
    let store_calls = Cell::new(0);
    let mut store = CountingStore::with_state(commissioned_state(0x03), &store_calls);
    let mut profile = DeviceProfile::new(
        1,
        0x0104,
        DeviceId::TEMPERATURE_SENSOR,
        PolledEnvironment {
            inner: TemperatureHumidityBattery::new(
                TemperatureRange {
                    min_centi_celsius: -4_000,
                    max_centi_celsius: 12_500,
                },
                BatteryDescriptor {
                    size: 4,
                    quantity: 2,
                    rated_voltage_100mv: 15,
                },
                reporting,
            ),
            poll_control: PollControlCluster::with_config(poll_control),
        },
    );
    let mut device = test_device(&profile, &CLIENT_VIEW_POLICY);
    let node = ZigbeeNode::new(&mut device, &mut store, &mut profile);
    let wake: RecordingWake<'_> =
        RecordingWake::new(0, batches, &waits, &poll_counts, &delay_calls);
    let mut app = SensorApp::new(
        node,
        &CLIENT_VIEW_POLICY,
        SensorSedParts {
            wake,
            status: NoStatus,
            environment: RisingEnvironment { samples: &samples },
            battery: HalfBattery,
            ota: NoOta,
            actions,
            supervisor: RecordingSupervisor {
                heartbeats: &heartbeats,
            },
            diagnostics: RecordingDiagnostics {
                events: &diagnostics,
            },
        },
    )
    .unwrap();
    block_on(app.initialize()).unwrap();
    for step in 0..steps {
        block_on(app.step()).unwrap();
        let (device, poll_control) = app.device_and_poll_control_mut();
        each_step(ClientView {
            step,
            device,
            poll_control: poll_control.unwrap(),
            slept_ms: waits.borrow().iter().map(|wait| wait.timeout_ms).sum(),
            samples: samples.get(),
        });
    }
}

/// Sample and maximum reporting interval fall due at the same wake: the
/// report carries the sample of that wake, not the previous one.
#[test]
fn a_report_due_with_a_sample_carries_that_sample() {
    let mut reports = 0;
    run_client_view(
        EnvironmentalReporting {
            temperature_min_secs: 30,
            temperature_max_secs: 30,
            ..EnvironmentalReporting::default()
        },
        THIRTY_SECOND_POLLS,
        NoUserAction,
        Vec::new(),
        12,
        |mut view| {
            for report in view.take_frames(ClusterId::TEMPERATURE) {
                assert_eq!(report[2], 0x0A);
                let value = i16::from_le_bytes([report[6], report[7]]);
                assert_eq!(value, view.samples * 100, "step {}", view.step);
                reports += 1;
            }
        },
    );
    assert!(reports >= 8, "{reports} reports");
}

/// A Check-in interval that is no multiple of the long poll interval is
/// kept: 301 s with a 30 s poll, without shifting the later ones.
#[test]
fn check_ins_keep_an_interval_the_long_poll_does_not_divide() {
    let mut sent_at = Vec::new();
    run_client_view(
        EnvironmentalReporting::default(),
        PollControlConfig {
            check_in_interval: 1_204,
            ..THIRTY_SECOND_POLLS
        },
        NoUserAction,
        Vec::new(),
        70,
        |mut view| {
            if !view.take_frames(ClusterId::POLL_CONTROL).is_empty() {
                sent_at.push(view.slept_ms);
            }
        },
    );
    assert!(sent_at.len() >= 3, "{sent_at:?}");
    for (index, at) in sent_at.iter().enumerate() {
        assert_eq!(*at, 301_000 * (index as u32 + 1), "{sent_at:?}");
    }
}

/// After a removal the next network finds the product's reporting and Poll
/// Control values, not what the client of the old network configured.
#[test]
fn a_leave_drops_the_settings_of_the_old_network() {
    let check_in = zigbee_zcl::clusters::poll_control::ATTR_CHECK_IN_INTERVAL;
    let defaults = EnvironmentalReporting::default();
    let mut left = false;
    run_client_view(
        defaults,
        THIRTY_SECOND_POLLS,
        sensor_sed_app::JoinOnlyAction,
        vec![
            Vec::new(),
            Vec::new(),
            Vec::new(),
            vec![leave_request(false, 1)],
        ],
        6,
        |view| match view.step {
            0 => {
                let mut config = view.reporting(ClusterId::TEMPERATURE);
                config.max_interval = 0xFFFF;
                view.device
                    .reporting_mut()
                    .configure_for_cluster(1, ClusterId::TEMPERATURE.0, config)
                    .unwrap();
                view.poll_control
                    .attributes_mut()
                    .set(check_in, zigbee_zcl::data_types::ZclValue::U32(14_400))
                    .unwrap();
            }
            1 => {
                let config = view.reporting(ClusterId::TEMPERATURE);
                assert_eq!(config.max_interval, 0xFFFF);
                assert_eq!(view.poll_control.check_in_interval_qs(), 14_400);
            }
            _ if !view.device.is_joined() => {
                let config = view.reporting(ClusterId::TEMPERATURE);
                assert_eq!(config.max_interval, defaults.temperature_max_secs);
                assert_eq!(view.poll_control.check_in_interval_qs(), 0);
                left = true;
            }
            _ => {}
        },
    );
    assert!(left);
}

/// Minimum interval 0xFFFF with maximum 0 (ZCL r8 2.5.7.1.6) brings back the
/// default reporting of that attribute alone.
#[test]
fn a_client_can_revert_one_attribute_to_its_default_reporting() {
    let frame_control = ZclFrameHeader::build_frame_control(
        ZclFrameType::Global,
        false,
        ClusterDirection::ClientToServer,
        false,
    );
    let revert = [0, 0, 0, 0x29, 0xFF, 0xFF, 0, 0, 0, 0];
    let defaults = EnvironmentalReporting::default();
    let mut answered = false;
    run_client_view(
        defaults,
        THIRTY_SECOND_POLLS,
        NoUserAction,
        vec![
            vec![
                configure_reporting_frame(ClusterId::TEMPERATURE, 0, 0x29, &[50, 0], 1),
                configure_reporting_frame(ClusterId::HUMIDITY, 0, 0x21, &[50, 0], 2),
            ],
            Vec::new(),
            vec![zcl_data_frame(
                ClusterId::TEMPERATURE,
                frame_control,
                3,
                0x06,
                &revert,
                3,
            )],
        ],
        5,
        |mut view| {
            let responses = view.take_frames(ClusterId::TEMPERATURE);
            let temperature = view.reporting(ClusterId::TEMPERATURE);
            let intervals = (temperature.min_interval, temperature.max_interval);
            if view.step < 2 {
                assert_eq!(intervals, (1, 60));
                return;
            }
            answered |= responses.iter().any(|frame| frame[1..] == [3, 0x07, 0x00]);
            assert_eq!(
                intervals,
                (defaults.temperature_min_secs, defaults.temperature_max_secs)
            );
            let humidity = view.reporting(ClusterId::HUMIDITY);
            assert_eq!((humidity.min_interval, humidity.max_interval), (1, 60));
        },
    );
    assert!(answered);
}

/// The Power Descriptor names the battery and follows its measurement.
#[test]
fn the_power_descriptor_carries_the_measured_battery_level() {
    run_client_view(
        EnvironmentalReporting::default(),
        THIRTY_SECOND_POLLS,
        NoUserAction,
        Vec::new(),
        1,
        |view| {
            let mut bytes = [0u8; 2];
            let descriptor = view.device.bdb().zdo().power_descriptor();
            descriptor.serialize(&mut bytes).unwrap();
            assert_eq!(bytes, [0x40, 0x84], "disposable battery, 66 %");
        },
    );
}
