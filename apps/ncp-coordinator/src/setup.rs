//! Platform-independent composition of the NCP's Trust Center coordinator.
//!
//! Every NCP image composes the same stack: the coordinator device
//! (always on, mains powered, all 2.4 GHz channels, one Combined Interface
//! endpoint) around a parent MAC, the security journal guarded against
//! another EUI-64, and [`TrustCenterCoordinatorApp`] with the child, Trust
//! Center, APS-table and Green Power stores, wrapped in the [`TcPort`] the
//! [`Ncp`](crate::Ncp) dispatcher drives. [`compose`] builds it; the product
//! supplies the radio and the stores through [`CoordinatorParts`], and the
//! composition root owns every large object's storage through
//! [`CoordinatorSlots`].
//!
//! Storage: nothing here is a library static. Each slot is a
//! `&mut MaybeUninit<_>` the caller places where it wants it (a
//! `StaticCell` in internal RAM on the NCP images; a `#[link_section]`
//! static in external RAM for a hub that runs the NCP in-process), and every
//! object is constructed in place: no device-, journal- or app-sized value
//! crosses the stack.
//!
//! Stack: each step runs in its own non-inlined frame (device builder, MAC,
//! security, app), so no step's temporaries stack on another's. The NCP
//! images bound these chains with their stack gates
//! (`tools/*-ncp-stack-gate.args`, chain `boot`).

use core::mem::MaybeUninit;

use router_app::{
    ApsTableLifecycle, NoDiagnostics, NoObserver, NoStatus, NoSupervisor, PersistentChildren,
    RouterAppError, RouterParts, RouterPolicy, TrustCenterCoordinatorApp,
};
use zigbee_aps::PROFILE_HOME_AUTOMATION;
use zigbee_mac::ParentMacDriver;
use zigbee_runtime::ZigbeeDevice;
use zigbee_runtime::builder::DeviceBuilder;
use zigbee_runtime::child_store::ChildTableStore;
use zigbee_runtime::gp_store::GpProxyStore;
use zigbee_runtime::node::ZigbeeNode;
use zigbee_runtime::power::PowerMode;
use zigbee_runtime::profile::{ApplicationProfile, DeviceProfile, RangeExtender};
use zigbee_runtime::role::Router;
use zigbee_runtime::security_store::{SecurityStateStore, SecurityStoreError};
use zigbee_runtime::trust_center_store::TrustCenterDeviceStore;
use zigbee_types::ChannelMask;
use zigbee_zcl::DeviceId;
use zigbee_zcl::clusters::basic::PowerSource;

use crate::ncp::{Ncp, NcpIdentity};
use crate::tc::TcPort;

/// The NCP's own application profile: endpoint 1, Home Automation,
/// Combined Interface. Host applications register their endpoints at run
/// time (`NWK_ADD_ENDPOINT`).
pub type NcpProfile = DeviceProfile<RangeExtender>;

/// [`NcpProfile`] with the NCP's endpoint, profile and device IDs.
pub const fn ncp_profile() -> NcpProfile {
    DeviceProfile::new(
        1,
        PROFILE_HOME_AUTOMATION,
        DeviceId::COMBINED_INTERFACE,
        RangeExtender,
    )
}

/// The Trust Center coordinator of an NCP over MAC `M`, security store `S`,
/// child store `C`, Trust Center store `T` and APS-table lifecycle `A`
/// (`router_app::PersistentApsTables<_>` on the images,
/// `router_app::NoApsTables` without durable APS tables).
pub type NcpApp<'a, M, S, C, T, A> = TrustCenterCoordinatorApp<
    'a,
    M,
    S,
    NcpProfile,
    C,
    T,
    NoStatus,
    NoSupervisor,
    NoDiagnostics,
    NoObserver,
    A,
>;

/// [`NcpApp`] of the product parts `P`.
pub type AppOf<'a, P> = NcpApp<
    'a,
    <P as CoordinatorParts<'a>>::Mac,
    <P as CoordinatorParts<'a>>::Security,
    <P as CoordinatorParts<'a>>::Children,
    <P as CoordinatorParts<'a>>::TrustCenter,
    <P as CoordinatorParts<'a>>::ApsTables,
>;

/// The port [`compose`] returns: it borrows the app in its slot.
pub type PortOf<'a, P> = TcPort<&'a mut AppOf<'a, P>>;

/// Product identity and timing of the coordinator.
#[derive(Debug, Clone, Copy)]
pub struct CoordinatorConfig {
    /// Basic cluster `ManufacturerName`.
    pub manufacturer: &'static str,
    /// Basic cluster `ModelIdentifier`.
    pub model: &'static str,
    /// Join retry and receive-slice policy (the receive slice bounds one
    /// stack step, and with it the NCP loop's latency).
    pub policy: &'static RouterPolicy,
}

/// The parent MAC and the IEEE address it uses.
pub struct CoordinatorMac<M> {
    pub mac: M,
    /// The active EUI-64: a persisted override (`SYS_SET_IEEE`) when the
    /// product applied one to the MAC, else the factory address.
    pub ieee: [u8; 8],
}

/// The durable stores other than the security journal.
pub struct CoordinatorStores<C, T, A, G> {
    pub children: C,
    pub trust_center: T,
    pub aps_tables: A,
    pub green_power: G,
}

/// What a product supplies to [`compose`]: the radio as a parent MAC and
/// its NV stores, opened under the product's policy. Each method runs in
/// its own composition step, in this order: [`mac`](Self::mac),
/// [`open_security`](Self::open_security),
/// [`check_security`](Self::check_security),
/// [`open_stores`](Self::open_stores).
///
/// The implementing value normally owns the peripherals (radio, AES engine,
/// flash handle) until its methods consume them, and keeps whatever the
/// product reports about the opening (erased NV, an identity journal) for
/// the composition root to read afterwards.
///
/// Failures: the NV policy (`open_security`, `check_security`) reports
/// [`Self::Error`]. [`mac`](Self::mac) and [`open_stores`](Self::open_stores)
/// hand over large values by return and are infallible: the step that
/// receives them then builds the device or the app in place from a plain
/// return value, without a second copy of a `Result` payload on the boot
/// stack. A radio that cannot start leaves nothing to report (no host
/// session exists yet): `mac` does not return then (halt, reset, or park
/// the task); a product whose journals can fail to open does that in
/// `open_security`.
pub trait CoordinatorParts<'a> {
    type Mac: ParentMacDriver + 'a;
    type Security: SecurityStateStore + 'a;
    type Children: ChildTableStore + 'a;
    type TrustCenter: TrustCenterDeviceStore + 'a;
    type ApsTables: ApsTableLifecycle<Self::Mac, Self::Security, NcpProfile, Router> + 'a;
    type GreenPower: GpProxyStore + 'a;
    /// A product failure (radio, AES engine, flash, journal policy).
    type Error;

    /// The radio as a parent MAC (hardware AES installed, any IEEE
    /// override applied) and its active IEEE address. Does not return when
    /// the radio cannot start (see the trait documentation).
    fn mac(&mut self) -> CoordinatorMac<Self::Mac>;

    /// Open the security journal into `slot` (it may erase foreign or
    /// blank NV first, and select the product's role tag).
    fn open_security(
        &mut self,
        slot: &'a mut MaybeUninit<Self::Security>,
    ) -> Result<&'a mut Self::Security, Self::Error>;

    /// A product check after the identity guard (keys of another EUI-64
    /// are already cleared). Default: none.
    fn check_security(&mut self, _security: &mut Self::Security) -> Result<(), Self::Error> {
        Ok(())
    }

    /// Open the other journals (after `open_security` applied the
    /// product's opening policy to all of them).
    fn open_stores(
        &mut self,
    ) -> CoordinatorStores<Self::Children, Self::TrustCenter, Self::ApsTables, Self::GreenPower>;
}

/// Caller-owned storage for the composed objects (see the module
/// documentation). The `MaybeUninit` slots are written by [`compose`].
pub struct CoordinatorSlots<'a, P: CoordinatorParts<'a>> {
    pub profile: &'a mut MaybeUninit<NcpProfile>,
    pub device: &'a mut MaybeUninit<ZigbeeDevice<P::Mac, Router>>,
    pub security: &'a mut MaybeUninit<P::Security>,
    pub app: &'a mut MaybeUninit<AppOf<'a, P>>,
    pub green_power: &'a mut MaybeUninit<P::GreenPower>,
    /// The port the NCP loop drives (it borrows the app).
    pub port: &'a mut MaybeUninit<PortOf<'a, P>>,
}

/// Why [`compose`] failed. An NCP image cannot report any of these (the
/// LOG endpoint needs a session): it stops or resets.
#[derive(Debug)]
pub enum ComposeError<E> {
    /// The product's NV policy refused
    /// ([`CoordinatorParts::open_security`],
    /// [`CoordinatorParts::check_security`]).
    Parts(E),
    /// The MAC's IEEE address is all zeros or all ones.
    InvalidIeee,
    /// The security journal could not be checked against (or cleared for)
    /// the active IEEE address.
    SecurityGuard(SecurityStoreError),
    /// The coordinator app refused its stores.
    App(RouterAppError),
}

/// Compose the Trust Center coordinator in `slots` and return its port
/// (in `slots.port`).
///
/// The stack is composed but not started: the NCP starts it on the host's
/// `NWK_INIT` or `NWK_FORM`. Persisted keys and counters are never resumed
/// under another EUI-64 (`reset_security_state_if_identity_changed`).
/// `clock_ms`: monotonic milliseconds (indication timestamps, journal
/// pre-erase windows).
#[inline(never)]
pub fn compose<'a, P: CoordinatorParts<'a>>(
    slots: CoordinatorSlots<'a, P>,
    parts: &mut P,
    config: &CoordinatorConfig,
    clock_ms: fn() -> u32,
) -> Result<&'a mut PortOf<'a, P>, ComposeError<P::Error>> {
    let CoordinatorSlots {
        profile,
        device,
        security,
        app,
        green_power,
        port,
    } = slots;
    let profile = profile.write(ncp_profile());
    let (device, ieee) = coordinator_device(device, profile, parts, config)?;
    let security = coordinator_security(device, security, parts, ieee)?;
    let app = coordinator_app(
        app,
        green_power,
        ZigbeeNode::new(device, security, profile),
        parts,
        config.policy,
    )?;
    Ok(port.write(TcPort::new(app, ieee, clock_ms)))
}

/// The device in its slot and its IEEE address.
type PlacedDevice<'a, P> = (
    &'a mut ZigbeeDevice<<P as CoordinatorParts<'a>>::Mac, Router>,
    [u8; 8],
);

/// The coordinator device, built in place around the parent MAC, and its
/// IEEE address. This frame holds only the builder: the MAC is created in
/// [`device_builder`]'s frame, a sibling of the device assembly.
#[inline(never)]
fn coordinator_device<'a, P: CoordinatorParts<'a>>(
    slot: &'a mut MaybeUninit<ZigbeeDevice<P::Mac, Router>>,
    profile: &NcpProfile,
    parts: &mut P,
    config: &CoordinatorConfig,
) -> Result<PlacedDevice<'a, P>, ComposeError<P::Error>> {
    let mut ieee = [0; 8];
    // Assembled straight from the returned builder (no second copy of it in
    // this frame), then checked: on an unusable IEEE the slot holds a
    // device that was never started and the composition stops.
    let device = device_builder(profile, parts, config, &mut ieee).build_coordinator_into(slot);
    if ieee == [0; 8] || ieee == [0xFF; 8] {
        return Err(ComposeError::InvalidIeee);
    }
    Ok((device, ieee))
}

/// The configured device builder around the product's parent MAC; `ieee`
/// receives the active IEEE. A separate frame: the MAC's and the by-value
/// builder chain's temporaries are released before the device is
/// assembled.
#[inline(never)]
fn device_builder<'a, P: CoordinatorParts<'a>>(
    profile: &NcpProfile,
    parts: &mut P,
    config: &CoordinatorConfig,
    ieee: &mut [u8; 8],
) -> DeviceBuilder<P::Mac> {
    let CoordinatorMac { mac, ieee: active } = parts.mac();
    *ieee = active;
    ZigbeeDevice::builder(mac)
        .power_mode(PowerMode::AlwaysOn)
        .manufacturer(config.manufacturer)
        .model(config.model)
        .power_source(PowerSource::MainsSinglePhase)
        .channels(ChannelMask::ALL_2_4GHZ)
        .endpoint(
            profile.endpoint(),
            profile.profile_id(),
            profile.device_id(),
            |endpoint| profile.configure_endpoint(endpoint),
        )
}

/// The security journal, opened in its slot and guarded against another
/// EUI-64 (and by the product's own check).
#[inline(never)]
fn coordinator_security<'a, P: CoordinatorParts<'a>>(
    device: &mut ZigbeeDevice<P::Mac, Router>,
    slot: &'a mut MaybeUninit<P::Security>,
    parts: &mut P,
    ieee: [u8; 8],
) -> Result<&'a mut P::Security, ComposeError<P::Error>> {
    let security = parts.open_security(slot).map_err(ComposeError::Parts)?;
    device
        .reset_security_state_if_identity_changed(security, ieee)
        .map_err(ComposeError::SecurityGuard)?;
    parts
        .check_security(security)
        .map_err(ComposeError::Parts)?;
    Ok(security)
}

/// The Trust Center coordinator app, constructed in its slot, with the GP
/// combo's store in its own.
#[inline(never)]
fn coordinator_app<'a, P: CoordinatorParts<'a>>(
    slot: &'a mut MaybeUninit<AppOf<'a, P>>,
    green_power: &'a mut MaybeUninit<P::GreenPower>,
    node: ZigbeeNode<'a, P::Mac, P::Security, NcpProfile, Router>,
    parts: &mut P,
    policy: &'static RouterPolicy,
) -> Result<&'a mut AppOf<'a, P>, ComposeError<P::Error>> {
    let CoordinatorStores {
        children,
        trust_center,
        aps_tables,
        green_power: gp_store,
    } = parts.open_stores();
    let app = TrustCenterCoordinatorApp::new_with_aps_tables_into(
        slot,
        node,
        PersistentChildren::new(children),
        aps_tables,
        trust_center,
        policy,
        RouterParts::new(NoStatus, NoSupervisor, NoDiagnostics),
    )
    .map_err(ComposeError::App)?;
    // GP combo: Proxy and Sink Tables in the product's GP journal.
    app.set_green_power_store(green_power.write(gp_store));
    Ok(app)
}

/// The NCP dispatcher built in place in `slot` (`Ncp::new_into`). Its own
/// boot step, a sibling of [`compose`]: the link engine's construction
/// never stacks on the composition, nor on the NCP loop.
#[inline(never)]
pub fn new_ncp<const LOG_N: usize>(
    slot: &mut MaybeUninit<Ncp<LOG_N>>,
    identity: NcpIdentity,
    cookie: u32,
    now_us: u64,
) -> &mut Ncp<LOG_N> {
    Ncp::new_into(slot, identity, cookie, now_us)
}
