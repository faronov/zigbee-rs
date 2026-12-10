//! Platform-independent composition of the NCP's Trust Center coordinator.
//!
//! Every NCP image composes the same stack: the coordinator device
//! (always on, mains powered, all 2.4 GHz channels, one Combined Interface
//! endpoint) around a parent MAC, the security journal guarded against
//! another EUI-64, and [`TrustCenterCoordinatorApp`] with the child, Trust
//! Center, APS-table and Green Power stores, wrapped in the [`TcPort`] the
//! [`Ncp`](crate::Ncp) dispatcher drives. The product supplies the radio
//! and the stores through [`CoordinatorParts`]; the composition root owns
//! every large object's storage through [`CoordinatorSlots`].
//!
//! Two lifetimes of a composition:
//!
//! * [`compose`] — for the life of the firmware (the NCP images: their
//!   `SYS_RESET` resets the chip). The slots stay borrowed; nothing is ever
//!   dropped.
//! * [`compose_scoped`] — for one session: compose, run the session with
//!   the port, then tear everything down in reverse construction order
//!   (port, app, GP store, security journal, device with its MAC and radio,
//!   profile), so the same slots and the same radio can be composed again
//!   (an NCP inside a hub firmware restarts its task on `SYS_RESET`). Like
//!   `std::thread::scope`, the session only sees the port through a
//!   lifetime it cannot keep, so no reference into the slots outlives the
//!   teardown.
//!
//! Either way a [`ComposeError`] tears down what the failed composition
//! had already built, and the slots are uninitialised again.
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
    <P as CoordinatorParts>::Mac,
    <P as CoordinatorParts>::Security,
    <P as CoordinatorParts>::Children,
    <P as CoordinatorParts>::TrustCenter,
    <P as CoordinatorParts>::ApsTables,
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
///
/// Teardown ([`compose_scoped`], or a failed composition) drops the device
/// with its MAC, so the radio is released only if the PHY's `Drop` releases
/// it (disables the driver and unregisters its callbacks); a product that
/// composes again calls [`mac`](Self::mac) again and builds a new one.
///
/// The types own their data (`'static`): the composed objects borrow only
/// the slots.
pub trait CoordinatorParts {
    type Mac: ParentMacDriver + 'static;
    type Security: SecurityStateStore + 'static;
    type Children: ChildTableStore + 'static;
    type TrustCenter: TrustCenterDeviceStore + 'static;
    type ApsTables: ApsTableLifecycle<Self::Mac, Self::Security, NcpProfile, Router> + 'static;
    type GreenPower: GpProxyStore + 'static;
    /// A product failure (radio, AES engine, flash, journal policy).
    type Error;

    /// The radio as a parent MAC (hardware AES installed, any IEEE
    /// override applied) and its active IEEE address. Does not return when
    /// the radio cannot start (see the trait documentation).
    fn mac(&mut self) -> CoordinatorMac<Self::Mac>;

    /// Open the security journal into `slot` (it may erase foreign or
    /// blank NV first, and select the product's role tag). On `Err` the
    /// slot counts as uninitialised: a value written into it before the
    /// failure is never dropped (leaked, not dropped twice).
    fn open_security<'s>(
        &mut self,
        slot: &'s mut MaybeUninit<Self::Security>,
    ) -> Result<&'s mut Self::Security, Self::Error>;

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
/// documentation). The `MaybeUninit` slots are written by [`compose`] or
/// [`compose_scoped`]; between sessions of the latter they are
/// uninitialised.
pub struct CoordinatorSlots<'a, P: CoordinatorParts> {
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

/// Compose the Trust Center coordinator in `slots` for the life of the
/// firmware and return its port (in `slots.port`). On an error, what was
/// built is dropped again.
///
/// The stack is composed but not started: the NCP starts it on the host's
/// `NWK_INIT` or `NWK_FORM`. Persisted keys and counters are never resumed
/// under another EUI-64 (`reset_security_state_if_identity_changed`).
/// `clock_ms`: monotonic milliseconds (indication timestamps, journal
/// pre-erase windows).
#[inline(never)]
pub fn compose<'a, P: CoordinatorParts>(
    slots: CoordinatorSlots<'a, P>,
    parts: &mut P,
    config: &CoordinatorConfig,
    clock_ms: fn() -> u32,
) -> Result<&'a mut PortOf<'a, P>, ComposeError<P::Error>> {
    let mut built = Built::<'a, P>::new(slots);
    // SAFETY: the pointers come from `slots`, exclusive for `'a`, and
    // nothing is built yet.
    let port = unsafe { compose_into(&mut built, parts, config, clock_ms) }?;
    // Composed for `'a`: never torn down.
    built.init = 0;
    Ok(port)
}

/// Compose the Trust Center coordinator in `slots`, run `session` with its
/// port, then tear it down (also when the returned future is dropped
/// early), leaving the slots uninitialised for the next composition.
///
/// `session` normally builds the [`NcpLoop`](crate::NcpLoop) around the
/// port and runs it until a hook stops it (a host `SYS_RESET`). The port's
/// lifetime is chosen here and cannot escape `session`. Teardown drops, in
/// reverse construction order, the port, the app (with its child, Trust
/// Center and APS stores), the GP store, the security journal, the device
/// (with the MAC and its PHY) and the profile, and clears the host
/// indication queue; the next composition starts like a boot (the
/// coordinator resumes from its journals when the host sends `NWK_INIT`).
/// Leaking the returned future (`mem::forget`) skips the teardown: the
/// objects and the radio stay taken.
pub async fn compose_scoped<P, R>(
    slots: &mut CoordinatorSlots<'_, P>,
    parts: &mut P,
    config: &CoordinatorConfig,
    clock_ms: fn() -> u32,
    session: impl for<'n> AsyncFnOnce(&'n mut PortOf<'n, P>) -> R,
) -> Result<R, ComposeError<P::Error>>
where
    P: CoordinatorParts,
{
    let mut built = Built::<'_, P>::scoped(slots);
    // SAFETY: the pointers come from `slots`, exclusively borrowed for this
    // call, and nothing is built yet. The objects are dropped (by `built`)
    // before the borrow ends, and the port's lifetime is the session's.
    let port = unsafe { compose_into(&mut built, parts, config, clock_ms) }?;
    let result = session(port).await;
    built.teardown();
    Ok(result)
}

const PROFILE: u8 = 1 << 0;
const DEVICE: u8 = 1 << 1;
const SECURITY: u8 = 1 << 2;
const APP: u8 = 1 << 3;
const GREEN_POWER: u8 = 1 << 4;
const PORT: u8 = 1 << 5;

/// The slots as raw pointers and which of them hold a value. Dropping it
/// tears the initialised ones down.
struct Built<'n, P: CoordinatorParts> {
    profile: *mut MaybeUninit<NcpProfile>,
    device: *mut MaybeUninit<ZigbeeDevice<P::Mac, Router>>,
    security: *mut MaybeUninit<P::Security>,
    app: *mut MaybeUninit<AppOf<'n, P>>,
    green_power: *mut MaybeUninit<P::GreenPower>,
    port: *mut MaybeUninit<PortOf<'n, P>>,
    init: u8,
}

impl<'a, P: CoordinatorParts> Built<'a, P> {
    fn new(slots: CoordinatorSlots<'a, P>) -> Self {
        Self {
            profile: slots.profile,
            device: slots.device,
            security: slots.security,
            app: slots.app,
            green_power: slots.green_power,
            port: slots.port,
            init: 0,
        }
    }
}

impl<'n, P: CoordinatorParts> Built<'n, P> {
    /// The slots of `slots` for objects that live `'n`, no longer than this
    /// borrow of them. The app and port slots are typed for the slots'
    /// lifetime; only that lifetime parameter changes (same layout).
    fn scoped<'s>(slots: &'n mut CoordinatorSlots<'s, P>) -> Self {
        Self {
            profile: &mut *slots.profile,
            device: &mut *slots.device,
            security: &mut *slots.security,
            app: core::ptr::from_mut(&mut *slots.app).cast(),
            green_power: &mut *slots.green_power,
            port: core::ptr::from_mut(&mut *slots.port).cast(),
            init: 0,
        }
    }

    /// Drop the initialised objects in reverse construction order. Each
    /// one's borrows of the next (the port of the app, the app of the GP
    /// store, the security journal, the device and the profile) end before
    /// that one is dropped.
    fn teardown(&mut self) {
        if self.init == 0 {
            return;
        }
        let init = core::mem::take(&mut self.init);
        // SAFETY: a set bit means the slot holds a value written by this
        // composition and not dropped since; the bit was cleared above, so
        // nothing is dropped twice. Every reference handed out borrowed at
        // most `'n`, which ends here (the port first, then the app that
        // holds the references to the other slots).
        unsafe {
            if init & PORT != 0 {
                (*self.port).assume_init_drop();
            }
            if init & APP != 0 {
                (*self.app).assume_init_drop();
            }
            if init & GREEN_POWER != 0 {
                (*self.green_power).assume_init_drop();
            }
            if init & SECURITY != 0 {
                (*self.security).assume_init_drop();
            }
            if init & DEVICE != 0 {
                (*self.device).assume_init_drop();
            }
            if init & PROFILE != 0 {
                (*self.profile).assume_init_drop();
            }
        }
        // The previous session's undelivered indications.
        zigbee_runtime::host_passthrough::clear();
        let _ = zigbee_runtime::host_passthrough::take_dropped();
    }
}

impl<P: CoordinatorParts> Drop for Built<'_, P> {
    fn drop(&mut self) {
        self.teardown();
    }
}

/// Build every object into `built`'s slots, marking each one as it is
/// written.
///
/// # Safety
///
/// `built`'s pointers are valid, aligned and exclusive for `'n`, and
/// `built.init` is 0.
unsafe fn compose_into<'n, P: CoordinatorParts>(
    built: &mut Built<'n, P>,
    parts: &mut P,
    config: &CoordinatorConfig,
    clock_ms: fn() -> u32,
) -> Result<&'n mut PortOf<'n, P>, ComposeError<P::Error>> {
    // SAFETY (each dereference below): the caller's contract; each slot is
    // borrowed once, for `'n`.
    let profile = unsafe { &mut *built.profile }.write(ncp_profile());
    built.init |= PROFILE;
    let (device, ieee) = coordinator_device(unsafe { &mut *built.device }, profile, parts, config);
    built.init |= DEVICE;
    if ieee == [0; 8] || ieee == [0xFF; 8] {
        return Err(ComposeError::InvalidIeee);
    }
    let security = open_security(unsafe { &mut *built.security }, parts)?;
    built.init |= SECURITY;
    guard_security(device, security, parts, ieee)?;
    let app = coordinator_app(
        unsafe { &mut *built.app },
        unsafe { &mut *built.green_power },
        ZigbeeNode::new(device, security, profile),
        parts,
        config.policy,
    )?;
    built.init |= APP | GREEN_POWER;
    let port = unsafe { &mut *built.port }.write(TcPort::new(app, ieee, clock_ms));
    built.init |= PORT;
    Ok(port)
}

/// The device in its slot and its IEEE address.
type PlacedDevice<'a, P> = (
    &'a mut ZigbeeDevice<<P as CoordinatorParts>::Mac, Router>,
    [u8; 8],
);

/// The coordinator device, built in place around the parent MAC, and its
/// IEEE address (checked by the caller once the slot is marked). This
/// frame holds only the builder: the MAC is created in
/// [`device_builder`]'s frame, a sibling of the device assembly.
#[inline(never)]
fn coordinator_device<'a, P: CoordinatorParts>(
    slot: &'a mut MaybeUninit<ZigbeeDevice<P::Mac, Router>>,
    profile: &NcpProfile,
    parts: &mut P,
    config: &CoordinatorConfig,
) -> PlacedDevice<'a, P> {
    let mut ieee = [0; 8];
    // Assembled straight from the returned builder: no second copy of it
    // in this frame.
    let device = device_builder(profile, parts, config, &mut ieee).build_coordinator_into(slot);
    (device, ieee)
}

/// The configured device builder around the product's parent MAC; `ieee`
/// receives the active IEEE. A separate frame: the MAC's and the by-value
/// builder chain's temporaries are released before the device is
/// assembled.
#[inline(never)]
fn device_builder<P: CoordinatorParts>(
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

/// The security journal, opened in its slot by the product.
#[inline(never)]
fn open_security<'a, P: CoordinatorParts>(
    slot: &'a mut MaybeUninit<P::Security>,
    parts: &mut P,
) -> Result<&'a mut P::Security, ComposeError<P::Error>> {
    parts.open_security(slot).map_err(ComposeError::Parts)
}

/// The security journal guarded against another EUI-64, then by the
/// product's own check.
#[inline(never)]
fn guard_security<P: CoordinatorParts>(
    device: &mut ZigbeeDevice<P::Mac, Router>,
    security: &mut P::Security,
    parts: &mut P,
    ieee: [u8; 8],
) -> Result<(), ComposeError<P::Error>> {
    device
        .reset_security_state_if_identity_changed(security, ieee)
        .map_err(ComposeError::SecurityGuard)?;
    parts.check_security(security).map_err(ComposeError::Parts)
}

/// The Trust Center coordinator app, constructed in its slot, with the GP
/// combo's store in its own.
#[inline(never)]
fn coordinator_app<'a, P: CoordinatorParts>(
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
    // GP combo: Proxy and Sink Tables in the product's GP journal. On an
    // app error the GP store is dropped here, its slot untouched.
    app.set_green_power_store(green_power.write(gp_store));
    Ok(app)
}

/// The NCP dispatcher built in place in `slot` (`Ncp::new_into`). Its own
/// boot step, a sibling of [`compose`]: the link engine's construction
/// never stacks on the composition, nor on the NCP loop. A new session
/// builds a new dispatcher in the same slot (the `Ncp` holds no resources:
/// overwriting the previous one only forgets it).
#[inline(never)]
pub fn new_ncp<const LOG_N: usize>(
    slot: &mut MaybeUninit<Ncp<LOG_N>>,
    identity: NcpIdentity,
    cookie: u32,
    now_us: u64,
) -> &mut Ncp<LOG_N> {
    Ncp::new_into(slot, identity, cookie, now_us)
}
