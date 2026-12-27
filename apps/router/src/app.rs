//! Shared router/coordinator lifecycle and compile-time public frontends.

use core::future::Future;
use core::marker::PhantomData;

#[cfg(feature = "router")]
use zigbee_mac::ParentMacDriver;
use zigbee_mac::{MacDriver, MacError, PibAttribute, PibValue};
use zigbee_nwk::DeviceType;
use zigbee_runtime::aps_table_store::{ApsTableStore, ApsTableStoreError};
#[cfg(feature = "router")]
use zigbee_runtime::child_store::ChildTableStore;
use zigbee_runtime::child_store::{
    ChildDepartureOutcome, ChildLeaveCascadeOutcome, ChildReassignmentOutcome, ChildRemovalOutcome,
    ChildStoreError,
};
use zigbee_runtime::event_loop::{StackEvent, StartError, TickResult};
use zigbee_runtime::node::ZigbeeNode;
use zigbee_runtime::profile::ApplicationProfile;
use zigbee_runtime::role::{DeviceRole, EndDevice};
#[cfg(feature = "router")]
use zigbee_runtime::role::{RelayRouter, Router};
use zigbee_runtime::security_store::{ReplayCounterTombstone, SecurityStateStore};
#[cfg(feature = "trust-center")]
use zigbee_runtime::trust_center_runtime::TrustCenterRuntime;
#[cfg(feature = "trust-center")]
use zigbee_runtime::trust_center_store::TrustCenterDeviceStore;

use crate::capabilities::{NodeArchetype, RouterStatus, StatusSink, Supervisor};
use crate::children::NoChildren;
#[cfg(feature = "router")]
use crate::children::PersistentChildren;
use crate::diagnostics::{DiagnosticEvent, Diagnostics, summarize_stack_event};
use crate::error::RouterAppError;
#[cfg(feature = "rejoin-request")]
use crate::observer::RejoinRequest;
use crate::observer::{NoObserver, RouterObserver};
use crate::parts::RouterParts;
use crate::policy::RouterPolicy;

type RouterNode<'a, M, S, P, R> = ZigbeeNode<'a, M, S, P, R>;

/// Compile-time absence of durable APS binding/group storage.
#[derive(Debug, Default, Clone, Copy)]
pub struct NoApsTables;

/// Product-owned durable APS binding/group store.
pub struct PersistentApsTables<A> {
    store: A,
}

impl<A> PersistentApsTables<A> {
    pub const fn new(store: A) -> Self {
        Self { store }
    }

    pub const fn store(&self) -> &A {
        &self.store
    }

    pub fn store_mut(&mut self) -> &mut A {
        &mut self.store
    }

    pub fn into_inner(self) -> A {
        self.store
    }
}

/// Application events produced during one finite application step.
///
/// At most one event can come from the bounded receive path and at most one
/// from the subsequent runtime tick. Both are returned by value so a plug or
/// light composition root can synchronize fitted hardware from the profile
/// state after the stack has applied the command.
#[derive(Debug, Default)]
pub struct StepEvents {
    pub incoming: Option<StackEvent>,
    pub tick: Option<StackEvent>,
}

impl StepEvents {
    pub const fn is_empty(&self) -> bool {
        self.incoming.is_none() && self.tick.is_none()
    }

    pub fn iter(&self) -> impl Iterator<Item = &StackEvent> {
        self.incoming.iter().chain(self.tick.iter())
    }
}

/// The runtime tick's unit (`elapsed_tick_secs`): an idle window never
/// passes the next whole second of it (`idle-maintenance`).
#[cfg(feature = "idle-maintenance")]
const TICK_SECOND_US: u32 = 1_000_000;

/// Work counters of a joined router/coordinator core (wrapping), for
/// measuring what an idle node costs (issue #115): host benchmarks and
/// on-target diagnostics compare two readings ([`Self::since`]).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct MaintenanceCounters {
    /// Joined steps (one bounded receive window and its follow-up each).
    pub steps: u32,
    /// Runs of the time-driven runtime maintenance (the runtime tick:
    /// table aging, APS/NWK retries, reporting, security upkeep).
    pub maintenance: u32,
}

impl MaintenanceCounters {
    pub const ZERO: Self = Self {
        steps: 0,
        maintenance: 0,
    };

    /// The work done since `earlier` (a reading of the same core).
    pub const fn since(&self, earlier: &Self) -> Self {
        Self {
            steps: self.steps.wrapping_sub(earlier.steps),
            maintenance: self.maintenance.wrapping_sub(earlier.maintenance),
        }
    }
}

/// Idle-step state of a router core (`idle-maintenance`).
#[cfg(feature = "idle-maintenance")]
#[derive(Debug, Clone, Copy)]
struct IdleMaintenance {
    /// The last complete step found no timed work and nothing happened
    /// since: steps may skip the maintenance until it is due.
    quiescent: bool,
    /// The last joined step was an idle one.
    last_step_idle: bool,
    /// The last step received a frame.
    last_step_received: bool,
    /// When the maintenance (the runtime tick) last ran, MAC µs.
    last_run_us: u32,
    /// Longest next receive window set by the composition root, µs.
    wait_limit_us: Option<u32>,
    /// A deadline of the layer around the core (the Trust Center's next
    /// aging second), MAC µs: no idle window passes it, and a step at or
    /// after it is a complete one.
    outer_deadline_us: Option<u32>,
    counters: MaintenanceCounters,
}

#[cfg(feature = "idle-maintenance")]
impl IdleMaintenance {
    const fn new(now_us: u32) -> Self {
        Self {
            quiescent: false,
            last_step_idle: false,
            last_step_received: false,
            last_run_us: now_us,
            wait_limit_us: None,
            outer_deadline_us: None,
            counters: MaintenanceCounters::ZERO,
        }
    }
}

trait Archetype<R: DeviceRole> {
    const ID: NodeArchetype;
    const DEVICE_TYPE: DeviceType;
}

/// Statically selected startup path for one public frontend.
///
/// This is deliberately narrower than a platform or lifecycle trait: it
/// chooses only the first network transition. The shared steady-state loop
/// remains in [`RouterCore`], while each concrete archetype returns the exact
/// runtime future it is allowed to use.
trait StartupPath<R: DeviceRole>: Archetype<R> {
    fn start<'a, M, S, P>(
        node: &'a mut RouterNode<'_, M, S, P, R>,
    ) -> impl Future<Output = Result<u16, StartError>> + 'a
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile;
}

/// Statically selected pending-action tick path for one public frontend.
trait TickPath<R: DeviceRole>: Archetype<R> {
    fn tick<'a, M, S, P>(
        node: &'a mut RouterNode<'_, M, S, P, R>,
        elapsed_secs: u16,
    ) -> impl Future<Output = Result<TickResult, zigbee_runtime::node::NodeError>> + 'a
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile;
}

struct AlwaysOnEndDeviceArchetype;
#[cfg(feature = "router")]
struct RelayArchetype;
#[cfg(feature = "router")]
struct ParentArchetype;
#[cfg(feature = "router")]
struct DistributedArchetype;
#[cfg(feature = "router")]
struct CoordinatorArchetype;

impl Archetype<EndDevice> for AlwaysOnEndDeviceArchetype {
    const ID: NodeArchetype = NodeArchetype::AlwaysOnEndDevice;
    const DEVICE_TYPE: DeviceType = DeviceType::EndDevice;
}

#[cfg(feature = "router")]
impl Archetype<RelayRouter> for RelayArchetype {
    const ID: NodeArchetype = NodeArchetype::RelayRouter;
    const DEVICE_TYPE: DeviceType = DeviceType::Router;
}

#[cfg(feature = "router")]
impl Archetype<Router> for ParentArchetype {
    const ID: NodeArchetype = NodeArchetype::ParentRouter;
    const DEVICE_TYPE: DeviceType = DeviceType::Router;
}

#[cfg(feature = "router")]
impl Archetype<Router> for DistributedArchetype {
    const ID: NodeArchetype = NodeArchetype::DistributedRouter;
    const DEVICE_TYPE: DeviceType = DeviceType::Router;
}

#[cfg(feature = "router")]
impl Archetype<Router> for CoordinatorArchetype {
    const ID: NodeArchetype = NodeArchetype::Coordinator;
    const DEVICE_TYPE: DeviceType = DeviceType::Coordinator;
}

impl StartupPath<EndDevice> for AlwaysOnEndDeviceArchetype {
    fn start<'a, M, S, P>(
        node: &'a mut RouterNode<'_, M, S, P, EndDevice>,
    ) -> impl Future<Output = Result<u16, StartError>> + 'a
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
    {
        node.start_or_resume_steering()
    }
}

#[cfg(feature = "router")]
impl StartupPath<Router> for DistributedArchetype {
    fn start<'a, M, S, P>(
        node: &'a mut RouterNode<'_, M, S, P, Router>,
    ) -> impl Future<Output = Result<u16, StartError>> + 'a
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
    {
        node.start_or_resume_distributed_network()
    }
}

#[cfg(feature = "router")]
impl StartupPath<RelayRouter> for RelayArchetype {
    fn start<'a, M, S, P>(
        node: &'a mut RouterNode<'_, M, S, P, RelayRouter>,
    ) -> impl Future<Output = Result<u16, StartError>> + 'a
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
    {
        node.start_or_resume_steering()
    }
}

#[cfg(feature = "router")]
impl StartupPath<Router> for ParentArchetype {
    fn start<'a, M, S, P>(
        node: &'a mut RouterNode<'_, M, S, P, Router>,
    ) -> impl Future<Output = Result<u16, StartError>> + 'a
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
    {
        node.start_or_resume_steering()
    }
}

#[cfg(feature = "router")]
impl StartupPath<Router> for CoordinatorArchetype {
    fn start<'a, M, S, P>(
        node: &'a mut RouterNode<'_, M, S, P, Router>,
    ) -> impl Future<Output = Result<u16, StartError>> + 'a
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
    {
        node.start_or_resume_coordinator()
    }
}

impl TickPath<EndDevice> for AlwaysOnEndDeviceArchetype {
    fn tick<'a, M, S, P>(
        node: &'a mut RouterNode<'_, M, S, P, EndDevice>,
        elapsed_secs: u16,
    ) -> impl Future<Output = Result<TickResult, zigbee_runtime::node::NodeError>> + 'a
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
    {
        node.tick_steering_deferred_reset(elapsed_secs)
    }
}

#[cfg(feature = "router")]
impl TickPath<RelayRouter> for RelayArchetype {
    fn tick<'a, M, S, P>(
        node: &'a mut RouterNode<'_, M, S, P, RelayRouter>,
        elapsed_secs: u16,
    ) -> impl Future<Output = Result<TickResult, zigbee_runtime::node::NodeError>> + 'a
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
    {
        node.tick_steering_deferred_reset(elapsed_secs)
    }
}

#[cfg(feature = "router")]
impl TickPath<Router> for ParentArchetype {
    fn tick<'a, M, S, P>(
        node: &'a mut RouterNode<'_, M, S, P, Router>,
        elapsed_secs: u16,
    ) -> impl Future<Output = Result<TickResult, zigbee_runtime::node::NodeError>> + 'a
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
    {
        node.tick_steering_deferred_reset(elapsed_secs)
    }
}

#[cfg(feature = "router")]
impl TickPath<Router> for DistributedArchetype {
    fn tick<'a, M, S, P>(
        node: &'a mut RouterNode<'_, M, S, P, Router>,
        elapsed_secs: u16,
    ) -> impl Future<Output = Result<TickResult, zigbee_runtime::node::NodeError>> + 'a
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
    {
        node.tick_distributed_deferred_reset(elapsed_secs)
    }
}

#[cfg(feature = "router")]
impl TickPath<Router> for CoordinatorArchetype {
    fn tick<'a, M, S, P>(
        node: &'a mut RouterNode<'_, M, S, P, Router>,
        elapsed_secs: u16,
    ) -> impl Future<Output = Result<TickResult, zigbee_runtime::node::NodeError>> + 'a
    where
        M: MacDriver,
        S: SecurityStateStore,
        P: ApplicationProfile,
    {
        node.tick_coordinator_deferred_reset(elapsed_secs)
    }
}

enum ChildRestore {
    NotApplicable,
    #[cfg(feature = "router")]
    Restored(usize),
    #[cfg(feature = "router")]
    Discarded(ChildStoreError),
}

#[doc(hidden)]
pub enum ApsRestore {
    NotApplicable,
    Restored(usize),
    Discarded(ApsTableStoreError),
}

#[doc(hidden)]
pub trait ApsTableLifecycle<M, S, P, R>
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    R: DeviceRole,
{
    const DURABLE_APPLICATION_KEYS: bool;

    fn restore(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<ApsRestore, ApsTableStoreError>;

    fn persist_if_dirty(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<bool, ApsTableStoreError>;

    fn clear(&mut self, node: &mut RouterNode<'_, M, S, P, R>) -> Result<bool, ApsTableStoreError>;

    fn clear_stale_before_fresh(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<bool, ApsTableStoreError>;
}

impl<M, S, P, R> ApsTableLifecycle<M, S, P, R> for NoApsTables
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    R: DeviceRole,
{
    const DURABLE_APPLICATION_KEYS: bool = false;

    fn restore(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<ApsRestore, ApsTableStoreError> {
        Ok(ApsRestore::NotApplicable)
    }

    fn persist_if_dirty(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<bool, ApsTableStoreError> {
        Ok(false)
    }

    fn clear(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<bool, ApsTableStoreError> {
        Ok(false)
    }

    fn clear_stale_before_fresh(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<bool, ApsTableStoreError> {
        Ok(false)
    }
}

impl<M, S, P, R, A> ApsTableLifecycle<M, S, P, R> for PersistentApsTables<A>
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    R: DeviceRole,
    A: ApsTableStore,
{
    const DURABLE_APPLICATION_KEYS: bool = true;

    fn restore(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<ApsRestore, ApsTableStoreError> {
        match node.device_mut().restore_aps_tables(&mut self.store) {
            Ok(count) => Ok(ApsRestore::Restored(count)),
            Err(error @ (ApsTableStoreError::Corrupt | ApsTableStoreError::ForeignNetwork)) => {
                node.device_mut()
                    .clear_persisted_aps_tables(&mut self.store)?;
                Ok(ApsRestore::Discarded(error))
            }
            Err(error) => Err(error),
        }
    }

    fn persist_if_dirty(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<bool, ApsTableStoreError> {
        node.device_mut().save_aps_tables_if_dirty(&mut self.store)
    }

    fn clear(&mut self, node: &mut RouterNode<'_, M, S, P, R>) -> Result<bool, ApsTableStoreError> {
        node.device_mut()
            .clear_persisted_aps_tables(&mut self.store)?;
        Ok(true)
    }

    fn clear_stale_before_fresh(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<bool, ApsTableStoreError> {
        let should_clear = match self.store.stored_is_nonempty() {
            Ok(nonempty) => nonempty,
            Err(ApsTableStoreError::Corrupt | ApsTableStoreError::ForeignNetwork) => true,
            Err(error) => return Err(error),
        };
        if !should_clear {
            return Ok(false);
        }
        node.device_mut()
            .clear_persisted_aps_tables(&mut self.store)?;
        Ok(true)
    }
}

trait ChildLifecycle<M, S, P, R>
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    R: DeviceRole,
{
    fn restore(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<ChildRestore, ChildStoreError>;

    fn persist_if_dirty(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<bool, ChildStoreError>;

    fn clear(&mut self, node: &mut RouterNode<'_, M, S, P, R>) -> Result<bool, ChildStoreError>;

    fn clear_stale_before_fresh(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<bool, ChildStoreError>;

    fn stage_removal(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, R>,
        child_address: &[u8; 8],
    ) -> Result<bool, ChildStoreError>;

    fn pending_replay_tombstones(
        &mut self,
        node: &RouterNode<'_, M, S, P, R>,
    ) -> Result<[Option<[u8; 8]>; 2], ChildStoreError>;

    fn stage_reassignment(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<bool, ChildStoreError>;

    async fn service_pending_reassignment(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<ChildReassignmentOutcome, ChildStoreError>;

    fn stage_departure(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<bool, ChildStoreError>;

    async fn service_pending_departure(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<ChildDepartureOutcome, ChildStoreError>;

    #[cfg(feature = "trust-center")]
    fn complete_local_departure(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, R>,
        child_address: &[u8; 8],
    ) -> Result<bool, ChildStoreError>;

    fn stage_leave_cascade(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<bool, ChildStoreError>;

    async fn service_pending_leave_cascade(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<ChildLeaveCascadeOutcome, ChildStoreError>;

    async fn service_pending_removal(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, R>,
    ) -> Result<ChildRemovalOutcome, ChildStoreError>;
}

#[cfg(feature = "router")]
impl<M, S, P> ChildLifecycle<M, S, P, RelayRouter> for NoChildren
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
{
    fn restore(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, RelayRouter>,
    ) -> Result<ChildRestore, ChildStoreError> {
        Ok(ChildRestore::NotApplicable)
    }

    fn persist_if_dirty(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, RelayRouter>,
    ) -> Result<bool, ChildStoreError> {
        Ok(false)
    }

    fn clear(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, RelayRouter>,
    ) -> Result<bool, ChildStoreError> {
        Ok(false)
    }

    fn clear_stale_before_fresh(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, RelayRouter>,
    ) -> Result<bool, ChildStoreError> {
        Ok(false)
    }

    fn stage_removal(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, RelayRouter>,
        _child_address: &[u8; 8],
    ) -> Result<bool, ChildStoreError> {
        Ok(false)
    }

    fn pending_replay_tombstones(
        &mut self,
        _node: &RouterNode<'_, M, S, P, RelayRouter>,
    ) -> Result<[Option<[u8; 8]>; 2], ChildStoreError> {
        Ok([None, None])
    }

    fn stage_reassignment(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, RelayRouter>,
    ) -> Result<bool, ChildStoreError> {
        Ok(false)
    }

    async fn service_pending_reassignment(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, RelayRouter>,
    ) -> Result<ChildReassignmentOutcome, ChildStoreError> {
        Ok(ChildReassignmentOutcome::None)
    }

    fn stage_departure(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, RelayRouter>,
    ) -> Result<bool, ChildStoreError> {
        Ok(false)
    }

    async fn service_pending_departure(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, RelayRouter>,
    ) -> Result<ChildDepartureOutcome, ChildStoreError> {
        Ok(ChildDepartureOutcome::None)
    }

    #[cfg(feature = "trust-center")]
    fn complete_local_departure(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, RelayRouter>,
        _child_address: &[u8; 8],
    ) -> Result<bool, ChildStoreError> {
        Ok(false)
    }

    fn stage_leave_cascade(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, RelayRouter>,
    ) -> Result<bool, ChildStoreError> {
        Ok(false)
    }

    async fn service_pending_leave_cascade(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, RelayRouter>,
    ) -> Result<ChildLeaveCascadeOutcome, ChildStoreError> {
        Ok(ChildLeaveCascadeOutcome::None)
    }

    async fn service_pending_removal(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, RelayRouter>,
    ) -> Result<ChildRemovalOutcome, ChildStoreError> {
        Ok(ChildRemovalOutcome::None)
    }
}

impl<M, S, P> ChildLifecycle<M, S, P, EndDevice> for NoChildren
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
{
    fn restore(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, EndDevice>,
    ) -> Result<ChildRestore, ChildStoreError> {
        Ok(ChildRestore::NotApplicable)
    }

    fn persist_if_dirty(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, EndDevice>,
    ) -> Result<bool, ChildStoreError> {
        Ok(false)
    }

    fn clear(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, EndDevice>,
    ) -> Result<bool, ChildStoreError> {
        Ok(false)
    }

    fn clear_stale_before_fresh(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, EndDevice>,
    ) -> Result<bool, ChildStoreError> {
        Ok(false)
    }

    fn stage_removal(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, EndDevice>,
        _child_address: &[u8; 8],
    ) -> Result<bool, ChildStoreError> {
        Ok(false)
    }

    fn pending_replay_tombstones(
        &mut self,
        _node: &RouterNode<'_, M, S, P, EndDevice>,
    ) -> Result<[Option<[u8; 8]>; 2], ChildStoreError> {
        Ok([None, None])
    }

    fn stage_reassignment(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, EndDevice>,
    ) -> Result<bool, ChildStoreError> {
        Ok(false)
    }

    async fn service_pending_reassignment(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, EndDevice>,
    ) -> Result<ChildReassignmentOutcome, ChildStoreError> {
        Ok(ChildReassignmentOutcome::None)
    }

    fn stage_departure(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, EndDevice>,
    ) -> Result<bool, ChildStoreError> {
        Ok(false)
    }

    async fn service_pending_departure(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, EndDevice>,
    ) -> Result<ChildDepartureOutcome, ChildStoreError> {
        Ok(ChildDepartureOutcome::None)
    }

    #[cfg(feature = "trust-center")]
    fn complete_local_departure(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, EndDevice>,
        _child_address: &[u8; 8],
    ) -> Result<bool, ChildStoreError> {
        Ok(false)
    }

    fn stage_leave_cascade(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, EndDevice>,
    ) -> Result<bool, ChildStoreError> {
        Ok(false)
    }

    async fn service_pending_leave_cascade(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, EndDevice>,
    ) -> Result<ChildLeaveCascadeOutcome, ChildStoreError> {
        Ok(ChildLeaveCascadeOutcome::None)
    }

    async fn service_pending_removal(
        &mut self,
        _node: &mut RouterNode<'_, M, S, P, EndDevice>,
    ) -> Result<ChildRemovalOutcome, ChildStoreError> {
        Ok(ChildRemovalOutcome::None)
    }
}

#[cfg(feature = "router")]
impl<M, S, P, C> ChildLifecycle<M, S, P, Router> for PersistentChildren<C>
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
{
    fn restore(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, Router>,
    ) -> Result<ChildRestore, ChildStoreError> {
        match node.device_mut().restore_child_table(self.store_mut()) {
            Ok(count) => Ok(ChildRestore::Restored(count)),
            Err(error @ (ChildStoreError::Corrupt | ChildStoreError::ForeignNetwork)) => {
                // A corrupt or foreign snapshot must not remain available for a
                // later restart. Clearing through the runtime also drops any
                // live child state and pending Parent Announce work.
                node.device_mut()
                    .clear_persisted_child_table(self.store_mut())?;
                Ok(ChildRestore::Discarded(error))
            }
            Err(error) => Err(error),
        }
    }

    fn persist_if_dirty(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, Router>,
    ) -> Result<bool, ChildStoreError> {
        node.device_mut()
            .save_child_table_if_dirty(self.store_mut())
    }

    fn clear(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, Router>,
    ) -> Result<bool, ChildStoreError> {
        node.device_mut()
            .clear_persisted_child_table(self.store_mut())?;
        Ok(true)
    }

    fn clear_stale_before_fresh(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, Router>,
    ) -> Result<bool, ChildStoreError> {
        let should_clear = match self.store_mut().load() {
            Ok(None) => false,
            Ok(Some(table)) => !table.is_empty(),
            // A fresh network cannot trust a corrupt child record. Recover by
            // replacing it with the explicit empty snapshot.
            Err(ChildStoreError::Corrupt | ChildStoreError::ForeignNetwork) => true,
            Err(error) => return Err(error),
        };
        if !should_clear {
            return Ok(false);
        }
        node.device_mut()
            .clear_persisted_child_table(self.store_mut())?;
        Ok(true)
    }

    fn stage_removal(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, Router>,
        child_address: &[u8; 8],
    ) -> Result<bool, ChildStoreError> {
        node.device_mut()
            .stage_child_removal(self.store_mut(), child_address)
    }

    fn pending_replay_tombstones(
        &mut self,
        node: &RouterNode<'_, M, S, P, Router>,
    ) -> Result<[Option<[u8; 8]>; 2], ChildStoreError> {
        // Avoid touching flash on the steady-state path; restore/staging keeps
        // these role flags synchronized with the durable transactions.
        if !node.device().child_removal_pending() && !node.device().child_departure_pending() {
            return Ok([None, None]);
        }
        let Some(table) = self.store_mut().load()? else {
            return Ok([None, None]);
        };
        table.validate()?;
        Ok([
            table.pending_removal().map(|child| child.ieee_address),
            table.pending_departure().map(|child| child.ieee_address),
        ])
    }

    fn stage_reassignment(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, Router>,
    ) -> Result<bool, ChildStoreError> {
        node.device_mut()
            .stage_pending_child_reassignment(self.store_mut())
    }

    async fn service_pending_reassignment(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, Router>,
    ) -> Result<ChildReassignmentOutcome, ChildStoreError> {
        node.device_mut()
            .service_pending_child_reassignment(self.store_mut())
            .await
    }

    fn stage_departure(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, Router>,
    ) -> Result<bool, ChildStoreError> {
        node.device_mut()
            .stage_pending_child_departure(self.store_mut())
    }

    async fn service_pending_departure(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, Router>,
    ) -> Result<ChildDepartureOutcome, ChildStoreError> {
        node.device_mut()
            .service_pending_child_departure(self.store_mut())
            .await
    }

    #[cfg(feature = "trust-center")]
    fn complete_local_departure(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, Router>,
        child_address: &[u8; 8],
    ) -> Result<bool, ChildStoreError> {
        node.device_mut()
            .complete_local_child_departure(self.store_mut(), child_address)
    }

    fn stage_leave_cascade(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, Router>,
    ) -> Result<bool, ChildStoreError> {
        node.device_mut()
            .stage_pending_child_leave_cascade(self.store_mut())
    }

    async fn service_pending_leave_cascade(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, Router>,
    ) -> Result<ChildLeaveCascadeOutcome, ChildStoreError> {
        node.device_mut()
            .service_pending_child_leave_cascade(self.store_mut())
            .await
    }

    async fn service_pending_removal(
        &mut self,
        node: &mut RouterNode<'_, M, S, P, Router>,
    ) -> Result<ChildRemovalOutcome, ChildStoreError> {
        node.device_mut()
            .service_pending_child_removal(self.store_mut())
            .await
    }
}

/// Failed receive windows in a row that end the step with
/// [`RouterAppError::Mac`]: a radio that does not come back needs a reset, one
/// failed start does not.
const MAX_RECEIVE_FAILURES: u8 = 8;

/// Pause between an unrecoverable error and the reset.
///
/// A fault that is still there after the reset comes back at every boot, and
/// a boot costs flash (at least one security journal record, for the frame
/// counter reservation) and air time. With the 64 records of a pair of 4 KiB
/// sectors, the 2 880 boots a day this allows are 45 erases of a sector a day.
pub const FAULT_RESET_PAUSE_US: u32 = 30_000_000;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum EventControl {
    Continue,
    Stop,
}

/// When the next commissioning attempt may run.
///
/// A concrete deadline is held only while it is pending: once observed due it
/// collapses to [`RetrySchedule::Due`], so a deadline left behind while joined
/// or while a secured rejoin was pending can never alias into the future after
/// the 32-bit microsecond counter wraps (half range is about 35.8 minutes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum RetrySchedule {
    Due,
    At(u32),
    /// Factory-new after an explicit Leave: no automatic network search until
    /// the composition root calls `request_commissioning` (or power-cycles).
    AwaitingRequest,
}

/// Whether a pending factory reset transmits the NWK Leave.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ResetLeave {
    /// BDB factory reset: leave the network first.
    Announce,
    /// No frame ([`zigbee_bdb::BdbLayer::factory_reset_locally`]): a
    /// host-driven coordinator wipe. A pending reset that announces keeps
    /// announcing.
    Local,
}

/// What follows a committed factory reset.
///
/// Ordered by precedence: when several reasons are requested before the reset
/// commits, the most conservative one wins.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum AfterReset {
    /// Product-requested or recovery reset: steer again immediately.
    Recommission,
    /// A failed commissioning attempt left a partial join behind: keep the
    /// exponential backoff instead of restarting immediately.
    Backoff,
    /// Explicit Leave without rejoin (or Trust Center Remove-Device): stay
    /// factory-new and wait for an explicit commissioning request.
    AwaitRequest,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum LeaveCascadeControl {
    Inactive,
    Progress,
    Completed { rejoin: bool },
}

/// Whether a stored GP Proxy Table holds entries or is unreadable (and so
/// must be rewritten empty). Only a flash failure is an error.
#[cfg(feature = "green-power")]
fn stored_gp_proxy_table_needs_clear(
    store: &mut dyn zigbee_runtime::gp_store::GpProxyStore,
) -> Result<bool, RouterAppError> {
    use zigbee_runtime::gp_store::{GpStoreError, PersistentGpProxyTable};
    let mut snapshot = PersistentGpProxyTable::default();
    match store.load_into(&mut snapshot) {
        Ok(loaded) => Ok(loaded && !snapshot.is_empty()),
        Err(GpStoreError::Hardware) => Err(GpStoreError::Hardware.into()),
        Err(_) => Ok(true),
    }
}

struct RouterCore<'a, M, S, P, R, C, A, K, St, Sv, D, O>
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    R: DeviceRole,
{
    node: RouterNode<'a, M, S, P, R>,
    children: C,
    aps_tables: A,
    /// Product-owned durable Green Power Proxy Table store.
    #[cfg(feature = "green-power")]
    gp_store: Option<&'a mut dyn zigbee_runtime::gp_store::GpProxyStore>,
    policy: &'static RouterPolicy,
    parts: RouterParts<St, Sv, D>,
    last_tick_us: u32,
    retry: RetrySchedule,
    retry_delay_ms: u32,
    commissioning_attempts: u32,
    secure_rejoin_failures: u8,
    /// Receive windows in a row the radio did not open.
    receive_failures: u8,
    run_again_deadline_us: Option<u32>,
    last_identifying: Option<bool>,
    /// A factory reset is pending, and whether it transmits the NWK Leave
    /// (one byte, as the `bool` it replaced: TLSR8258 places the app in a
    /// fixed static slot).
    pending_factory_reset: Option<ResetLeave>,
    after_reset: AfterReset,
    pending_child_lifecycle_replay_commit: bool,
    initialized: bool,
    /// A joined network is not usable until every auxiliary restore and replay
    /// barrier succeeds. Also covers a failed activation during later rejoin.
    network_activation_pending: bool,
    /// Idle-step scheduling and work counters (`idle-maintenance`).
    #[cfg(feature = "idle-maintenance")]
    idle: IdleMaintenance,
    _archetype: PhantomData<K>,
    _observer: PhantomData<O>,
}

impl<'a, M, S, P, R, C, A, K, St, Sv, D, O> RouterCore<'a, M, S, P, R, C, A, K, St, Sv, D, O>
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    R: DeviceRole,
    C: ChildLifecycle<M, S, P, R>,
    A: ApsTableLifecycle<M, S, P, R>,
    K: StartupPath<R> + TickPath<R>,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    O: RouterObserver<M, R>,
{
    fn new(
        node: RouterNode<'a, M, S, P, R>,
        children: C,
        aps_tables: A,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        if !policy.is_valid() || matches!(parts.supervisor.max_wait_ms(), Some(0)) {
            return Err(RouterAppError::InvalidPolicy);
        }
        if node.device().is_sleepy() || !node.device().rx_on_when_idle() {
            return Err(RouterAppError::NotAlwaysOnDevice);
        }
        let actual = node.device().device_type();
        if actual != K::DEVICE_TYPE {
            return Err(RouterAppError::WrongDeviceType {
                expected: K::DEVICE_TYPE,
                actual,
            });
        }
        let mut node = node;
        let now = node.device().mac().monotonic_micros();
        #[cfg(feature = "application-link-key-installation")]
        node.device_mut()
            .set_application_link_key_installation_enabled(A::DURABLE_APPLICATION_KEYS);
        #[cfg(not(feature = "application-link-key-installation"))]
        if A::DURABLE_APPLICATION_KEYS {
            return Err(RouterAppError::ApplicationLinkKeyInstallationUnavailable);
        }
        node.device_mut()
            .set_binding_persistence_enabled(A::DURABLE_APPLICATION_KEYS);
        Ok(Self {
            node,
            children,
            aps_tables,
            #[cfg(feature = "green-power")]
            gp_store: None,
            policy,
            parts,
            last_tick_us: now,
            retry: RetrySchedule::Due,
            retry_delay_ms: policy.join_retry_initial_ms,
            commissioning_attempts: 0,
            secure_rejoin_failures: 0,
            receive_failures: 0,
            run_again_deadline_us: None,
            last_identifying: None,
            pending_factory_reset: None,
            after_reset: AfterReset::Recommission,
            pending_child_lifecycle_replay_commit: false,
            initialized: false,
            network_activation_pending: false,
            #[cfg(feature = "idle-maintenance")]
            idle: IdleMaintenance::new(now),
            _archetype: PhantomData,
            _observer: PhantomData,
        })
    }

    fn now_us(&self) -> u32 {
        self.node.device().mac().monotonic_micros()
    }

    fn deadline_due(now: u32, deadline: u32) -> bool {
        now.wrapping_sub(deadline) < 0x8000_0000
    }

    fn remaining_us(now: u32, deadline: u32) -> u32 {
        if Self::deadline_due(now, deadline) {
            0
        } else {
            deadline.wrapping_sub(now)
        }
    }

    fn max_wait_us(&self) -> u32 {
        let watchdog_limit = self
            .parts
            .supervisor
            .max_wait_ms()
            .map(|duration_ms| duration_ms.saturating_mul(1_000))
            .unwrap_or(self.policy.max_receive_slice_us);
        self.policy.max_receive_slice_us.min(watchdog_limit)
    }

    fn next_wait_us(&self, include_retry: bool) -> u32 {
        let now = self.now_us();
        let mut wait_us = self.max_wait_us();
        #[cfg(feature = "idle-maintenance")]
        if let Some(limit_us) = self.idle.wait_limit_us {
            wait_us = wait_us.min(limit_us);
        }
        if let Some(deadline) = self.run_again_deadline_us {
            wait_us = wait_us.min(Self::remaining_us(now, deadline));
        }
        if include_retry {
            match self.retry {
                RetrySchedule::Due => wait_us = 0,
                RetrySchedule::At(deadline) => {
                    wait_us = wait_us.min(Self::remaining_us(now, deadline));
                }
                RetrySchedule::AwaitingRequest => {}
            }
        }
        wait_us
    }

    /// Whether a commissioning attempt is due now. A due concrete deadline is
    /// consumed (collapsed to [`RetrySchedule::Due`]) so it cannot alias into
    /// the future after a counter wrap.
    fn retry_due(&mut self) -> bool {
        match self.retry {
            RetrySchedule::Due => true,
            RetrySchedule::At(deadline) => {
                let due = Self::deadline_due(self.now_us(), deadline);
                if due {
                    self.retry = RetrySchedule::Due;
                }
                due
            }
            RetrySchedule::AwaitingRequest => false,
        }
    }

    fn elapsed_tick_secs(&mut self) -> u16 {
        let now = self.now_us();
        let elapsed_secs = now.wrapping_sub(self.last_tick_us) / 1_000_000;
        let elapsed_secs = elapsed_secs.min(u32::from(u16::MAX)) as u16;
        self.last_tick_us = self
            .last_tick_us
            .wrapping_add(u32::from(elapsed_secs) * 1_000_000);
        elapsed_secs
    }

    fn set_status(&mut self, status: RouterStatus) {
        if St::PRESENT {
            self.parts.status.set(status);
        }
    }

    fn checkpoint_security(&mut self) -> Result<(), RouterAppError> {
        let changed = self.node.checkpoint_security()?;
        self.parts
            .diagnostics
            .record(DiagnosticEvent::SecurityCheckpoint { changed });
        Ok(())
    }

    fn restore_children(&mut self) -> Result<(), RouterAppError> {
        match self.children.restore(&mut self.node)? {
            ChildRestore::NotApplicable => {}
            #[cfg(feature = "router")]
            ChildRestore::Restored(count) => self
                .parts
                .diagnostics
                .record(DiagnosticEvent::ChildrenRestored { count }),
            #[cfg(feature = "router")]
            ChildRestore::Discarded(error) => self
                .parts
                .diagnostics
                .record(DiagnosticEvent::ChildTableDiscarded { error }),
        }
        Ok(())
    }

    fn restore_aps_tables(&mut self) -> Result<(), RouterAppError> {
        match self.aps_tables.restore(&mut self.node)? {
            ApsRestore::NotApplicable => {}
            ApsRestore::Restored(count) => self
                .parts
                .diagnostics
                .record(DiagnosticEvent::ApsTablesRestored { count }),
            ApsRestore::Discarded(error) => self
                .parts
                .diagnostics
                .record(DiagnosticEvent::ApsTablesDiscarded { error }),
        }
        self.node
            .tombstone_retired_application_link_key_replay_counters()?;
        // Application link keys are installed by the APS-table restore, after
        // startup restored NWK/TCLK state. Re-apply the durable replay log now
        // so those key-pair domains are protected before receive begins.
        self.node.restore_replay_state()?;
        Ok(())
    }

    fn tombstone_retired_core_key_replay_counters(&mut self) -> Result<(), RouterAppError> {
        self.node.tombstone_retired_network_key_replay_counters()?;
        self.node
            .tombstone_retired_global_aps_key_replay_counters()?;
        if K::DEVICE_TYPE != DeviceType::Coordinator {
            self.node
                .tombstone_retired_trust_center_link_key_replay_counters()?;
        }
        Ok(())
    }

    fn persist_children_if_dirty(&mut self) -> Result<(), RouterAppError> {
        if self.children.persist_if_dirty(&mut self.node)? {
            self.parts
                .diagnostics
                .record(DiagnosticEvent::ChildTableSaved);
        }
        Ok(())
    }

    fn stage_pending_child_reassignment(&mut self) -> Result<(), RouterAppError> {
        if self.children.stage_reassignment(&mut self.node)? {
            self.parts
                .diagnostics
                .record(DiagnosticEvent::ChildTableSaved);
        }
        Ok(())
    }

    async fn service_pending_child_reassignment(&mut self) -> Result<(), RouterAppError> {
        let _ = self
            .children
            .service_pending_reassignment(&mut self.node)
            .await?;
        Ok(())
    }

    fn stage_pending_child_departure(&mut self) -> Result<(), RouterAppError> {
        if self.children.stage_departure(&mut self.node)? {
            self.parts
                .diagnostics
                .record(DiagnosticEvent::ChildTableSaved);
        }
        Ok(())
    }

    fn tombstone_pending_child_replay_domains(&mut self) -> Result<(), RouterAppError> {
        let addresses = self.children.pending_replay_tombstones(&self.node)?;
        for address in addresses.into_iter().flatten() {
            self.node
                .tombstone_replay_counters(ReplayCounterTombstone::Device(address))?;
        }
        Ok(())
    }

    async fn service_pending_child_departure(&mut self) -> Result<(), RouterAppError> {
        self.tombstone_pending_child_replay_domains()?;
        let _ = self
            .children
            .service_pending_departure(&mut self.node)
            .await?;
        Ok(())
    }

    fn stage_pending_child_leave_cascade(&mut self) -> Result<(), RouterAppError> {
        if self.children.stage_leave_cascade(&mut self.node)? {
            self.parts
                .diagnostics
                .record(DiagnosticEvent::ChildTableSaved);
        }
        Ok(())
    }

    async fn service_pending_child_leave_cascade(
        &mut self,
    ) -> Result<LeaveCascadeControl, RouterAppError> {
        self.tombstone_pending_child_replay_domains()?;
        match self
            .children
            .service_pending_leave_cascade(&mut self.node)
            .await?
        {
            ChildLeaveCascadeOutcome::None => Ok(LeaveCascadeControl::Inactive),
            ChildLeaveCascadeOutcome::Progress => Ok(LeaveCascadeControl::Progress),
            ChildLeaveCascadeOutcome::Completed { rejoin } => {
                Ok(LeaveCascadeControl::Completed { rejoin })
            }
        }
    }

    async fn service_pending_child_removal(&mut self) -> Result<(), RouterAppError> {
        self.tombstone_pending_child_replay_domains()?;
        match self
            .children
            .service_pending_removal(&mut self.node)
            .await?
        {
            ChildRemovalOutcome::None => {}
            ChildRemovalOutcome::Pending { .. } => {}
            ChildRemovalOutcome::Retry {
                child_address,
                short_address,
                attempts,
                error,
            } => self
                .parts
                .diagnostics
                .record(DiagnosticEvent::ChildRemovalRetry {
                    child_address,
                    short_address,
                    attempts,
                    error,
                }),
            ChildRemovalOutcome::Completed {
                child_address,
                short_address,
                attempts,
                delivered,
            } => self
                .parts
                .diagnostics
                .record(DiagnosticEvent::ChildRemovalCompleted {
                    child_address,
                    short_address,
                    attempts,
                    delivered,
                }),
        }
        Ok(())
    }

    async fn persist_aps_tables_if_dirty(&mut self) -> Result<(), RouterAppError> {
        if self.aps_tables.persist_if_dirty(&mut self.node)? {
            self.parts
                .diagnostics
                .record(DiagnosticEvent::ApsTablesSaved);
        }
        self.node
            .tombstone_retired_application_link_key_replay_counters()?;
        if self.node.device().application_key_persistence_pending() {
            if !A::DURABLE_APPLICATION_KEYS {
                return Err(RouterAppError::ApsTables(
                    ApsTableStoreError::PersistenceRequired,
                ));
            }
            self.node.complete_application_key_persistence().await?;
        }
        if self.node.device().binding_persistence_pending() {
            if !A::DURABLE_APPLICATION_KEYS {
                return Err(RouterAppError::ApsTables(
                    ApsTableStoreError::PersistenceRequired,
                ));
            }
            self.node.complete_binding_persistence().await?;
        }
        #[cfg(feature = "green-power")]
        self.persist_gp_proxy_table_if_dirty()?;
        Ok(())
    }

    /// Only router and coordinator frontends run the GP proxy; an always-on
    /// end device never needs a Proxy Table store.
    #[cfg(feature = "green-power")]
    const GP_ROLE: bool = !matches!(K::DEVICE_TYPE, DeviceType::EndDevice);

    /// Attach the product-owned durable Proxy Table store.
    #[cfg(feature = "green-power")]
    fn set_gp_store(&mut self, store: &'a mut dyn zigbee_runtime::gp_store::GpProxyStore) {
        self.gp_store = Some(store);
    }

    // Out of line: the Proxy Table snapshot frame must not stack on top of
    // the APS/child journal frames of the caller (TLSR/BL702 chain budgets).
    #[cfg(feature = "green-power")]
    #[inline(never)]
    fn restore_gp_proxy_table(&mut self) -> Result<(), RouterAppError> {
        if !Self::GP_ROLE {
            return Ok(());
        }
        use zigbee_runtime::gp_store::GpStoreError;
        let Some(store) = self.gp_store.as_deref_mut() else {
            return Err(RouterAppError::GreenPowerStoreMissing);
        };
        let event = match self.node.device_mut().restore_gp_proxy_table(store) {
            Ok(count) => DiagnosticEvent::GpProxyTableRestored { count },
            Err(
                error @ (GpStoreError::Corrupt | GpStoreError::ForeignNetwork | GpStoreError::Full),
            ) => {
                self.node
                    .device_mut()
                    .clear_persisted_gp_proxy_table(store)?;
                DiagnosticEvent::GpProxyTableDiscarded { error }
            }
            Err(error) => return Err(error.into()),
        };
        self.parts.diagnostics.record(event);
        Ok(())
    }

    // Out of line: the Proxy Table snapshot frame must not stack on top of
    // the APS/child journal frames of the caller (TLSR/BL702 chain budgets).
    #[cfg(feature = "green-power")]
    #[inline(never)]
    fn persist_gp_proxy_table_if_dirty(&mut self) -> Result<(), RouterAppError> {
        if !Self::GP_ROLE {
            return Ok(());
        }
        let store = self.gp_store.as_deref_mut();
        let Some(store) = store else {
            return Err(RouterAppError::GreenPowerStoreMissing);
        };
        if self.node.device_mut().save_gp_proxy_table_if_dirty(store)? {
            self.parts
                .diagnostics
                .record(DiagnosticEvent::GpProxyTableSaved);
        }
        Ok(())
    }

    /// Clear the live and durable Proxy Table (leave, factory reset, or a
    /// failed commissioning). An already empty table is not rewritten.
    #[cfg(feature = "green-power")]
    fn clear_gp_proxy_table(&mut self) -> Result<(), RouterAppError> {
        if !Self::GP_ROLE {
            return Ok(());
        }
        let live_empty = self.node.device().gp_proxy().entries().is_empty();
        let Some(store) = self.gp_store.as_deref_mut() else {
            return Err(RouterAppError::GreenPowerStoreMissing);
        };
        if live_empty && !stored_gp_proxy_table_needs_clear(store)? {
            return Ok(());
        }
        self.node
            .device_mut()
            .clear_persisted_gp_proxy_table(store)?;
        self.parts
            .diagnostics
            .record(DiagnosticEvent::GpProxyTableCleared);
        Ok(())
    }

    /// Before fresh steering or formation: drop a stored Proxy Table that
    /// cannot belong to the network about to be joined.
    #[cfg(feature = "green-power")]
    fn clear_stale_gp_proxy_table_before_fresh(&mut self) -> Result<(), RouterAppError> {
        if !Self::GP_ROLE {
            return Ok(());
        }
        let Some(store) = self.gp_store.as_deref_mut() else {
            return Err(RouterAppError::GreenPowerStoreMissing);
        };
        if stored_gp_proxy_table_needs_clear(store)? {
            self.clear_gp_proxy_table()?;
        }
        Ok(())
    }

    fn clear_children(&mut self) -> Result<(), RouterAppError> {
        if self.children.clear(&mut self.node)? {
            self.parts
                .diagnostics
                .record(DiagnosticEvent::ChildTableCleared);
        }
        Ok(())
    }

    fn clear_aps_tables(&mut self) -> Result<(), RouterAppError> {
        if self.aps_tables.clear(&mut self.node)? {
            self.parts
                .diagnostics
                .record(DiagnosticEvent::ApsTablesCleared);
        }
        #[cfg(feature = "green-power")]
        self.clear_gp_proxy_table()?;
        Ok(())
    }

    fn clear_stale_children_before_fresh(&mut self) -> Result<(), RouterAppError> {
        if self.children.clear_stale_before_fresh(&mut self.node)? {
            self.parts
                .diagnostics
                .record(DiagnosticEvent::ChildTableCleared);
        }
        Ok(())
    }

    fn clear_stale_aps_tables_before_fresh(&mut self) -> Result<(), RouterAppError> {
        if self.aps_tables.clear_stale_before_fresh(&mut self.node)? {
            self.parts
                .diagnostics
                .record(DiagnosticEvent::ApsTablesCleared);
        }
        #[cfg(feature = "green-power")]
        self.clear_stale_gp_proxy_table_before_fresh()?;
        Ok(())
    }

    fn refresh_online_status(&mut self) {
        if !St::PRESENT || !self.node.device().is_joined() {
            return;
        }
        let identifying = self
            .node
            .device()
            .is_identifying(self.node.profile().endpoint());
        if self.last_identifying != Some(identifying) {
            self.last_identifying = Some(identifying);
            self.parts.status.set(RouterStatus::Online {
                archetype: K::ID,
                short_address: self.node.device().short_address(),
                identifying,
            });
        }
    }

    fn activate_network(&mut self, short_address: u16) -> Result<(), RouterAppError> {
        // No receive/tick/parent-command path is entered before this returns.
        self.network_activation_pending = true;
        self.checkpoint_security()?;
        self.restore_children()?;
        self.restore_aps_tables()?;
        // After the APS group table: GP restores its GPEP group membership.
        #[cfg(feature = "green-power")]
        self.restore_gp_proxy_table()?;
        self.tombstone_retired_core_key_replay_counters()?;
        self.node.reset_remote_reporting();
        self.retry_delay_ms = self.policy.join_retry_initial_ms;
        // Any older deadline is consumed: a later network loss must not
        // compare against it after the microsecond counter wraps.
        self.retry = RetrySchedule::Due;
        self.secure_rejoin_failures = 0;
        self.run_again_deadline_us = None;
        self.last_tick_us = self.now_us();
        self.last_identifying = None;
        self.parts
            .diagnostics
            .record(DiagnosticEvent::NetworkReady {
                archetype: K::ID,
                short_address,
                channel: self.node.device().channel(),
                pan_id: self.node.device().pan_id(),
            });
        self.refresh_online_status();
        O::on_network_ready(self.node.device());
        self.network_activation_pending = false;
        Ok(())
    }

    fn schedule_failed_attempt(&mut self) {
        let delay_ms = self.retry_delay_ms;
        self.retry = RetrySchedule::At(self.now_us().wrapping_add(delay_ms.saturating_mul(1_000)));
        self.parts
            .diagnostics
            .record(DiagnosticEvent::RetryScheduled {
                attempt: self.commissioning_attempts.wrapping_add(1),
                delay_ms,
            });
        self.set_status(RouterStatus::Recommissioning {
            archetype: K::ID,
            attempt: self.commissioning_attempts.wrapping_add(1),
            retry_in_ms: delay_ms,
        });
        self.retry_delay_ms = self
            .retry_delay_ms
            .saturating_mul(2)
            .min(self.policy.join_retry_max_ms);
    }

    /// Hold the next runtime secured-rejoin retry back by the current
    /// exponential backoff delay and double it up to `join_retry_max_ms`.
    ///
    /// The runtime retries a pending secured rejoin on its own short timer;
    /// without this gate a router whose network is gone (or which never
    /// gives up, see [`RouterPolicy::secure_rejoin_failure_limit`]) would
    /// transmit a rejoin request every few seconds indefinitely.
    fn schedule_secure_rejoin_backoff(&mut self) {
        let delay_ms = self.retry_delay_ms;
        self.retry = RetrySchedule::At(self.now_us().wrapping_add(delay_ms.saturating_mul(1_000)));
        self.retry_delay_ms = self
            .retry_delay_ms
            .saturating_mul(2)
            .min(self.policy.join_retry_max_ms);
    }

    fn schedule_immediate_recommission(&mut self) {
        self.retry_delay_ms = self.policy.join_retry_initial_ms;
        self.retry = RetrySchedule::Due;
        self.run_again_deadline_us = None;
        self.last_identifying = None;
        self.parts
            .diagnostics
            .record(DiagnosticEvent::RetryScheduled {
                attempt: self.commissioning_attempts.wrapping_add(1),
                delay_ms: 0,
            });
        self.set_status(RouterStatus::Recommissioning {
            archetype: K::ID,
            attempt: self.commissioning_attempts.wrapping_add(1),
            retry_in_ms: 0,
        });
    }

    async fn reset_network(&mut self) -> Result<(), RouterAppError> {
        if self.pending_factory_reset == Some(ResetLeave::Local) {
            self.node.local_factory_reset().await
        } else {
            self.node.factory_reset().await
        }
        .map_err(RouterAppError::Start)?;
        self.parts.diagnostics.record(DiagnosticEvent::FactoryReset);
        self.clear_children()?;
        self.clear_aps_tables()?;
        self.node.reset_remote_reporting();
        self.run_again_deadline_us = None;
        self.last_identifying = None;
        self.pending_child_lifecycle_replay_commit = false;
        self.network_activation_pending = false;
        Ok(())
    }

    /// Stay factory-new until the composition root explicitly requests
    /// commissioning. Used after an explicit Leave without rejoin.
    fn await_commissioning_request(&mut self) {
        self.retry_delay_ms = self.policy.join_retry_initial_ms;
        self.retry = RetrySchedule::AwaitingRequest;
        self.run_again_deadline_us = None;
        self.last_identifying = None;
        self.parts
            .diagnostics
            .record(DiagnosticEvent::AwaitingCommissioningRequest);
        self.set_status(RouterStatus::Starting { archetype: K::ID });
    }

    /// Explicit commissioning request (normally a button press).
    ///
    /// Clears a post-Leave wait and any running backoff so Network Steering
    /// (or formation) runs on the next step. Returns `false` and does nothing
    /// while joined or while a factory reset is still pending.
    fn request_commissioning(&mut self) -> bool {
        if self.pending_factory_reset.is_some() || self.node.device().is_joined() {
            return false;
        }
        self.parts
            .diagnostics
            .record(DiagnosticEvent::CommissioningRequested);
        self.schedule_immediate_recommission();
        true
    }

    const fn awaiting_commissioning_request(&self) -> bool {
        matches!(self.retry, RetrySchedule::AwaitingRequest)
    }

    /// Follow-up for a Leave without rejoin.
    ///
    /// A joining node (router, relay, always-on End Device) stays factory-new
    /// and waits for an explicit commissioning request: a coordinator-issued
    /// Mgmt_Leave/Leave without rejoin or a Trust Center Remove-Device means
    /// "removed from the network", so it must not search again on its own.
    /// The runtime reports a local `UserAction::Leave`/`FactoryReset` with the
    /// same `Left` event; composition roots that want an immediate fresh
    /// search use [`Self::urgent_factory_reset_and_recommission`] or
    /// [`Self::request_commissioning`]. A forming PAN coordinator is never
    /// removed by a parent, so it re-forms immediately.
    const fn after_leave() -> AfterReset {
        if matches!(K::ID, NodeArchetype::Coordinator) {
            AfterReset::Recommission
        } else {
            AfterReset::AwaitRequest
        }
    }

    fn request_factory_reset(&mut self, after: AfterReset) {
        self.request_reset(after, false);
    }

    /// `locally`: transmit no NWK Leave. A pending reset that announces its
    /// Leave keeps announcing it.
    fn request_reset(&mut self, after: AfterReset, locally: bool) {
        let leave = if locally {
            ResetLeave::Local
        } else {
            ResetLeave::Announce
        };
        self.after_reset = if self.pending_factory_reset.is_some() {
            self.after_reset.max(after)
        } else {
            after
        };
        self.pending_factory_reset = Some(match self.pending_factory_reset {
            Some(ResetLeave::Announce) => ResetLeave::Announce,
            _ => leave,
        });
        self.run_again_deadline_us = None;
        self.last_identifying = None;
        self.set_status(RouterStatus::Resetting { archetype: K::ID });
    }

    const fn factory_reset_pending(&self) -> bool {
        self.pending_factory_reset.is_some()
    }

    #[cfg(feature = "idle-maintenance")]
    const fn maintenance_counters(&self) -> MaintenanceCounters {
        self.idle.counters
    }

    /// The idle interval, µs (`0`: maintenance after every step).
    #[cfg(feature = "idle-maintenance")]
    const fn idle_interval_us(&self) -> u32 {
        self.policy.idle_maintenance_ms.saturating_mul(1_000)
    }

    /// Whether the next joined step will be an idle one (no mutation).
    ///
    /// The cached quiescence (the last complete step produced nothing and
    /// owed no follow-up) is checked against the live state: the stack's
    /// timed work (`ZigbeeDevice::has_timed_work`, which a host request may
    /// have created since), the idle interval and the runtime tick's next
    /// whole second. The tick ages every second-granular timer (permit
    /// joining, the Parent_annce window, child and table aging): its
    /// second is due on time, as it was with a maintenance after every
    /// window.
    #[cfg(feature = "idle-maintenance")]
    fn idle_step_ahead(&self) -> bool {
        let now = self.now_us();
        self.idle.quiescent
            && self.pending_factory_reset.is_none()
            && !self.network_activation_pending
            && self.node.device().is_joined()
            && now.wrapping_sub(self.idle.last_run_us) < self.idle_interval_us()
            && now.wrapping_sub(self.last_tick_us) < TICK_SECOND_US
            && self
                .idle
                .outer_deadline_us
                .is_none_or(|deadline| (now.wrapping_sub(deadline) as i32) < 0)
            && !self.node.device().has_timed_work()
    }

    /// Start a joined step: count it and decide whether it is idle (only
    /// receives). A due maintenance ends the quiescent period: this step
    /// runs it after its window, and its end decides anew.
    #[cfg(feature = "idle-maintenance")]
    fn begin_step(&mut self) -> bool {
        self.idle.counters.steps = self.idle.counters.steps.wrapping_add(1);
        let idle = self.idle_step_ahead();
        if !idle {
            self.idle.quiescent = false;
        }
        idle
    }

    /// An idle step's window: until the idle maintenance is due, bounded by
    /// the supervisor's watchdog and the composition root's
    /// [`IdleMaintenance::wait_limit_us`], not by the policy's slice.
    #[cfg(feature = "idle-maintenance")]
    fn idle_wait_us(&self) -> u32 {
        let now = self.now_us();
        let since = now.wrapping_sub(self.idle.last_run_us);
        let mut wait_us = self.idle_interval_us().saturating_sub(since);
        // The runtime tick's next whole second (see `idle_step_ahead`).
        let since_tick = now.wrapping_sub(self.last_tick_us);
        wait_us = wait_us.min(TICK_SECOND_US.saturating_sub(since_tick));
        if let Some(deadline) = self.idle.outer_deadline_us {
            wait_us = wait_us.min(Self::remaining_us(now, deadline));
        }
        if let Some(watchdog_ms) = self.parts.supervisor.max_wait_ms() {
            wait_us = wait_us.min(watchdog_ms.saturating_mul(1_000));
        }
        if let Some(limit_us) = self.idle.wait_limit_us {
            wait_us = wait_us.min(limit_us);
        }
        wait_us
    }

    /// Something happened outside an idle step's view: a frame, a parent
    /// command, a request from the composition root. This step (or the next
    /// one) runs the maintenance, and steps keep running it after every
    /// window while the stack holds timed work.
    #[cfg(feature = "idle-maintenance")]
    fn note_activity(&mut self) {
        self.idle.quiescent = false;
    }

    #[cfg(feature = "idle-maintenance")]
    fn note_maintenance(&mut self) {
        self.idle.counters.maintenance = self.idle.counters.maintenance.wrapping_add(1);
        self.idle.last_run_us = self.now_us();
    }

    /// After a complete step: quiescent when the policy allows idle steps,
    /// the step produced nothing, no follow-up is owed and the stack holds
    /// no timed work.
    #[cfg(feature = "idle-maintenance")]
    fn settle_quiescence(&mut self, events: &StepEvents) {
        let interval_us = self.idle_interval_us();
        let quiet = interval_us != 0
            && events.is_empty()
            && self.run_again_deadline_us.is_none()
            && self.pending_factory_reset.is_none()
            && !self.network_activation_pending
            && !self.pending_child_lifecycle_replay_commit
            && !self.node.device().has_timed_work();
        #[cfg(feature = "green-power")]
        let quiet = quiet && self.node.device_mut().gp_next_wait_us().is_none();
        self.idle.quiescent = quiet;
    }

    async fn complete_pending_factory_reset_and_recommission(
        &mut self,
    ) -> Result<(), RouterAppError> {
        if self.pending_factory_reset.is_none() {
            return Ok(());
        }
        let result = self.reset_network().await;
        O::on_urgent_factory_reset_result(self.node.device(), result);
        result?;
        self.pending_factory_reset = None;
        self.secure_rejoin_failures = 0;
        match core::mem::replace(&mut self.after_reset, AfterReset::Recommission) {
            AfterReset::Recommission => self.schedule_immediate_recommission(),
            // Keep the doubled delay: a repeatable failure must not turn into
            // a tight reset/steer loop with a journal write per iteration.
            AfterReset::Backoff => self.schedule_failed_attempt(),
            AfterReset::AwaitRequest => self.await_commissioning_request(),
        }
        self.parts.supervisor.heartbeat();
        Ok(())
    }

    /// Complete an urgent product-requested reset before yielding to the
    /// normal receive/retry loop.
    ///
    /// The security journal is reset first through [`ZigbeeNode`], then any
    /// persistent child table is cleared. Only after both operations succeed
    /// is fresh commissioning made immediately due. This ordering lets a
    /// composition root call the operation before [`Self::step`] even when an
    /// older retry deadline is already due.
    async fn urgent_factory_reset_and_recommission(&mut self) -> Result<(), RouterAppError> {
        self.request_factory_reset(AfterReset::Recommission);
        self.complete_pending_factory_reset_and_recommission().await
    }

    async fn note_secure_rejoin_failure(
        &mut self,
        error: Option<StartError>,
    ) -> Result<(), RouterAppError> {
        if let Some(error @ StartError::PersistenceFailed(_)) = error {
            return Err(RouterAppError::Start(error));
        }
        self.secure_rejoin_failures = self.secure_rejoin_failures.saturating_add(1);
        match error {
            Some(error) => self
                .parts
                .diagnostics
                .record(DiagnosticEvent::SecureRejoinFailed {
                    error,
                    failures: self.secure_rejoin_failures,
                }),
            None => self
                .parts
                .diagnostics
                .record(DiagnosticEvent::SecureRejoinRetryFailed {
                    failures: self.secure_rejoin_failures,
                }),
        }
        if !self
            .policy
            .secure_rejoin_limit_reached(self.secure_rejoin_failures)
        {
            self.parts
                .diagnostics
                .record(DiagnosticEvent::SecureRejoinPending {
                    failures: self.secure_rejoin_failures,
                });
            self.set_status(RouterStatus::Rejoining {
                archetype: K::ID,
                failures: self.secure_rejoin_failures,
            });
            self.schedule_secure_rejoin_backoff();
            return Ok(());
        }

        self.parts
            .diagnostics
            .record(DiagnosticEvent::SecureRejoinLimitReached {
                failures: self.secure_rejoin_failures,
            });
        self.secure_rejoin_failures = 0;
        self.request_factory_reset(AfterReset::Recommission);
        Ok(())
    }

    async fn attempt_start(&mut self) -> Result<(), RouterAppError> {
        self.commissioning_attempts = self.commissioning_attempts.wrapping_add(1);
        self.set_status(RouterStatus::Commissioning {
            archetype: K::ID,
            attempt: self.commissioning_attempts,
        });
        self.parts
            .diagnostics
            .record(DiagnosticEvent::CommissioningAttempt {
                archetype: K::ID,
                attempt: self.commissioning_attempts,
            });
        let started_us = self.now_us();
        O::on_commissioning_attempt(self.node.device(), self.commissioning_attempts, started_us);
        let pending_before = self.node.device().secure_rejoin_pending();
        let result = await_in_place!(K::start(&mut self.node));
        O::on_start_result(self.node.device(), result);

        match result {
            Ok(short_address) => self.activate_network(short_address),
            Err(error @ StartError::PersistenceFailed(_)) => {
                self.parts
                    .diagnostics
                    .record(DiagnosticEvent::StartFailed { error });
                Err(RouterAppError::Start(error))
            }
            Err(error) => {
                self.parts
                    .diagnostics
                    .record(DiagnosticEvent::StartFailed { error });
                if pending_before || self.node.device().secure_rejoin_pending() {
                    self.note_secure_rejoin_failure(Some(error)).await
                } else {
                    if self
                        .node
                        .device()
                        .steering_diagnostics()
                        .device_annce_exhausted()
                    {
                        // The association, network key and counter
                        // reservation survive a failed announce and must be
                        // discarded before steering again, but the retry
                        // stays on the exponential backoff.
                        self.request_factory_reset(AfterReset::Backoff);
                        return Ok(());
                    }
                    self.schedule_failed_attempt();
                    Ok(())
                }
            }
        }
    }

    async fn perform_secure_rejoin(&mut self) -> Result<(), RouterAppError> {
        self.set_status(RouterStatus::Rejoining {
            archetype: K::ID,
            failures: self.secure_rejoin_failures,
        });
        let started_us = self.now_us();
        O::on_secure_rejoin_attempt(self.node.device(), started_us);
        let result = await_in_place!(self.node.secure_rejoin());
        O::on_secure_rejoin_result(self.node.device(), result);
        match result {
            Ok(short_address) => {
                self.parts
                    .diagnostics
                    .record(DiagnosticEvent::SecureRejoinSucceeded { short_address });
                self.activate_network(short_address)?;
            }
            Err(error) => self.note_secure_rejoin_failure(Some(error)).await?,
        }
        Ok(())
    }

    /// Perform a maintenance rejoin reported by
    /// [`RouterObserver::take_rejoin_request`].
    ///
    /// The secured request reuses the Leave-with-rejoin recovery path. The
    /// Trust Center request skips the secured attempt; success and failure
    /// are handled exactly like a secured rejoin's, so a failed attempt
    /// enters the same bounded secured-rejoin backoff.
    #[cfg(feature = "rejoin-request")]
    async fn perform_requested_rejoin(
        &mut self,
        request: RejoinRequest,
    ) -> Result<(), RouterAppError> {
        if request == RejoinRequest::Secured {
            return await_out_of_line!(self.perform_secure_rejoin());
        }
        self.set_status(RouterStatus::Rejoining {
            archetype: K::ID,
            failures: self.secure_rejoin_failures,
        });
        let started_us = self.now_us();
        O::on_secure_rejoin_attempt(self.node.device(), started_us);
        let result = await_out_of_line!(self.node.trust_center_rejoin());
        O::on_secure_rejoin_result(self.node.device(), result);
        match result {
            Ok(short_address) => {
                self.parts
                    .diagnostics
                    .record(DiagnosticEvent::SecureRejoinSucceeded { short_address });
                self.activate_network(short_address)?;
            }
            Err(error) => self.note_secure_rejoin_failure(Some(error)).await?,
        }
        Ok(())
    }

    fn set_run_again(&mut self, delay_ms: u32) -> Result<(), RouterAppError> {
        if delay_ms > RouterPolicy::max_relative_delay_us() / 1_000 {
            return Err(RouterAppError::InvalidRunAgainDelay { delay_ms });
        }
        self.run_again_deadline_us =
            Some(self.now_us().wrapping_add(delay_ms.saturating_mul(1_000)));
        self.parts
            .diagnostics
            .record(DiagnosticEvent::RunAgain { delay_ms });
        Ok(())
    }

    async fn handle_stack_event(
        &mut self,
        event: &StackEvent,
    ) -> Result<EventControl, RouterAppError> {
        O::on_stack_event(self.node.device(), event);
        self.parts
            .diagnostics
            .record(DiagnosticEvent::StackEvent(summarize_stack_event(event)));

        match event {
            StackEvent::Joined { short_address, .. } => {
                self.activate_network(*short_address)?;
                Ok(EventControl::Continue)
            }
            StackEvent::Left => {
                self.request_factory_reset(Self::after_leave());
                Ok(EventControl::Stop)
            }
            StackEvent::AttributeReport { .. } => Ok(EventControl::Continue),
            StackEvent::CommandReceived { .. } => Ok(EventControl::Continue),
            StackEvent::CommissioningComplete { success: true } => {
                self.secure_rejoin_failures = 0;
                self.checkpoint_security()?;
                Ok(EventControl::Continue)
            }
            StackEvent::CommissioningComplete { success: false } => {
                self.checkpoint_security()?;
                if self.node.device().secure_rejoin_pending() {
                    self.note_secure_rejoin_failure(None).await?;
                } else {
                    self.clear_children()?;
                    self.clear_aps_tables()?;
                    self.node.reset_remote_reporting();
                    self.schedule_immediate_recommission();
                }
                Ok(EventControl::Stop)
            }
            StackEvent::DefaultResponse { .. } => Ok(EventControl::Continue),
            StackEvent::ReportingConfigured { .. } => Ok(EventControl::Continue),
            StackEvent::PermitJoinChanged { .. } => Ok(EventControl::Continue),
            StackEvent::DeviceAnnounced { .. } => Ok(EventControl::Continue),
            StackEvent::ApsSecurityIndication(indication) => {
                if let zigbee_aps::apsme::ApsmeSecurityIndication::RemoveDevice(removal) =
                    indication
                {
                    if self
                        .children
                        .stage_removal(&mut self.node, &removal.child_address)?
                    {
                        self.parts
                            .diagnostics
                            .record(DiagnosticEvent::ChildRemovalStaged {
                                child_address: removal.child_address,
                            });
                    }
                    self.node
                        .tombstone_replay_counters(ReplayCounterTombstone::Device(
                            removal.child_address,
                        ))?;
                }
                Ok(EventControl::Continue)
            }
            StackEvent::ReportSent => Ok(EventControl::Continue),
            StackEvent::OtaImageAvailable { .. } => Ok(EventControl::Continue),
            StackEvent::OtaProgress { .. } => Ok(EventControl::Continue),
            StackEvent::OtaComplete => Ok(EventControl::Continue),
            StackEvent::OtaFailed => Ok(EventControl::Continue),
            StackEvent::OtaDelayedActivation { .. } => Ok(EventControl::Continue),
            // Local ZCL dispatch already restored writable application
            // attributes. Basic Reset is not Leave/factory-new: network
            // membership, credentials, counter floors, bindings, groups, and
            // parent state remain intact. Return to the composition root
            // immediately so fitted outputs can be synchronized before any
            // subsequent maintenance tick.
            StackEvent::BasicResetToFactoryDefaults => Ok(EventControl::Stop),
            StackEvent::LeaveRequested => {
                self.request_factory_reset(Self::after_leave());
                Ok(EventControl::Stop)
            }
            StackEvent::RejoinRequested => {
                self.perform_secure_rejoin().await?;
                // The network relationship changed underneath this service
                // iteration. Never continue into a second tick against it.
                Ok(EventControl::Stop)
            }
        }
    }

    async fn handle_tick_result(
        &mut self,
        elapsed_secs: u16,
        result: TickResult,
        events: &mut StepEvents,
    ) -> Result<EventControl, RouterAppError> {
        O::on_tick(self.node.device(), elapsed_secs, &result);
        match result {
            TickResult::Idle => {
                self.run_again_deadline_us = None;
                Ok(EventControl::Continue)
            }
            TickResult::RunAgain(delay_ms) => {
                self.set_run_again(delay_ms)?;
                Ok(EventControl::Continue)
            }
            TickResult::Event(event) => {
                self.run_again_deadline_us = None;
                let control = self.handle_stack_event(&event).await?;
                events.tick = Some(event);
                Ok(control)
            }
        }
    }

    async fn complete_pending_receive_durability<const DEFER_SECURITY: bool>(
        &mut self,
    ) -> Result<(), RouterAppError> {
        // From the APS layer's own state, not from what the last step got to:
        // until this is complete, APS drops every frame.
        if !DEFER_SECURITY {
            self.node.complete_security_indication_persistence().await?;
        }
        if self.pending_child_lifecycle_replay_commit {
            self.node.complete_child_nwk_lifecycle_persistence().await?;
            self.pending_child_lifecycle_replay_commit = false;
        }
        Ok(())
    }

    async fn step_joined<const DEFER_SECURITY: bool>(
        &mut self,
    ) -> Result<StepEvents, RouterAppError> {
        let mut events = StepEvents::default();
        // An idle step (`idle-maintenance`): nothing happened since the last
        // maintenance found no timed work, and the next one is not due yet.
        // It only receives; the pre-receive services and the maintenance
        // below would find nothing to do.
        #[cfg(feature = "idle-maintenance")]
        let idle = self.begin_step();
        #[cfg(not(feature = "idle-maintenance"))]
        let idle = false;
        self.parts.supervisor.heartbeat();
        if !idle {
            await_out_of_line!(self.complete_pending_receive_durability::<DEFER_SECURITY>())?;
            await_out_of_line!(self.persist_aps_tables_if_dirty())?;
            #[cfg(feature = "rejoin-request")]
            if let Some(request) = O::take_rejoin_request(self.node.device()) {
                await_out_of_line!(self.perform_requested_rejoin(request))?;
                self.parts.supervisor.heartbeat();
                return Ok(events);
            }
            match await_out_of_line!(self.service_pending_child_leave_cascade())? {
                LeaveCascadeControl::Completed { rejoin: true } => {
                    await_out_of_line!(self.perform_secure_rejoin())?;
                    return Ok(events);
                }
                LeaveCascadeControl::Completed { rejoin: false } => {
                    self.request_factory_reset(Self::after_leave());
                    return Ok(events);
                }
                LeaveCascadeControl::Progress => {}
                LeaveCascadeControl::Inactive => {
                    await_out_of_line!(self.service_pending_child_reassignment())?;
                    await_out_of_line!(self.service_pending_child_departure())?;
                    await_out_of_line!(self.service_pending_child_removal())?;
                }
            }
        }

        // Tunnel due GP Notifications before blocking on receive, and wake
        // for the next one (the tunnelling delay is 15-100 ms).
        #[cfg(feature = "green-power")]
        await_out_of_line!(self.node.device_mut().gp_poll());
        // An idle window lasts until the maintenance is due (not the policy's
        // slice, which bounds the windows of steps with work: the
        // composition root bounds it with `limit_next_wait`).
        #[cfg(feature = "idle-maintenance")]
        let timeout_us = if idle {
            self.idle_wait_us()
        } else {
            self.next_wait_us(false)
        };
        #[cfg(not(feature = "idle-maintenance"))]
        let timeout_us = self.next_wait_us(false);
        #[cfg(feature = "green-power")]
        let timeout_us = match self.node.device_mut().gp_next_wait_us() {
            Some(gp_wait_us) => timeout_us.min(gp_wait_us),
            None => timeout_us,
        };
        // A composition root whose host link is due now (`limit_next_wait`
        // 0, e.g. a firmware transfer step by step) still gets a
        // non-blocking receive: the frames the radio queued are drained and
        // the MAC parent commands (child polls, beacon and association
        // requests) are serviced on every step.
        #[cfg(feature = "idle-maintenance")]
        let drain = timeout_us == 0 && self.idle.wait_limit_us == Some(0);
        #[cfg(not(feature = "idle-maintenance"))]
        let drain = false;
        if timeout_us != 0 || drain {
            let started_us = self.now_us();
            O::on_before_receive(self.node.device(), timeout_us);
            let received = await_out_of_line!(self.node.device_mut().receive_timeout(timeout_us));
            if matches!(received, Ok(_) | Err(MacError::NoData)) {
                self.receive_failures = 0;
            }
            match received {
                Ok(indication) => {
                    #[cfg(feature = "idle-maintenance")]
                    {
                        self.note_activity();
                        self.idle.last_step_received = true;
                    }
                    let receive_elapsed_us = self.now_us().wrapping_sub(started_us);
                    self.parts
                        .diagnostics
                        .record(DiagnosticEvent::FrameReceived);
                    O::on_frame_received(self.node.device(), receive_elapsed_us);
                    let event =
                        await_out_of_line!(self.node.process_incoming_deferred_reset(&indication))?;
                    let elapsed_us = self.now_us().wrapping_sub(started_us);
                    O::on_frame_processed(self.node.device(), event.as_ref(), elapsed_us);
                    if let Some(event) = event {
                        let security_indication =
                            matches!(&event, StackEvent::ApsSecurityIndication(_));
                        let control = await_out_of_line!(self.handle_stack_event(&event))?;
                        events.incoming = Some(event);
                        if self.pending_factory_reset.is_none() {
                            self.persist_children_if_dirty()?;
                            await_out_of_line!(self.persist_aps_tables_if_dirty())?;
                        }
                        if security_indication && !DEFER_SECURITY {
                            await_out_of_line!(
                                self.node.complete_security_indication_persistence()
                            )?;
                        }
                        if matches!(control, EventControl::Stop) {
                            self.parts.supervisor.heartbeat();
                            return Ok(events);
                        }
                    }
                }
                Err(MacError::NoData) => {}
                // The next window starts the receiver anew (a synthesizer
                // that did not lock, an RF core command that was refused).
                Err(error) => {
                    self.receive_failures = self.receive_failures.saturating_add(1);
                    if self.receive_failures >= MAX_RECEIVE_FAILURES {
                        return Err(RouterAppError::Mac(error));
                    }
                }
            }
        }
        // MAC parent commands (association, child polls) serviced around the
        // window are activity too; with none and no frame, an idle step ends
        // here.
        #[cfg(feature = "idle-maintenance")]
        if self.node.device_mut().take_parent_rx_activity() {
            self.note_activity();
        } else if idle && self.idle.quiescent {
            self.idle.last_step_idle = true;
            self.parts.supervisor.heartbeat();
            return Ok(events);
        }

        // Parent command servicing surrounds receive_timeout and may mutate
        // the child table even when no normal data indication arrived.
        self.stage_pending_child_leave_cascade()?;
        self.stage_pending_child_reassignment()?;
        self.stage_pending_child_departure()?;
        self.pending_child_lifecycle_replay_commit = true;
        self.persist_children_if_dirty()?;
        await_out_of_line!(self.node.complete_child_nwk_lifecycle_persistence())?;
        self.pending_child_lifecycle_replay_commit = false;
        match await_out_of_line!(self.service_pending_child_leave_cascade())? {
            LeaveCascadeControl::Completed { rejoin: true } => {
                await_out_of_line!(self.perform_secure_rejoin())?;
                return Ok(events);
            }
            LeaveCascadeControl::Completed { rejoin: false } => {
                self.request_factory_reset(Self::after_leave());
                return Ok(events);
            }
            LeaveCascadeControl::Progress => {}
            LeaveCascadeControl::Inactive => {
                await_out_of_line!(self.service_pending_child_reassignment())?;
                await_out_of_line!(self.service_pending_child_departure())?;
            }
        }
        await_out_of_line!(self.persist_aps_tables_if_dirty())?;

        let elapsed_secs = self.elapsed_tick_secs();
        self.run_again_deadline_us = None;
        #[cfg(feature = "idle-maintenance")]
        self.note_maintenance();
        let result = await_out_of_line!(K::tick(&mut self.node, elapsed_secs))?;
        let control =
            await_out_of_line!(self.handle_tick_result(elapsed_secs, result, &mut events))?;
        if self.pending_factory_reset.is_none() {
            self.persist_children_if_dirty()?;
            await_out_of_line!(self.persist_aps_tables_if_dirty())?;
        }
        if matches!(
            events.tick.as_ref(),
            Some(StackEvent::ApsSecurityIndication(_))
        ) && !DEFER_SECURITY
        {
            await_out_of_line!(self.node.complete_security_indication_persistence())?;
        }
        if matches!(control, EventControl::Continue) {
            self.refresh_online_status();
        }
        #[cfg(feature = "idle-maintenance")]
        self.settle_quiescence(&events);
        self.parts.supervisor.heartbeat();
        Ok(events)
    }

    async fn step_unjoined(&mut self) -> Result<StepEvents, RouterAppError> {
        let mut events = StepEvents::default();
        self.parts.supervisor.heartbeat();

        // Evaluate (and consume) the deadline on every unjoined step, also
        // while a secured rejoin is pending, so it cannot age past half range.
        let retry_due = self.retry_due();
        let rejoin_pending = self.node.device().secure_rejoin_pending();
        if !rejoin_pending && retry_due {
            await_out_of_line!(self.attempt_start())?;
            self.parts.supervisor.heartbeat();
            return Ok(events);
        }
        let mut backoff_elapsed = false;
        if rejoin_pending && let RetrySchedule::At(deadline) = self.retry {
            // Secured-rejoin backoff: do not tick (the tick would let the
            // runtime transmit its next rejoin request) until the deadline.
            let wait_us = Self::remaining_us(self.now_us(), deadline).min(self.max_wait_us());
            if wait_us != 0 {
                await_out_of_line!(self.node.device_mut().mac_mut().delay_micros(wait_us));
            }
            self.run_again_deadline_us = None;
            self.parts.supervisor.heartbeat();
            if !self.retry_due() {
                return Ok(events);
            }
            backoff_elapsed = true;
        }

        let wait_us = if backoff_elapsed {
            0
        } else {
            self.next_wait_us(!rejoin_pending)
        };
        if wait_us != 0 {
            await_out_of_line!(self.node.device_mut().mac_mut().delay_micros(wait_us));
        }

        let elapsed_secs = self.elapsed_tick_secs();
        self.run_again_deadline_us = None;
        let result = await_out_of_line!(K::tick(&mut self.node, elapsed_secs))?;
        await_out_of_line!(self.handle_tick_result(elapsed_secs, result, &mut events))?;
        // An unjoined parent cannot admit or age children. In particular, do
        // not let the role state's initially-dirty empty table overwrite a
        // valid durable snapshot while a persisted secured rejoin is retrying.
        // A successful Joined event restores the snapshot before the next
        // receive; a real recommission path clears it explicitly.
        self.parts.supervisor.heartbeat();
        Ok(events)
    }

    async fn initialize_deferred_factory_reset(&mut self) -> Result<(), RouterAppError> {
        if self.initialized {
            return Err(RouterAppError::AlreadyInitialized);
        }
        self.set_status(RouterStatus::Starting { archetype: K::ID });
        self.parts
            .diagnostics
            .record(DiagnosticEvent::InitializationStarted { archetype: K::ID });
        let commissioned = self
            .node
            .load_security_state()?
            .is_some_and(|state| state.commissioned);
        if !commissioned {
            // Without a commissioned security record there is no current
            // parent membership to which a stored child table can belong.
            // Clear before fresh steering/formation, including the
            // same-extended-PAN-ID case that EPID binding cannot distinguish.
            self.clear_stale_children_before_fresh()?;
            self.clear_stale_aps_tables_before_fresh()?;
        }
        self.node
            .configure_default_reporting()
            .map_err(|error| RouterAppError::Node(error.into()))?;
        self.parts
            .diagnostics
            .record(DiagnosticEvent::DefaultReportingConfigured);
        self.attempt_start().await?;
        self.initialized = true;
        Ok(())
    }

    async fn initialize(&mut self) -> Result<(), RouterAppError> {
        self.initialize_deferred_factory_reset().await?;
        self.complete_pending_factory_reset_and_recommission().await
    }

    async fn step_deferred_factory_reset_mode<const DEFER_SECURITY: bool>(
        &mut self,
    ) -> Result<StepEvents, RouterAppError> {
        if !self.initialized {
            return Err(RouterAppError::NotInitialized);
        }
        // Only a joined step that ends idle sets it again.
        #[cfg(feature = "idle-maintenance")]
        {
            self.idle.last_step_idle = false;
            self.idle.last_step_received = false;
        }
        if self.pending_factory_reset.is_some() {
            Ok(StepEvents::default())
        } else if self.node.device().is_joined() {
            if self.network_activation_pending {
                self.activate_network(self.node.device().short_address())?;
            }
            self.step_joined::<DEFER_SECURITY>().await
        } else {
            self.step_unjoined().await
        }
    }

    async fn step_deferred_factory_reset(&mut self) -> Result<StepEvents, RouterAppError> {
        self.step_deferred_factory_reset_mode::<false>().await
    }

    async fn step(&mut self) -> Result<StepEvents, RouterAppError> {
        let events = self.step_deferred_factory_reset().await?;
        self.complete_pending_factory_reset_and_recommission()
            .await?;
        Ok(events)
    }

    async fn fatal(&mut self, error: RouterAppError) -> ! {
        O::on_fault(self.node.device(), error);
        self.parts.diagnostics.record(DiagnosticEvent::Fatal(error));
        self.set_status(RouterStatus::Fault { archetype: K::ID });
        let slice_us = self.max_wait_us().min(1_000_000);
        let mac = self.node.device_mut().mac_mut();
        // A deaf receiver acknowledges nothing: children see that their
        // parent is gone.
        let _ = mac
            .mlme_set(PibAttribute::MacRxOnWhenIdle, PibValue::Bool(false))
            .await;
        let mut left_us = FAULT_RESET_PAUSE_US;
        while left_us != 0 {
            self.parts.supervisor.heartbeat();
            let wait_us = left_us.min(slice_us);
            self.node.device_mut().mac_mut().delay_micros(wait_us).await;
            left_us -= wait_us;
        }
        self.parts.supervisor.reset()
    }

    async fn run(&mut self) -> ! {
        let error = 'run: {
            if let Err(error) = self.initialize().await {
                break 'run error;
            }
            loop {
                // `step` and its `step_deferred_factory_reset*` forwarders are
                // thin enough that LLVM inlines the whole `step_joined` body
                // here. The loop's resume dispatch then re-emits that body on
                // every resume edge, so it must be awaited behind a vtable.
                if let Err(error) = await_out_of_line!(self.step()) {
                    break 'run error;
                }
            }
        };
        self.fatal(error).await
    }
}

#[cfg(feature = "router")]
type RelayCore<'a, M, S, P, St, Sv, D, O> =
    RouterCore<'a, M, S, P, RelayRouter, NoChildren, NoApsTables, RelayArchetype, St, Sv, D, O>;

type AlwaysOnEndDeviceCore<'a, M, S, P, St, Sv, D, O> = RouterCore<
    'a,
    M,
    S,
    P,
    EndDevice,
    NoChildren,
    NoApsTables,
    AlwaysOnEndDeviceArchetype,
    St,
    Sv,
    D,
    O,
>;

/// Mains-powered, non-routing Zigbee end-device application.
///
/// This frontend is intentionally distinct from the router frontends: its
/// [`zigbee_runtime::role::EndDevice`] role accepts only
/// [`DeviceType::EndDevice`], carries no routing or child-serving state, and
/// uses Network Steering for fresh join and persisted rejoin. Construction
/// rejects a sleepy or receiver-off device, so an `AlwaysOnEndDeviceApp`
/// cannot advertise `macRxOnWhenIdle = false`.
pub struct AlwaysOnEndDeviceApp<'a, M, S, P, St, Sv, D, O = NoObserver>
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    O: RouterObserver<M, EndDevice>,
{
    core: AlwaysOnEndDeviceCore<'a, M, S, P, St, Sv, D, O>,
}

impl<'a, M, S, P, St, Sv, D, O> AlwaysOnEndDeviceApp<'a, M, S, P, St, Sv, D, O>
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    O: RouterObserver<M, EndDevice>,
{
    /// Construct with a statically selected non-default observer type `O`.
    pub fn new_observed(
        node: RouterNode<'a, M, S, P, EndDevice>,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Ok(Self {
            core: RouterCore::new(node, NoChildren, NoApsTables, policy, parts)?,
        })
    }

    pub const fn node(&self) -> &RouterNode<'a, M, S, P, EndDevice> {
        &self.core.node
    }

    pub fn node_mut(&mut self) -> &mut RouterNode<'a, M, S, P, EndDevice> {
        &mut self.core.node
    }

    pub fn parts(&self) -> &RouterParts<St, Sv, D> {
        &self.core.parts
    }

    pub fn parts_mut(&mut self) -> &mut RouterParts<St, Sv, D> {
        &mut self.core.parts
    }

    /// End after an error of [`Self::initialize`] or [`Self::step`]: report
    /// it, wait [`FAULT_RESET_PAUSE_US`], reset.
    pub async fn fatal(&mut self, error: RouterAppError) -> ! {
        self.core.fatal(error).await
    }

    pub async fn initialize(&mut self) -> Result<(), RouterAppError> {
        self.core.initialize().await
    }

    /// Initialize without committing an automatically requested network
    /// reset. Safety-critical composition roots can make fitted outputs and
    /// application state durable before calling
    /// [`Self::complete_pending_factory_reset_and_recommission`].
    pub async fn initialize_deferred_factory_reset(&mut self) -> Result<(), RouterAppError> {
        self.core.initialize_deferred_factory_reset().await
    }

    pub const fn factory_reset_pending(&self) -> bool {
        self.core.factory_reset_pending()
    }

    /// Work counters for idle-cost measurements ([`MaintenanceCounters`]).
    #[cfg(feature = "idle-maintenance")]
    pub const fn maintenance_counters(&self) -> MaintenanceCounters {
        self.core.maintenance_counters()
    }

    /// The composition root changed the stack outside `step` (a host
    /// request, a provisioned key, a send): the next step runs the
    /// maintenance (`idle-maintenance`; see
    /// [`RouterPolicy::idle_maintenance_ms`]).
    #[cfg(feature = "idle-maintenance")]
    pub fn note_activity(&mut self) {
        self.core.note_activity();
    }

    /// Bound the following receive windows to `limit_us` (`None`: the
    /// policy's slice, and an idle step's window lasts until its
    /// maintenance is due), e.g. by a host link's next deadline, or by how
    /// often a host link without a wake-up must be serviced
    /// (`idle-maintenance`).
    #[cfg(feature = "idle-maintenance")]
    pub fn limit_next_wait(&mut self, limit_us: Option<u32>) {
        self.core.idle.wait_limit_us = limit_us;
    }

    /// The last step was an idle one: it only received, nothing arrived,
    /// and the maintenance did not run (`idle-maintenance`).
    #[cfg(feature = "idle-maintenance")]
    pub const fn last_step_idle(&self) -> bool {
        self.core.idle.last_step_idle
    }

    pub async fn complete_pending_factory_reset_and_recommission(
        &mut self,
    ) -> Result<(), RouterAppError> {
        self.core
            .complete_pending_factory_reset_and_recommission()
            .await
    }

    /// Urgently factory-reset durable network state and schedule fresh
    /// Network Steering before the next [`Self::step`].
    pub async fn urgent_factory_reset_and_recommission(&mut self) -> Result<(), RouterAppError> {
        self.core.urgent_factory_reset_and_recommission().await
    }

    /// Explicitly request commissioning, normally from a button press.
    ///
    /// After a Leave without rejoin (or Trust Center Remove-Device) the node
    /// stays factory-new and performs no automatic network search until this
    /// is called. It also clears a running retry backoff so the next
    /// [`Self::step`] attempts immediately. Returns `false` while joined or
    /// while a factory reset is still pending.
    pub fn request_commissioning(&mut self) -> bool {
        self.core.request_commissioning()
    }

    /// Whether the node is factory-new after a Leave and waits for
    /// [`Self::request_commissioning`].
    pub const fn awaiting_commissioning_request(&self) -> bool {
        self.core.awaiting_commissioning_request()
    }

    pub async fn step(&mut self) -> Result<StepEvents, RouterAppError> {
        self.core.step().await
    }

    /// Run one finite step while deferring any network reset requested by the
    /// stack until the composition root has completed its safety transaction.
    pub async fn step_deferred_factory_reset(&mut self) -> Result<StepEvents, RouterAppError> {
        self.core.step_deferred_factory_reset().await
    }

    pub async fn run(&mut self) -> ! {
        self.core.run().await
    }
}

impl<'a, M, S, P, St, Sv, D> AlwaysOnEndDeviceApp<'a, M, S, P, St, Sv, D, NoObserver>
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
{
    pub fn new(
        node: RouterNode<'a, M, S, P, EndDevice>,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Self::new_observed(node, policy, parts)
    }
}

/// Forwarding-only router application.
#[cfg(feature = "router")]
pub struct RelayRouterApp<'a, M, S, P, St, Sv, D, O = NoObserver>
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    O: RouterObserver<M, RelayRouter>,
{
    core: RelayCore<'a, M, S, P, St, Sv, D, O>,
}

#[cfg(feature = "router")]
impl<'a, M, S, P, St, Sv, D, O> RelayRouterApp<'a, M, S, P, St, Sv, D, O>
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    O: RouterObserver<M, RelayRouter>,
{
    /// Construct with a statically selected non-default observer type `O`.
    pub fn new_observed(
        node: RouterNode<'a, M, S, P, RelayRouter>,
        children: NoChildren,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Ok(Self {
            core: RouterCore::new(node, children, NoApsTables, policy, parts)?,
        })
    }

    pub const fn node(&self) -> &RouterNode<'a, M, S, P, RelayRouter> {
        &self.core.node
    }

    pub fn node_mut(&mut self) -> &mut RouterNode<'a, M, S, P, RelayRouter> {
        &mut self.core.node
    }

    /// Attach the product-owned durable Green Power Proxy Table store.
    /// Required before [`Self::run`]/`step` when `green-power` is enabled.
    #[cfg(feature = "green-power")]
    pub fn set_green_power_store(
        &mut self,
        store: &'a mut dyn zigbee_runtime::gp_store::GpProxyStore,
    ) {
        self.core.set_gp_store(store);
    }

    pub const fn children(&self) -> &NoChildren {
        &self.core.children
    }

    pub fn parts(&self) -> &RouterParts<St, Sv, D> {
        &self.core.parts
    }

    pub fn parts_mut(&mut self) -> &mut RouterParts<St, Sv, D> {
        &mut self.core.parts
    }

    /// End after an error of [`Self::initialize`] or [`Self::step`]: report
    /// it, wait [`FAULT_RESET_PAUSE_US`], reset.
    pub async fn fatal(&mut self, error: RouterAppError) -> ! {
        self.core.fatal(error).await
    }

    pub async fn initialize(&mut self) -> Result<(), RouterAppError> {
        self.core.initialize().await
    }

    pub async fn initialize_deferred_factory_reset(&mut self) -> Result<(), RouterAppError> {
        self.core.initialize_deferred_factory_reset().await
    }

    pub const fn factory_reset_pending(&self) -> bool {
        self.core.factory_reset_pending()
    }

    /// Work counters for idle-cost measurements ([`MaintenanceCounters`]).
    #[cfg(feature = "idle-maintenance")]
    pub const fn maintenance_counters(&self) -> MaintenanceCounters {
        self.core.maintenance_counters()
    }

    /// The composition root changed the stack outside `step` (a host
    /// request, a provisioned key, a send): the next step runs the
    /// maintenance (`idle-maintenance`; see
    /// [`RouterPolicy::idle_maintenance_ms`]).
    #[cfg(feature = "idle-maintenance")]
    pub fn note_activity(&mut self) {
        self.core.note_activity();
    }

    /// Bound the following receive windows to `limit_us` (`None`: the
    /// policy's slice, and an idle step's window lasts until its
    /// maintenance is due), e.g. by a host link's next deadline, or by how
    /// often a host link without a wake-up must be serviced
    /// (`idle-maintenance`).
    #[cfg(feature = "idle-maintenance")]
    pub fn limit_next_wait(&mut self, limit_us: Option<u32>) {
        self.core.idle.wait_limit_us = limit_us;
    }

    /// The last step was an idle one: it only received, nothing arrived,
    /// and the maintenance did not run (`idle-maintenance`).
    #[cfg(feature = "idle-maintenance")]
    pub const fn last_step_idle(&self) -> bool {
        self.core.idle.last_step_idle
    }

    pub async fn complete_pending_factory_reset_and_recommission(
        &mut self,
    ) -> Result<(), RouterAppError> {
        self.core
            .complete_pending_factory_reset_and_recommission()
            .await
    }

    /// Urgently factory-reset durable network state and schedule fresh
    /// Network Steering.
    ///
    /// Call this directly from the product event loop before [`Self::step`]
    /// when a fitted control requests reset. The operation itself never starts
    /// steering: the next `step()` owns the fresh commissioning attempt after
    /// the security journal reset has completed.
    pub async fn urgent_factory_reset_and_recommission(&mut self) -> Result<(), RouterAppError> {
        self.core.urgent_factory_reset_and_recommission().await
    }

    /// Explicitly request commissioning, normally from a button press.
    ///
    /// After a Leave without rejoin (or Trust Center Remove-Device) the node
    /// stays factory-new and performs no automatic network search until this
    /// is called. It also clears a running retry backoff so the next
    /// [`Self::step`] attempts immediately. Returns `false` while joined or
    /// while a factory reset is still pending.
    pub fn request_commissioning(&mut self) -> bool {
        self.core.request_commissioning()
    }

    /// Whether the node is factory-new after a Leave and waits for
    /// [`Self::request_commissioning`].
    pub const fn awaiting_commissioning_request(&self) -> bool {
        self.core.awaiting_commissioning_request()
    }

    pub async fn step(&mut self) -> Result<StepEvents, RouterAppError> {
        self.core.step().await
    }

    pub async fn step_deferred_factory_reset(&mut self) -> Result<StepEvents, RouterAppError> {
        self.core.step_deferred_factory_reset().await
    }

    pub async fn run(&mut self) -> ! {
        self.core.run().await
    }
}

#[cfg(feature = "router")]
impl<'a, M, S, P, St, Sv, D> RelayRouterApp<'a, M, S, P, St, Sv, D, NoObserver>
where
    M: MacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
{
    pub fn new(
        node: RouterNode<'a, M, S, P, RelayRouter>,
        children: NoChildren,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Self::new_observed(node, children, policy, parts)
    }
}

#[cfg(feature = "router")]
type ParentCore<'a, M, S, P, C, A, St, Sv, D, O> =
    RouterCore<'a, M, S, P, Router, PersistentChildren<C>, A, ParentArchetype, St, Sv, D, O>;

/// Child-capable persistent router application.
#[cfg(feature = "router")]
pub struct ParentRouterApp<'a, M, S, P, C, St, Sv, D, O = NoObserver, A = NoApsTables>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    O: RouterObserver<M, Router>,
{
    core: ParentCore<'a, M, S, P, C, A, St, Sv, D, O>,
}

#[cfg(feature = "router")]
impl<'a, M, S, P, C, St, Sv, D, O, A> ParentRouterApp<'a, M, S, P, C, St, Sv, D, O, A>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    O: RouterObserver<M, Router>,
    A: ApsTableLifecycle<M, S, P, Router>,
{
    /// Construct with a statically selected non-default observer type `O`.
    pub fn new_observed_with_aps_tables(
        node: RouterNode<'a, M, S, P, Router>,
        children: PersistentChildren<C>,
        aps_tables: A,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Ok(Self {
            core: RouterCore::new(node, children, aps_tables, policy, parts)?,
        })
    }

    pub const fn node(&self) -> &RouterNode<'a, M, S, P, Router> {
        &self.core.node
    }

    pub fn node_mut(&mut self) -> &mut RouterNode<'a, M, S, P, Router> {
        &mut self.core.node
    }

    /// Attach the product-owned durable Green Power Proxy Table store.
    /// Required before [`Self::run`]/`step` when `green-power` is enabled.
    #[cfg(feature = "green-power")]
    pub fn set_green_power_store(
        &mut self,
        store: &'a mut dyn zigbee_runtime::gp_store::GpProxyStore,
    ) {
        self.core.set_gp_store(store);
    }

    pub const fn children(&self) -> &PersistentChildren<C> {
        &self.core.children
    }

    pub fn children_mut(&mut self) -> &mut PersistentChildren<C> {
        &mut self.core.children
    }

    pub const fn aps_tables(&self) -> &A {
        &self.core.aps_tables
    }

    pub fn aps_tables_mut(&mut self) -> &mut A {
        &mut self.core.aps_tables
    }

    pub fn parts(&self) -> &RouterParts<St, Sv, D> {
        &self.core.parts
    }

    pub fn parts_mut(&mut self) -> &mut RouterParts<St, Sv, D> {
        &mut self.core.parts
    }

    /// End after an error of [`Self::initialize`] or [`Self::step`]: report
    /// it, wait [`FAULT_RESET_PAUSE_US`], reset.
    pub async fn fatal(&mut self, error: RouterAppError) -> ! {
        self.core.fatal(error).await
    }

    pub async fn initialize(&mut self) -> Result<(), RouterAppError> {
        self.core.initialize().await
    }

    pub async fn initialize_deferred_factory_reset(&mut self) -> Result<(), RouterAppError> {
        self.core.initialize_deferred_factory_reset().await
    }

    pub const fn factory_reset_pending(&self) -> bool {
        self.core.factory_reset_pending()
    }

    /// Work counters for idle-cost measurements ([`MaintenanceCounters`]).
    #[cfg(feature = "idle-maintenance")]
    pub const fn maintenance_counters(&self) -> MaintenanceCounters {
        self.core.maintenance_counters()
    }

    /// The composition root changed the stack outside `step` (a host
    /// request, a provisioned key, a send): the next step runs the
    /// maintenance (`idle-maintenance`; see
    /// [`RouterPolicy::idle_maintenance_ms`]).
    #[cfg(feature = "idle-maintenance")]
    pub fn note_activity(&mut self) {
        self.core.note_activity();
    }

    /// Bound the following receive windows to `limit_us` (`None`: the
    /// policy's slice, and an idle step's window lasts until its
    /// maintenance is due), e.g. by a host link's next deadline, or by how
    /// often a host link without a wake-up must be serviced
    /// (`idle-maintenance`).
    #[cfg(feature = "idle-maintenance")]
    pub fn limit_next_wait(&mut self, limit_us: Option<u32>) {
        self.core.idle.wait_limit_us = limit_us;
    }

    /// The last step was an idle one: it only received, nothing arrived,
    /// and the maintenance did not run (`idle-maintenance`).
    #[cfg(feature = "idle-maintenance")]
    pub const fn last_step_idle(&self) -> bool {
        self.core.idle.last_step_idle
    }

    pub async fn complete_pending_factory_reset_and_recommission(
        &mut self,
    ) -> Result<(), RouterAppError> {
        self.core
            .complete_pending_factory_reset_and_recommission()
            .await
    }

    /// Urgently factory-reset durable network and child state, then schedule
    /// fresh Network Steering.
    ///
    /// Call this directly from the product event loop before [`Self::step`].
    /// The journal-aware node reset and persistent child clear both complete
    /// before the next `step()` can begin steering.
    pub async fn urgent_factory_reset_and_recommission(&mut self) -> Result<(), RouterAppError> {
        self.core.urgent_factory_reset_and_recommission().await
    }

    /// Explicitly request commissioning, normally from a button press.
    ///
    /// After a Leave without rejoin (or Trust Center Remove-Device) the node
    /// stays factory-new and performs no automatic network search until this
    /// is called. It also clears a running retry backoff so the next
    /// [`Self::step`] attempts immediately. Returns `false` while joined or
    /// while a factory reset is still pending.
    pub fn request_commissioning(&mut self) -> bool {
        self.core.request_commissioning()
    }

    /// Whether the node is factory-new after a Leave and waits for
    /// [`Self::request_commissioning`].
    pub const fn awaiting_commissioning_request(&self) -> bool {
        self.core.awaiting_commissioning_request()
    }

    pub async fn step(&mut self) -> Result<StepEvents, RouterAppError> {
        self.core.step().await
    }

    pub async fn step_deferred_factory_reset(&mut self) -> Result<StepEvents, RouterAppError> {
        self.core.step_deferred_factory_reset().await
    }

    pub async fn run(&mut self) -> ! {
        self.core.run().await
    }
}

#[cfg(feature = "router")]
impl<'a, M, S, P, C, St, Sv, D, O> ParentRouterApp<'a, M, S, P, C, St, Sv, D, O, NoApsTables>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    O: RouterObserver<M, Router>,
{
    pub fn new_observed(
        node: RouterNode<'a, M, S, P, Router>,
        children: PersistentChildren<C>,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Self::new_observed_with_aps_tables(node, children, NoApsTables, policy, parts)
    }
}

#[cfg(feature = "router")]
impl<'a, M, S, P, C, St, Sv, D> ParentRouterApp<'a, M, S, P, C, St, Sv, D, NoObserver, NoApsTables>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
{
    pub fn new(
        node: RouterNode<'a, M, S, P, Router>,
        children: PersistentChildren<C>,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Self::new_observed(node, children, policy, parts)
    }
}

#[cfg(feature = "router")]
impl<'a, M, S, P, C, St, Sv, D, A> ParentRouterApp<'a, M, S, P, C, St, Sv, D, NoObserver, A>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    A: ApsTableLifecycle<M, S, P, Router>,
{
    pub fn new_with_aps_tables(
        node: RouterNode<'a, M, S, P, Router>,
        children: PersistentChildren<C>,
        aps_tables: A,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Self::new_observed_with_aps_tables(node, children, aps_tables, policy, parts)
    }
}

/// Coordinator frontend with an authoritative, durable Zigbee Trust Center.
#[cfg(feature = "trust-center")]
pub struct TrustCenterCoordinatorApp<'a, M, S, P, C, T, St, Sv, D, O = NoObserver, A = NoApsTables>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    T: TrustCenterDeviceStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    O: RouterObserver<M, Router>,
{
    coordinator: CoordinatorApp<'a, M, S, P, C, St, Sv, D, O, A>,
    trust_center: TrustCenterRuntime<T>,
    pending_local_child_departure_completion: Option<[u8; 8]>,
}

#[cfg(feature = "trust-center")]
impl<'a, M, S, P, C, T, St, Sv, D, O, A>
    TrustCenterCoordinatorApp<'a, M, S, P, C, T, St, Sv, D, O, A>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    T: TrustCenterDeviceStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    O: RouterObserver<M, Router>,
    A: ApsTableLifecycle<M, S, P, Router>,
{
    pub fn new_observed_with_aps_tables(
        node: RouterNode<'a, M, S, P, Router>,
        children: PersistentChildren<C>,
        aps_tables: A,
        trust_center_store: T,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Ok(Self {
            coordinator: CoordinatorApp::new_observed_with_aps_tables(
                node, children, aps_tables, policy, parts,
            )?,
            trust_center: TrustCenterRuntime::new(trust_center_store),
            pending_local_child_departure_completion: None,
        })
    }

    /// [`Self::new_observed_with_aps_tables`] directly into caller-provided
    /// (normally static) storage. The Trust Center runtime (about 40 KiB
    /// with `ncp-capacity`) is initialized in place instead of being built
    /// on the stack and moved; only the coordinator frontend is moved.
    /// On an error `dst` stays uninitialized.
    pub fn new_observed_with_aps_tables_into<'s>(
        dst: &'s mut core::mem::MaybeUninit<Self>,
        node: RouterNode<'a, M, S, P, Router>,
        children: PersistentChildren<C>,
        aps_tables: A,
        trust_center_store: T,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<&'s mut Self, RouterAppError> {
        // Every field is written below; a new field must be added there.
        let _exhaustive = |app: &Self| {
            let Self {
                coordinator: _,
                trust_center: _,
                pending_local_child_departure_completion: _,
            } = app;
        };
        let coordinator = CoordinatorApp::new_observed_with_aps_tables(
            node, children, aps_tables, policy, parts,
        )?;
        let slot = dst.as_mut_ptr();
        // SAFETY: `slot` is valid, aligned, uninitialized storage for `Self`
        // and every field is written exactly once before the reference is
        // created.
        unsafe {
            core::ptr::addr_of_mut!((*slot).coordinator).write(coordinator);
            TrustCenterRuntime::write_into(
                core::ptr::addr_of_mut!((*slot).trust_center),
                trust_center_store,
            );
            core::ptr::addr_of_mut!((*slot).pending_local_child_departure_completion).write(None);
            Ok(&mut *slot)
        }
    }

    pub const fn coordinator(&self) -> &CoordinatorApp<'a, M, S, P, C, St, Sv, D, O, A> {
        &self.coordinator
    }

    pub fn coordinator_mut(&mut self) -> &mut CoordinatorApp<'a, M, S, P, C, St, Sv, D, O, A> {
        &mut self.coordinator
    }

    pub const fn trust_center(&self) -> &TrustCenterRuntime<T> {
        &self.trust_center
    }

    pub fn trust_center_mut(&mut self) -> &mut TrustCenterRuntime<T> {
        &mut self.trust_center
    }

    pub const fn node(&self) -> &RouterNode<'a, M, S, P, Router> {
        self.coordinator.node()
    }

    pub fn node_mut(&mut self) -> &mut RouterNode<'a, M, S, P, Router> {
        self.coordinator.node_mut()
    }

    /// Attach the product-owned durable Green Power Proxy Table store.
    #[cfg(feature = "green-power")]
    pub fn set_green_power_store(
        &mut self,
        store: &'a mut dyn zigbee_runtime::gp_store::GpProxyStore,
    ) {
        self.coordinator.set_green_power_store(store);
    }

    pub fn provision_install_code(
        &mut self,
        address: [u8; 8],
        install_code: &[u8],
    ) -> Result<[u8; 16], RouterAppError> {
        let key = self.trust_center.provision_install_code(
            self.coordinator.node_mut().device_mut(),
            address,
            install_code,
        )?;
        self.coordinator
            .node_mut()
            .tombstone_retired_trust_center_link_key_replay_counters()?;
        Ok(key)
    }

    pub fn provision_trust_center_link_key(
        &mut self,
        address: [u8; 8],
        key: [u8; 16],
    ) -> Result<(), RouterAppError> {
        self.trust_center.provision_link_key(
            self.coordinator.node_mut().device_mut(),
            address,
            key,
        )?;
        self.coordinator
            .node_mut()
            .tombstone_retired_trust_center_link_key_replay_counters()?;
        Ok(())
    }

    pub async fn initialize(&mut self) -> Result<(), RouterAppError> {
        let core = &self.coordinator.core;
        if core.initialized
            && core.node.device().is_joined()
            && !core.factory_reset_pending()
            && !self.trust_center.is_initialized()
        {
            // The coordinator started and the Trust Center did not.
            return self.ensure_trust_center_initialized().await;
        }
        let commissioned = self
            .coordinator
            .node_mut()
            .load_security_state()?
            .is_some_and(|state| state.commissioned);
        if !commissioned {
            // The factory-new security record is the cross-journal reset
            // tombstone. Clear a possibly stale same-EPID Trust Center table
            // before formation can make it look current again.
            #[cfg(not(feature = "ncp-capacity"))]
            self.trust_center
                .clear(self.coordinator.node_mut().device_mut())?;
            // A host can still restore the network before this one, should the
            // formation fail.
            #[cfg(feature = "ncp-capacity")]
            self.retire_trust_center(0)?;
        }
        self.coordinator.initialize().await?;
        self.ensure_trust_center_initialized().await?;
        Ok(())
    }

    pub async fn initialize_deferred_factory_reset(&mut self) -> Result<(), RouterAppError> {
        let commissioned = self
            .coordinator
            .node_mut()
            .load_security_state()?
            .is_some_and(|state| state.commissioned);
        if !commissioned {
            self.trust_center
                .clear(self.coordinator.node_mut().device_mut())?;
        }
        self.coordinator.initialize_deferred_factory_reset().await?;
        self.ensure_trust_center_initialized().await?;
        Ok(())
    }

    pub const fn factory_reset_pending(&self) -> bool {
        self.coordinator.factory_reset_pending()
    }

    /// Work counters for idle-cost measurements ([`MaintenanceCounters`]).
    #[cfg(feature = "idle-maintenance")]
    pub const fn maintenance_counters(&self) -> MaintenanceCounters {
        self.coordinator.core.maintenance_counters()
    }

    /// The composition root changed the stack outside `step` (a host
    /// request, a provisioned key, a send): the next step runs the
    /// maintenance (`idle-maintenance`; see
    /// [`RouterPolicy::idle_maintenance_ms`]).
    #[cfg(feature = "idle-maintenance")]
    pub fn note_activity(&mut self) {
        self.coordinator.core.note_activity();
    }

    /// Bound the following receive windows to `limit_us` (`None`: the
    /// policy's slice, and an idle step's window lasts until its
    /// maintenance is due), e.g. by a host link's next deadline, or by how
    /// often a host link without a wake-up must be serviced
    /// (`idle-maintenance`).
    #[cfg(feature = "idle-maintenance")]
    pub fn limit_next_wait(&mut self, limit_us: Option<u32>) {
        self.coordinator.core.idle.wait_limit_us = limit_us;
    }

    /// The last step was an idle one: it only received, nothing arrived,
    /// and the maintenance did not run (`idle-maintenance`).
    #[cfg(feature = "idle-maintenance")]
    pub const fn last_step_idle(&self) -> bool {
        self.coordinator.core.idle.last_step_idle
    }

    /// Whether the last [`Self::step`] received a frame, also when it failed
    /// afterwards.
    #[cfg(feature = "idle-maintenance")]
    pub const fn last_step_received(&self) -> bool {
        self.coordinator.core.idle.last_step_received
    }

    pub async fn complete_pending_factory_reset_and_recommission(
        &mut self,
    ) -> Result<(), RouterAppError> {
        if !self.coordinator.factory_reset_pending() {
            return Ok(());
        }
        self.keep_key_counter_limits()?;
        // Commit the factory-new security record first: after a power cut the
        // old network resumes from intact journals. Once it commits, startup
        // clears stale Trust-Center/child/APS state before a fresh formation.
        self.coordinator
            .complete_pending_factory_reset_and_recommission()
            .await?;
        self.trust_center
            .clear(self.coordinator.node_mut().device_mut())?;
        Ok(())
    }

    pub async fn urgent_factory_reset_and_recommission(&mut self) -> Result<(), RouterAppError> {
        self.keep_key_counter_limits()?;
        let reset = self.coordinator.urgent_factory_reset_and_recommission();
        reset.await?;
        self.trust_center
            .clear(self.coordinator.node_mut().device_mut())?;
        Ok(())
    }

    /// See [`CoordinatorApp::request_commissioning`].
    pub fn request_commissioning(&mut self) -> bool {
        self.coordinator.request_commissioning()
    }

    /// See [`CoordinatorApp::awaiting_commissioning_request`].
    pub const fn awaiting_commissioning_request(&self) -> bool {
        self.coordinator.awaiting_commissioning_request()
    }

    pub async fn step_deferred_factory_reset(&mut self) -> Result<StepEvents, RouterAppError> {
        // An idle core step (`idle-maintenance`): the core is idle and the
        // Trust Center, checked now (not as cached by the last step), is
        // initialized with no barrier or timed work outstanding, so neither
        // its barriers before the step nor its follow-up after it have work
        // unless the step saw activity. Otherwise the core runs a complete
        // step too.
        // The Trust Center ages its deadlines in its own whole seconds
        // (`TrustCenterRuntime::poll`): an idle window ends at the next one
        // while a deadline runs, and that step is a complete one.
        #[cfg(feature = "idle-maintenance")]
        {
            let now = self.coordinator.core.now_us();
            self.coordinator.core.idle.outer_deadline_us = self
                .trust_center
                .next_aging_us(now)
                .map(|wait_us| now.wrapping_add(wait_us));
        }
        #[cfg(feature = "idle-maintenance")]
        let idle = self.coordinator.core.idle_step_ahead() && self.trust_center_idle_ready();
        #[cfg(feature = "idle-maintenance")]
        if !idle {
            self.coordinator.core.idle.quiescent = false;
        }
        #[cfg(not(feature = "idle-maintenance"))]
        let idle = false;
        if !idle {
            // A failed TC/replay restore can leave the NWK coordinator
            // running. Retry the barrier before the core is allowed to
            // receive or tick; checking only after core.step() exposes a
            // partially restored table.
            self.ensure_trust_center_initialized().await?;
            // Finish a failed revocation before another indication can
            // replace its pending replay tombstone.
            self.service_trust_center_replay_retirements()?;
            self.complete_pending_security_indication_durability()
                .await?;
        }
        let events = self
            .coordinator
            .core
            .step_deferred_factory_reset_mode::<true>()
            .await?;
        #[cfg(feature = "idle-maintenance")]
        if self.coordinator.core.idle.last_step_idle {
            return Ok(events);
        }
        // The core settled its quiescence before this fallible follow-up:
        // it holds only once the follow-up completed and left the Trust
        // Center ready (an error, or a follow-up that left work, keeps the
        // next step complete).
        #[cfg(feature = "idle-maintenance")]
        let settled = core::mem::take(&mut self.coordinator.core.idle.quiescent);
        if !self.coordinator.factory_reset_pending() {
            self.ensure_trust_center_initialized().await?;
            self.handle_security_events(&events).await?;
            self.service_trust_center_replay_retirements()?;
            self.trust_center
                .poll(self.coordinator.node_mut().device_mut())
                .await?;
            self.service_trust_center_replay_retirements()?;
            self.service_network_key_rotation(false)?;
            self.stage_pending_trust_center_child_removal()?;
        }
        #[cfg(feature = "idle-maintenance")]
        {
            self.coordinator.core.idle.quiescent = settled
                && self.trust_center_idle_ready()
                && !self.coordinator.node().device().has_timed_work();
        }
        Ok(events)
    }

    /// The Trust Center has nothing for an idle step to skip
    /// (`idle-maintenance`): initialized, no durability barrier (security
    /// indication commit, local child departure, replay tombstone, network
    /// key activation, child removal to stage) and no timed work. Read from
    /// the live state at every step: a journal compaction or a failed
    /// follow-up after the last step is seen.
    #[cfg(feature = "idle-maintenance")]
    fn trust_center_idle_ready(&self) -> bool {
        let device = self.coordinator.node().device();
        !self.coordinator.factory_reset_pending()
            && self.trust_center.is_initialized()
            && !self.trust_center.has_timed_work()
            && !device.security_indication_persistence_pending()
            && self.pending_local_child_departure_completion.is_none()
            && self
                .trust_center
                .pending_device_replay_tombstone()
                .is_none()
            && self.trust_center.pending_network_key_activation().is_none()
            && self
                .trust_center
                .pending_local_child_removal(device)
                .is_none()
    }

    async fn ensure_trust_center_initialized(&mut self) -> Result<(), RouterAppError> {
        if self.coordinator.factory_reset_pending()
            || !self.coordinator.node().device().is_joined()
            || self.trust_center.is_initialized()
        {
            return Ok(());
        }
        let (device, replay_store) = self.coordinator.node_mut().device_and_security_store_mut();
        self.trust_center
            .initialize_with_security_store(device, replay_store)
            .await?;
        self.service_trust_center_replay_retirements()?;
        self.service_network_key_rotation(false)?;
        self.stage_pending_trust_center_child_removal()
    }

    pub async fn step(&mut self) -> Result<StepEvents, RouterAppError> {
        let events = self.step_deferred_factory_reset().await?;
        self.complete_pending_factory_reset_and_recommission()
            .await?;
        Ok(events)
    }

    async fn handle_security_events(&mut self, events: &StepEvents) -> Result<(), RouterAppError> {
        for event in events.iter() {
            if let StackEvent::DeviceAnnounced {
                address,
                short_address,
                capabilities,
            } = event
            {
                self.trust_center.handle_device_announce(
                    self.coordinator.node().device(),
                    *address,
                    *short_address,
                    *capabilities,
                )?;
            }
            if let StackEvent::ApsSecurityIndication(indication) = event {
                let local_child_departure = match indication {
                    zigbee_aps::apsme::ApsmeSecurityIndication::UpdateDevice(indication)
                        if indication.status
                            == zigbee_aps::apsme::ApsUpdateDeviceStatus::DeviceLeft
                            && indication.source_address
                                == self
                                    .coordinator
                                    .node()
                                    .device()
                                    .bdb()
                                    .zdo()
                                    .nwk()
                                    .nib()
                                    .ieee_address =>
                    {
                        Some(indication.device_address)
                    }
                    _ => None,
                };
                // An error here leaves the APS barrier to the next step.
                self.trust_center
                    .handle_indication(self.coordinator.node_mut().device_mut(), *indication)
                    .await?;
                self.service_trust_center_replay_retirements()?;
                self.stage_pending_trust_center_child_removal()?;
                self.pending_local_child_departure_completion = local_child_departure;
                self.complete_pending_security_indication_durability()
                    .await?;
            }
        }
        Ok(())
    }

    /// Release the APS layer after a security command: its replay floor
    /// first, then its acknowledgement. Decided by the APS layer's own state,
    /// so it also ends the barrier of a command whose step failed, wherever
    /// that was: until then APS drops every frame. Such a command is lost
    /// (its floor is committed and it is not processed again).
    async fn complete_pending_security_indication_durability(
        &mut self,
    ) -> Result<(), RouterAppError> {
        if self
            .coordinator
            .node()
            .device()
            .security_indication_persistence_pending()
        {
            self.service_trust_center_replay_retirements()?;
            self.coordinator
                .node_mut()
                .complete_security_indication_persistence()
                .await?;
        }
        if let Some(child_address) = self.pending_local_child_departure_completion {
            let core = &mut self.coordinator.core;
            core.children
                .complete_local_departure(&mut core.node, &child_address)?;
            self.pending_local_child_departure_completion = None;
        }
        Ok(())
    }

    fn service_trust_center_replay_retirements(&mut self) -> Result<(), RouterAppError> {
        while let Some(address) = self.trust_center.pending_device_replay_tombstone() {
            self.coordinator
                .node_mut()
                .tombstone_replay_counters(ReplayCounterTombstone::Device(address))?;
            // A power cut from here on repeats the removal: its intent is
            // in the device's record until the record goes, and what is kept
            // of the record is stored before that.
            self.complete_device_revocation(address)?;
        }
        self.coordinator
            .node_mut()
            .tombstone_retired_trust_center_link_key_replay_counters()?;
        Ok(())
    }

    /// Start a centralized Network-Key rotation using the configured BDB
    /// broadcast/unicast update method.
    ///
    /// The staged key and Trust Center intent are committed in separate
    /// journals with recovery ordering; normal `step()` calls perform
    /// distribution, Switch-Key, activation, and transaction cleanup.
    pub async fn request_network_key_rotation(&mut self) -> Result<(), RouterAppError> {
        self.ensure_trust_center_initialized().await?;
        self.service_network_key_rotation(true)
    }

    fn service_network_key_rotation(&mut self, force_start: bool) -> Result<(), RouterAppError> {
        if self.trust_center.pending_network_key_activation().is_some() {
            let activated = self
                .trust_center
                .activate_pending_network_key(self.coordinator.node_mut().device_mut())?;
            if activated {
                self.coordinator.core.checkpoint_security()?;
            }
            let (device, replay_store) =
                self.coordinator.node_mut().device_and_security_store_mut();
            self.trust_center
                .complete_network_key_rotation(device, replay_store)?;
            return Ok(());
        }
        if self.trust_center.network_key_rotation().is_some() {
            return Ok(());
        }

        let due = self
            .trust_center
            .network_key_rotation_due(self.coordinator.node().device());
        let orphaned = self
            .trust_center
            .has_orphaned_network_key_preparation(self.coordinator.node().device());
        if !force_start && !due && !orphaned {
            return Ok(());
        }
        let method = self
            .coordinator
            .node()
            .device()
            .bdb()
            .attributes()
            .trust_center_network_key_update_method;
        let target_sequence = self
            .trust_center
            .prepare_network_key_rotation(self.coordinator.node_mut().device_mut())?;
        self.coordinator.core.checkpoint_security()?;
        self.coordinator
            .node_mut()
            .tombstone_retired_network_key_replay_counters()?;
        if method == zigbee_runtime::trust_center_runtime::NetworkKeyUpdateMethod::Broadcast {
            let (device, store) = self.coordinator.node_mut().device_and_security_store_mut();
            if !device.begin_network_key_forwarding(store)? {
                return Err(zigbee_runtime::trust_center_runtime::TrustCenterRuntimeError::NetworkKeyRotationNotPrepared.into());
            }
        }
        self.trust_center.commit_network_key_rotation(
            self.coordinator.node().device(),
            target_sequence,
            method,
        )?;
        Ok(())
    }

    fn stage_pending_trust_center_child_removal(&mut self) -> Result<(), RouterAppError> {
        let Some(child_address) = self
            .trust_center
            .pending_local_child_removal(self.coordinator.node().device())
        else {
            return Ok(());
        };
        let core = &mut self.coordinator.core;
        if core
            .children
            .stage_removal(&mut core.node, &child_address)?
        {
            core.parts
                .diagnostics
                .record(DiagnosticEvent::ChildRemovalStaged { child_address });
        }
        Ok(())
    }

    /// Stage the durable parent-side removal of the current child
    /// `child_address` on the host's request (`NWK_REMOVE_DEVICE`): the
    /// router core asks it to leave (NWK Leave request, indirect) and evicts
    /// it from the child table, durably, also when it never answers (it
    /// left already). `false` when it is not a current child or a removal
    /// or departure of it is already staged.
    pub fn stage_child_removal(&mut self, child_address: &[u8; 8]) -> Result<bool, RouterAppError> {
        let core = &mut self.coordinator.core;
        let staged = core.children.stage_removal(&mut core.node, child_address)?;
        if staged {
            core.parts
                .diagnostics
                .record(DiagnosticEvent::ChildRemovalStaged {
                    child_address: *child_address,
                });
        }
        Ok(staged)
    }

    pub async fn run(&mut self) -> ! {
        let error = 'run: {
            if let Err(error) = self.initialize().await {
                break 'run error;
            }
            loop {
                // Same outlining boundary as `RouterCore::run`: the inlined
                // `step_joined` body would otherwise be re-emitted at every
                // resume edge of this loop.
                if let Err(error) = await_out_of_line!(self.step()) {
                    break 'run error;
                }
            }
        };
        self.coordinator.core.fatal(error).await
    }
}

#[cfg(feature = "trust-center")]
impl<'a, M, S, P, C, T, St, Sv, D, O>
    TrustCenterCoordinatorApp<'a, M, S, P, C, T, St, Sv, D, O, NoApsTables>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    T: TrustCenterDeviceStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    O: RouterObserver<M, Router>,
{
    pub fn new_observed(
        node: RouterNode<'a, M, S, P, Router>,
        children: PersistentChildren<C>,
        trust_center_store: T,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Self::new_observed_with_aps_tables(
            node,
            children,
            NoApsTables,
            trust_center_store,
            policy,
            parts,
        )
    }
}

#[cfg(feature = "trust-center")]
impl<'a, M, S, P, C, T, St, Sv, D>
    TrustCenterCoordinatorApp<'a, M, S, P, C, T, St, Sv, D, NoObserver, NoApsTables>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    T: TrustCenterDeviceStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
{
    pub fn new(
        node: RouterNode<'a, M, S, P, Router>,
        children: PersistentChildren<C>,
        trust_center_store: T,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Self::new_observed(node, children, trust_center_store, policy, parts)
    }
}

#[cfg(feature = "trust-center")]
impl<'a, M, S, P, C, T, St, Sv, D, A>
    TrustCenterCoordinatorApp<'a, M, S, P, C, T, St, Sv, D, NoObserver, A>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    T: TrustCenterDeviceStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    A: ApsTableLifecycle<M, S, P, Router>,
{
    pub fn new_with_aps_tables(
        node: RouterNode<'a, M, S, P, Router>,
        children: PersistentChildren<C>,
        aps_tables: A,
        trust_center_store: T,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Self::new_observed_with_aps_tables(
            node,
            children,
            aps_tables,
            trust_center_store,
            policy,
            parts,
        )
    }

    /// [`Self::new_with_aps_tables`] directly into caller-provided storage
    /// (see [`Self::new_observed_with_aps_tables_into`]).
    pub fn new_with_aps_tables_into<'s>(
        dst: &'s mut core::mem::MaybeUninit<Self>,
        node: RouterNode<'a, M, S, P, Router>,
        children: PersistentChildren<C>,
        aps_tables: A,
        trust_center_store: T,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<&'s mut Self, RouterAppError> {
        Self::new_observed_with_aps_tables_into(
            dst,
            node,
            children,
            aps_tables,
            trust_center_store,
            policy,
            parts,
        )
    }
}

#[cfg(feature = "router")]
type DistributedCore<'a, M, S, P, C, A, St, Sv, D, O> =
    RouterCore<'a, M, S, P, Router, PersistentChildren<C>, A, DistributedArchetype, St, Sv, D, O>;

/// Child-capable router that owns a distributed-security PAN.
///
/// The product must provision its certified distributed-security global link
/// key before initialization. This frontend can only resume or form a
/// distributed PAN; it cannot steer into a centralized network.
#[cfg(feature = "router")]
pub struct DistributedRouterApp<'a, M, S, P, C, St, Sv, D, O = NoObserver, A = NoApsTables>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    O: RouterObserver<M, Router>,
{
    core: DistributedCore<'a, M, S, P, C, A, St, Sv, D, O>,
}

#[cfg(feature = "router")]
impl<'a, M, S, P, C, St, Sv, D, O, A> DistributedRouterApp<'a, M, S, P, C, St, Sv, D, O, A>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    O: RouterObserver<M, Router>,
    A: ApsTableLifecycle<M, S, P, Router>,
{
    /// Construct with statically selected observer and APS-table store types.
    pub fn new_observed_with_aps_tables(
        node: RouterNode<'a, M, S, P, Router>,
        children: PersistentChildren<C>,
        aps_tables: A,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Ok(Self {
            core: RouterCore::new(node, children, aps_tables, policy, parts)?,
        })
    }

    pub const fn node(&self) -> &RouterNode<'a, M, S, P, Router> {
        &self.core.node
    }

    pub fn node_mut(&mut self) -> &mut RouterNode<'a, M, S, P, Router> {
        &mut self.core.node
    }

    /// Attach the product-owned durable Green Power Proxy Table store.
    /// Required before [`Self::run`]/`step` when `green-power` is enabled.
    #[cfg(feature = "green-power")]
    pub fn set_green_power_store(
        &mut self,
        store: &'a mut dyn zigbee_runtime::gp_store::GpProxyStore,
    ) {
        self.core.set_gp_store(store);
    }

    pub const fn children(&self) -> &PersistentChildren<C> {
        &self.core.children
    }

    pub fn children_mut(&mut self) -> &mut PersistentChildren<C> {
        &mut self.core.children
    }

    pub const fn aps_tables(&self) -> &A {
        &self.core.aps_tables
    }

    pub fn aps_tables_mut(&mut self) -> &mut A {
        &mut self.core.aps_tables
    }

    pub fn parts(&self) -> &RouterParts<St, Sv, D> {
        &self.core.parts
    }

    pub fn parts_mut(&mut self) -> &mut RouterParts<St, Sv, D> {
        &mut self.core.parts
    }

    /// End after an error of [`Self::initialize`] or [`Self::step`]: report
    /// it, wait [`FAULT_RESET_PAUSE_US`], reset.
    pub async fn fatal(&mut self, error: RouterAppError) -> ! {
        self.core.fatal(error).await
    }

    pub async fn initialize(&mut self) -> Result<(), RouterAppError> {
        self.core.initialize().await
    }

    pub async fn initialize_deferred_factory_reset(&mut self) -> Result<(), RouterAppError> {
        self.core.initialize_deferred_factory_reset().await
    }

    pub const fn factory_reset_pending(&self) -> bool {
        self.core.factory_reset_pending()
    }

    /// Work counters for idle-cost measurements ([`MaintenanceCounters`]).
    #[cfg(feature = "idle-maintenance")]
    pub const fn maintenance_counters(&self) -> MaintenanceCounters {
        self.core.maintenance_counters()
    }

    /// The composition root changed the stack outside `step` (a host
    /// request, a provisioned key, a send): the next step runs the
    /// maintenance (`idle-maintenance`; see
    /// [`RouterPolicy::idle_maintenance_ms`]).
    #[cfg(feature = "idle-maintenance")]
    pub fn note_activity(&mut self) {
        self.core.note_activity();
    }

    /// Bound the following receive windows to `limit_us` (`None`: the
    /// policy's slice, and an idle step's window lasts until its
    /// maintenance is due), e.g. by a host link's next deadline, or by how
    /// often a host link without a wake-up must be serviced
    /// (`idle-maintenance`).
    #[cfg(feature = "idle-maintenance")]
    pub fn limit_next_wait(&mut self, limit_us: Option<u32>) {
        self.core.idle.wait_limit_us = limit_us;
    }

    /// The last step was an idle one: it only received, nothing arrived,
    /// and the maintenance did not run (`idle-maintenance`).
    #[cfg(feature = "idle-maintenance")]
    pub const fn last_step_idle(&self) -> bool {
        self.core.idle.last_step_idle
    }

    pub async fn complete_pending_factory_reset_and_recommission(
        &mut self,
    ) -> Result<(), RouterAppError> {
        self.core
            .complete_pending_factory_reset_and_recommission()
            .await
    }

    /// Urgently clear durable network, child, and APS state, then schedule
    /// fresh distributed formation.
    pub async fn urgent_factory_reset_and_recommission(&mut self) -> Result<(), RouterAppError> {
        self.core.urgent_factory_reset_and_recommission().await
    }

    /// Explicitly request commissioning, normally from a button press.
    ///
    /// After a Leave without rejoin (or Trust Center Remove-Device) the node
    /// stays factory-new and performs no automatic network search until this
    /// is called. It also clears a running retry backoff so the next
    /// [`Self::step`] attempts immediately. Returns `false` while joined or
    /// while a factory reset is still pending.
    pub fn request_commissioning(&mut self) -> bool {
        self.core.request_commissioning()
    }

    /// Whether the node is factory-new after a Leave and waits for
    /// [`Self::request_commissioning`].
    pub const fn awaiting_commissioning_request(&self) -> bool {
        self.core.awaiting_commissioning_request()
    }

    pub async fn step(&mut self) -> Result<StepEvents, RouterAppError> {
        self.core.step().await
    }

    pub async fn step_deferred_factory_reset(&mut self) -> Result<StepEvents, RouterAppError> {
        self.core.step_deferred_factory_reset().await
    }

    pub async fn run(&mut self) -> ! {
        self.core.run().await
    }
}

#[cfg(feature = "router")]
impl<'a, M, S, P, C, St, Sv, D, O> DistributedRouterApp<'a, M, S, P, C, St, Sv, D, O, NoApsTables>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    O: RouterObserver<M, Router>,
{
    pub fn new_observed(
        node: RouterNode<'a, M, S, P, Router>,
        children: PersistentChildren<C>,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Self::new_observed_with_aps_tables(node, children, NoApsTables, policy, parts)
    }
}

#[cfg(feature = "router")]
impl<'a, M, S, P, C, St, Sv, D>
    DistributedRouterApp<'a, M, S, P, C, St, Sv, D, NoObserver, NoApsTables>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
{
    pub fn new(
        node: RouterNode<'a, M, S, P, Router>,
        children: PersistentChildren<C>,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Self::new_observed(node, children, policy, parts)
    }
}

#[cfg(feature = "router")]
impl<'a, M, S, P, C, St, Sv, D, A> DistributedRouterApp<'a, M, S, P, C, St, Sv, D, NoObserver, A>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    A: ApsTableLifecycle<M, S, P, Router>,
{
    pub fn new_with_aps_tables(
        node: RouterNode<'a, M, S, P, Router>,
        children: PersistentChildren<C>,
        aps_tables: A,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Self::new_observed_with_aps_tables(node, children, aps_tables, policy, parts)
    }
}

#[cfg(feature = "router")]
type CoordinatorCore<'a, M, S, P, C, A, St, Sv, D, O> =
    RouterCore<'a, M, S, P, Router, PersistentChildren<C>, A, CoordinatorArchetype, St, Sv, D, O>;

/// Coordinator composition frontend over the parent runtime role.
#[cfg(feature = "router")]
pub struct CoordinatorApp<'a, M, S, P, C, St, Sv, D, O = NoObserver, A = NoApsTables>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    O: RouterObserver<M, Router>,
{
    core: CoordinatorCore<'a, M, S, P, C, A, St, Sv, D, O>,
}

#[cfg(feature = "router")]
impl<'a, M, S, P, C, St, Sv, D, O, A> CoordinatorApp<'a, M, S, P, C, St, Sv, D, O, A>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    O: RouterObserver<M, Router>,
    A: ApsTableLifecycle<M, S, P, Router>,
{
    /// Construct with a statically selected non-default observer type `O`.
    pub fn new_observed_with_aps_tables(
        node: RouterNode<'a, M, S, P, Router>,
        children: PersistentChildren<C>,
        aps_tables: A,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Ok(Self {
            core: RouterCore::new(node, children, aps_tables, policy, parts)?,
        })
    }

    pub const fn node(&self) -> &RouterNode<'a, M, S, P, Router> {
        &self.core.node
    }

    pub fn node_mut(&mut self) -> &mut RouterNode<'a, M, S, P, Router> {
        &mut self.core.node
    }

    /// Attach the product-owned durable Green Power Proxy Table store.
    /// Required before [`Self::run`]/`step` when `green-power` is enabled.
    #[cfg(feature = "green-power")]
    pub fn set_green_power_store(
        &mut self,
        store: &'a mut dyn zigbee_runtime::gp_store::GpProxyStore,
    ) {
        self.core.set_gp_store(store);
    }

    pub const fn children(&self) -> &PersistentChildren<C> {
        &self.core.children
    }

    pub fn children_mut(&mut self) -> &mut PersistentChildren<C> {
        &mut self.core.children
    }

    pub const fn aps_tables(&self) -> &A {
        &self.core.aps_tables
    }

    pub fn aps_tables_mut(&mut self) -> &mut A {
        &mut self.core.aps_tables
    }

    pub fn parts(&self) -> &RouterParts<St, Sv, D> {
        &self.core.parts
    }

    pub fn parts_mut(&mut self) -> &mut RouterParts<St, Sv, D> {
        &mut self.core.parts
    }

    /// End after an error of [`Self::initialize`] or [`Self::step`]: report
    /// it, wait [`FAULT_RESET_PAUSE_US`], reset.
    pub async fn fatal(&mut self, error: RouterAppError) -> ! {
        self.core.fatal(error).await
    }

    pub async fn initialize(&mut self) -> Result<(), RouterAppError> {
        self.core.initialize().await
    }

    pub async fn initialize_deferred_factory_reset(&mut self) -> Result<(), RouterAppError> {
        self.core.initialize_deferred_factory_reset().await
    }

    pub const fn factory_reset_pending(&self) -> bool {
        self.core.factory_reset_pending()
    }

    /// Work counters for idle-cost measurements ([`MaintenanceCounters`]).
    #[cfg(feature = "idle-maintenance")]
    pub const fn maintenance_counters(&self) -> MaintenanceCounters {
        self.core.maintenance_counters()
    }

    /// The composition root changed the stack outside `step` (a host
    /// request, a provisioned key, a send): the next step runs the
    /// maintenance (`idle-maintenance`; see
    /// [`RouterPolicy::idle_maintenance_ms`]).
    #[cfg(feature = "idle-maintenance")]
    pub fn note_activity(&mut self) {
        self.core.note_activity();
    }

    /// Bound the following receive windows to `limit_us` (`None`: the
    /// policy's slice, and an idle step's window lasts until its
    /// maintenance is due), e.g. by a host link's next deadline, or by how
    /// often a host link without a wake-up must be serviced
    /// (`idle-maintenance`).
    #[cfg(feature = "idle-maintenance")]
    pub fn limit_next_wait(&mut self, limit_us: Option<u32>) {
        self.core.idle.wait_limit_us = limit_us;
    }

    /// The last step was an idle one: it only received, nothing arrived,
    /// and the maintenance did not run (`idle-maintenance`).
    #[cfg(feature = "idle-maintenance")]
    pub const fn last_step_idle(&self) -> bool {
        self.core.idle.last_step_idle
    }

    pub async fn complete_pending_factory_reset_and_recommission(
        &mut self,
    ) -> Result<(), RouterAppError> {
        self.core
            .complete_pending_factory_reset_and_recommission()
            .await
    }

    pub async fn urgent_factory_reset_and_recommission(&mut self) -> Result<(), RouterAppError> {
        self.core.urgent_factory_reset_and_recommission().await
    }

    /// Explicitly request commissioning, normally from a button press.
    ///
    /// After a Leave without rejoin (or Trust Center Remove-Device) the node
    /// stays factory-new and performs no automatic network search until this
    /// is called. It also clears a running retry backoff so the next
    /// [`Self::step`] attempts immediately. Returns `false` while joined or
    /// while a factory reset is still pending.
    pub fn request_commissioning(&mut self) -> bool {
        self.core.request_commissioning()
    }

    /// Whether the node is factory-new after a Leave and waits for
    /// [`Self::request_commissioning`].
    pub const fn awaiting_commissioning_request(&self) -> bool {
        self.core.awaiting_commissioning_request()
    }

    pub async fn step(&mut self) -> Result<StepEvents, RouterAppError> {
        self.core.step().await
    }

    pub async fn step_deferred_factory_reset(&mut self) -> Result<StepEvents, RouterAppError> {
        self.core.step_deferred_factory_reset().await
    }

    pub async fn run(&mut self) -> ! {
        self.core.run().await
    }
}

#[cfg(feature = "router")]
impl<'a, M, S, P, C, St, Sv, D, O> CoordinatorApp<'a, M, S, P, C, St, Sv, D, O, NoApsTables>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    O: RouterObserver<M, Router>,
{
    pub fn new_observed(
        node: RouterNode<'a, M, S, P, Router>,
        children: PersistentChildren<C>,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Self::new_observed_with_aps_tables(node, children, NoApsTables, policy, parts)
    }
}

#[cfg(feature = "router")]
impl<'a, M, S, P, C, St, Sv, D> CoordinatorApp<'a, M, S, P, C, St, Sv, D, NoObserver, NoApsTables>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
{
    pub fn new(
        node: RouterNode<'a, M, S, P, Router>,
        children: PersistentChildren<C>,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Self::new_observed(node, children, policy, parts)
    }
}

#[cfg(feature = "router")]
impl<'a, M, S, P, C, St, Sv, D, A> CoordinatorApp<'a, M, S, P, C, St, Sv, D, NoObserver, A>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    A: ApsTableLifecycle<M, S, P, Router>,
{
    pub fn new_with_aps_tables(
        node: RouterNode<'a, M, S, P, Router>,
        children: PersistentChildren<C>,
        aps_tables: A,
        policy: &'static RouterPolicy,
        parts: RouterParts<St, Sv, D>,
    ) -> Result<Self, RouterAppError> {
        Self::new_observed_with_aps_tables(node, children, aps_tables, policy, parts)
    }
}

// Declared last: inserting code above shifts the panic-location line numbers
// of every image built from this crate.
#[cfg(feature = "trust-center")]
impl<'a, M, S, P, C, T, St, Sv, D, O, A>
    TrustCenterCoordinatorApp<'a, M, S, P, C, T, St, Sv, D, O, A>
where
    M: ParentMacDriver,
    S: SecurityStateStore,
    P: ApplicationProfile,
    C: ChildTableStore,
    T: TrustCenterDeviceStore,
    St: StatusSink,
    Sv: Supervisor,
    D: Diagnostics,
    O: RouterObserver<M, Router>,
    A: ApsTableLifecycle<M, S, P, Router>,
{
    /// The Trust Center runtime and the coordinator device at once (for
    /// runtime calls that take the device, such as counter floors).
    pub fn trust_center_and_device_mut(
        &mut self,
    ) -> (
        &mut TrustCenterRuntime<T>,
        &mut zigbee_runtime::ZigbeeDevice<M, Router>,
    ) {
        (
            &mut self.trust_center,
            self.coordinator.node_mut().device_mut(),
        )
    }

    /// Take the newest incoming counters into the Trust Center's durable
    /// table ([`TrustCenterRuntime::keep_incoming_floors`]).
    #[cfg(feature = "ncp-capacity")]
    pub fn keep_incoming_floors(&mut self) -> Result<(), RouterAppError> {
        let node = self.coordinator.node_mut();
        if !node
            .load_security_state()?
            .is_some_and(|state| state.commissioned)
        {
            // Nothing was received since they were kept.
            return Ok(());
        }
        let (device, store) = node.device_and_security_store_mut();
        self.trust_center.keep_incoming_floors(device, store)?;
        Ok(())
    }

    /// While no network is in NV: put the Trust Center's table out of the way
    /// ([`TrustCenterRuntime::retire_database`]). NV is asked here: a caller
    /// can take a failed read for no network.
    #[cfg(feature = "ncp-capacity")]
    pub fn retire_trust_center(&mut self, aps_limit: u32) -> Result<(), RouterAppError> {
        if self
            .coordinator
            .node_mut()
            .load_security_state()?
            .is_some_and(|state| state.commissioned)
        {
            return Ok(());
        }
        self.trust_center
            .retire_database(self.coordinator.node_mut().device_mut(), aps_limit)?;
        Ok(())
    }

    /// End the network and stay without one: the next one is formed or
    /// installed by a host ([`Self::rearm_initialize`]), never by a step,
    /// also after a failure. `announce_leave`: transmit a NWK Leave first.
    ///
    /// The security record ends the network first, then the child, APS and
    /// Green Power tables are cleared. The Trust Center's durable table is
    /// erased last; with `keep_trust_center` it stays, for the caller to
    /// replace it with that of the next network
    /// ([`Self::keep_incoming_floors`] first).
    pub async fn end_network(
        &mut self,
        announce_leave: bool,
        keep_trust_center: bool,
    ) -> Result<(), RouterAppError> {
        self.keep_key_counter_limits()?;
        let core = &mut self.coordinator.core;
        core.request_reset(AfterReset::AwaitRequest, !announce_leave);
        core.after_reset = AfterReset::AwaitRequest;
        core.complete_pending_factory_reset_and_recommission()
            .await?;
        let device = self.coordinator.node_mut().device_mut();
        if keep_trust_center {
            self.trust_center.close(device);
        } else {
            self.trust_center.clear(device)?;
        }
        Ok(())
    }

    /// Before the network ends: without the shared counter of
    /// `global-aps-counter`, the counter limits of its devices are kept. A
    /// device can join the next network with the same key.
    fn keep_key_counter_limits(&mut self) -> Result<(), RouterAppError> {
        #[cfg(not(feature = "global-aps-counter"))]
        {
            let node = self.coordinator.node_mut();
            let (_, security_store) = node.device_and_security_store_mut();
            self.trust_center.retain_all_key_limits(security_store)?;
        }
        Ok(())
    }

    /// Remove a device whose replay floors are gone. Without the shared
    /// counter of `global-aps-counter` its counter limit is kept first.
    fn complete_device_revocation(&mut self, address: [u8; 8]) -> Result<(), RouterAppError> {
        #[cfg(not(feature = "global-aps-counter"))]
        {
            let node = self.coordinator.node_mut();
            let (_, security_store) = node.device_and_security_store_mut();
            self.trust_center
                .retain_removed_key_limit(security_store, &address)?;
        }
        self.trust_center.complete_pending_device_revocation(
            self.coordinator.node_mut().device_mut(),
            address,
        )?;
        Ok(())
    }

    /// Store the APS tables now instead of in the maintenance of a later
    /// step, before a host is told that they changed.
    pub fn store_aps_tables(&mut self) -> Result<(), RouterAppError> {
        let core = &mut self.coordinator.core;
        if core.aps_tables.persist_if_dirty(&mut core.node)? {
            core.parts
                .diagnostics
                .record(DiagnosticEvent::ApsTablesSaved);
        }
        Ok(())
    }

    /// Allow [`Self::initialize`] again after a completed wipe
    /// ([`Self::end_network`]) without a reboot,
    /// so a network co-processor can form or install the next network in
    /// the same session. Refused (`false`) while joined or while a reset is
    /// still pending.
    pub fn rearm_initialize(&mut self) -> bool {
        let core = &mut self.coordinator.core;
        if core.node.device().is_joined() || core.pending_factory_reset.is_some() {
            return false;
        }
        core.initialized = false;
        true
    }
}
