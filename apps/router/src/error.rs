//! Router application errors.

use zigbee_mac::MacError;
use zigbee_nwk::DeviceType;
use zigbee_runtime::aps_table_store::ApsTableStoreError;
use zigbee_runtime::binding_persistence::BindingPersistenceError;
use zigbee_runtime::child_store::ChildStoreError;
use zigbee_runtime::event_loop::StartError;
use zigbee_runtime::node::NodeError;
use zigbee_runtime::security_store::SecurityStoreError;
#[cfg(feature = "trust-center")]
use zigbee_runtime::trust_center_runtime::TrustCenterRuntimeError;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RouterAppError {
    InvalidPolicy,
    /// An always-on lifecycle was given a sleepy or receiver-off device.
    NotAlwaysOnDevice,
    /// The selected APS-table lifecycle requires receiving application link
    /// keys, but this product did not select that optional capability.
    ApplicationLinkKeyInstallationUnavailable,
    WrongDeviceType {
        expected: DeviceType,
        actual: DeviceType,
    },
    AlreadyInitialized,
    NotInitialized,
    /// `prepare_restart` while a factory reset has yet to be carried out: a
    /// restart would lose it.
    #[cfg(feature = "ota")]
    FactoryResetPending,
    InvalidRunAgainDelay {
        delay_ms: u32,
    },
    Start(StartError),
    Node(NodeError),
    Security(SecurityStoreError),
    ApsTables(ApsTableStoreError),
    Binding(BindingPersistenceError),
    ChildStore(ChildStoreError),
    /// Green Power Proxy Table persistence failed.
    #[cfg(feature = "green-power")]
    GreenPower(zigbee_runtime::gp_store::GpStoreError),
    /// `green-power` is enabled but the product gave no Proxy Table store;
    /// GP 1.1 requires the Proxy Table to survive a reboot.
    #[cfg(feature = "green-power")]
    GreenPowerStoreMissing,
    #[cfg(feature = "trust-center")]
    TrustCenter(TrustCenterRuntimeError),
    Mac(MacError),
}

impl From<NodeError> for RouterAppError {
    fn from(error: NodeError) -> Self {
        Self::Node(error)
    }
}

#[cfg(feature = "green-power")]
impl From<zigbee_runtime::gp_store::GpStoreError> for RouterAppError {
    fn from(error: zigbee_runtime::gp_store::GpStoreError) -> Self {
        Self::GreenPower(error)
    }
}

impl From<SecurityStoreError> for RouterAppError {
    fn from(error: SecurityStoreError) -> Self {
        Self::Security(error)
    }
}

impl From<ChildStoreError> for RouterAppError {
    fn from(error: ChildStoreError) -> Self {
        Self::ChildStore(error)
    }
}

impl From<ApsTableStoreError> for RouterAppError {
    fn from(error: ApsTableStoreError) -> Self {
        Self::ApsTables(error)
    }
}

impl From<BindingPersistenceError> for RouterAppError {
    fn from(error: BindingPersistenceError) -> Self {
        Self::Binding(error)
    }
}

impl From<MacError> for RouterAppError {
    fn from(error: MacError) -> Self {
        Self::Mac(error)
    }
}

#[cfg(feature = "trust-center")]
impl From<TrustCenterRuntimeError> for RouterAppError {
    fn from(error: TrustCenterRuntimeError) -> Self {
        Self::TrustCenter(error)
    }
}
