//! ZRHP v1 network co-processor application (spec
//! `docs/book/src/advanced/host-protocol.md`).
//!
//! * [`ncp::Ncp`] — link pump (zigbee-zrhp [`ncp::NcpLink`]) and command
//!   dispatch; never blocks, queues stack work as [`port::Op`]s.
//! * [`port::CoordinatorPort`] — what the dispatcher needs from the stack;
//!   [`tc::TcPort`] implements it over `router_app::TrustCenterCoordinatorApp`
//!   with the global APS counter and the host-passthrough indication queue.
//! * [`transport::HostTransport`] — the non-blocking byte stream the
//!   product provides (ESP32-H2: USB-Serial-JTAG or UART with DMA receive;
//!   an in-memory pipe when the host runs in the same firmware).
//! * [`setup`] — the Trust Center coordinator composed in caller-owned
//!   storage from the product's MAC and stores ([`setup::CoordinatorParts`]).
//! * [`serve`] — the NCP loop ([`serve::NcpLoop`]) with platform hooks
//!   ([`serve::NcpHooks`]) and the clock ([`serve::NcpClock`]).
//! * [`status`] — the NCP status for an indicator ([`status::NcpStatus`]:
//!   host session, network, permit join; radio activity), opted into
//!   through [`serve::NcpHooks`].
//! * [`log_ring::LogRing`] — UTF-8 records for the LOG endpoint.
//! * [`child_poll`] — `EVT_CHILD_POLL` rate limiting (per child and
//!   globally).
//! * [`concentrator`] — the many-to-one concentrator setting (config
//!   `concentrator`, `NWK_CONCENTRATOR`).
//! * [`gp`] — the GREEN POWER group over the runtime's GP combo (sink mode
//!   switch, Sink/Proxy Table access, `EVT_GP_*`); [`gp_remote`] — remote
//!   GP provisioning of other sinks and proxies (`EVT_GP_REMOTE_*`).
//!
//! Validation: host-tested against the zigbee-zrhp host link over an
//! in-memory pipe with a mock MAC (`tests/`). Nothing here has run on
//! hardware.

#![cfg_attr(not(test), no_std)]

/// Await `future` through a `dyn Future`, so that its poll runs in its own
/// frame instead of being merged into the caller's (the root future's poll
/// frame is on every stack chain of the NCP loop).
macro_rules! await_out_of_line {
    ($future:expr) => {{
        let future = core::pin::pin!($future);
        let future: core::pin::Pin<&mut dyn core::future::Future<Output = _>> = future;
        future.await
    }};
}

pub mod backup;
pub mod boot;
pub mod child_poll;
pub mod concentrator;
pub mod diag;
pub mod firmware;
pub mod gp;
pub mod gp_remote;
pub mod log_ring;
pub mod ncp;
pub mod platform;
pub mod port;
pub mod radio;
pub mod retry;
pub mod route_record;
pub mod serve;
pub mod setup;
pub mod stack_health;
pub mod status;
pub mod tables;
pub mod tc;
pub mod transport;

pub use log_ring::{LogRing, RingLogger};
pub use ncp::{Ncp, NcpIdentity, PlatformRequest};
pub use platform::{NcpPlatform, NoPlatform};
pub use port::CoordinatorPort;
pub use serve::{NcpClock, NcpHooks, NcpLoop};
pub use status::NcpStatus;
pub use transport::HostTransport;
/// The host transport's wake-up of an idle receive wait: a platform's
/// transport calls [`host_wake::signal`] when host bytes arrive (UART
/// receive interrupt, an in-process pipe's bell); [`NcpLoop`] does the rest.
pub use zigbee_runtime::host_wake;
