//! `ZigbeeDevice` behaviour, split by responsibility.
//!
//! [`ZigbeeDevice`](crate::ZigbeeDevice), its state types and the
//! role-independent constants stay in the crate root. Each submodule adds the
//! `impl ZigbeeDevice` items of one concern; methods shared between concerns
//! are `pub(crate)`, the public API is unchanged. Every submodule starts with
//! `use crate::*;`, so names resolve exactly as they did in the crate root.
//!
//! | Module | Concern |
//! |---|---|
//! | `startup` | steering, formation, store-backed start/resume, network restore |
//! | `rejoin` | secured and Trust Center rejoin, fallback policy, retry schedule |
//! | `leave` | leave and factory reset of the live stack state |
//! | `receive` | MAC intake and per-frame NWK -> APS -> ZDO/ZCL processing |
//! | `store_loop` | the `SecurityStateStore`-backed receive/tick/action loop |
//! | `security_state` | durable credentials, replay floors, store-backed reset |
//! | `aps_tables` | binding/group table persistence |
//! | `legacy_nv` | deprecated `save_state`/`restore_state` (`legacy-nv`) |
//! | `parent` | router/coordinator parent role and the child table |
//! | `end_device` | End Device Timeout client and parent keepalive |
//! | `zcl` | local clusters, Identify, application ZCL and reports |
//! | `accessors` | identity, parameters, diagnostics and layer handles |
//!
//! The protocol event loop (`tick`, polling, reporting cadence) stays in
//! [`event_loop`](crate::event_loop).

mod accessors;
mod aps_tables;
mod end_device;
mod leave;
#[cfg(feature = "legacy-nv")]
mod legacy_nv;
mod parent;
mod receive;
mod rejoin;
mod security_state;
mod startup;
mod store_loop;
mod zcl;
