//! `ZigbeeDevice` behaviour, split by responsibility.
//!
//! [`ZigbeeDevice`](crate::ZigbeeDevice), its state types and the
//! role-independent constants stay in the crate root. Each submodule adds the
//! `impl ZigbeeDevice` items of one concern; methods shared between concerns
//! are `pub(crate)`, the public API is unchanged.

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
