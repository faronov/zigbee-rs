//! `ZigbeeDevice` behaviour, split by responsibility.
//!
//! [`ZigbeeDevice`](crate::ZigbeeDevice), its state types and the
//! role-independent constants stay in the crate root. Each submodule adds the
//! `impl ZigbeeDevice` items of one concern; methods shared between concerns
//! are `pub(crate)`, the public API is unchanged.

mod accessors;
mod leave;
mod receive;
mod rejoin;
mod startup;
mod zcl;
