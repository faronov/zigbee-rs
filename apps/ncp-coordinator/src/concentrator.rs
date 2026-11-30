//! The many-to-one concentrator setting (spec 7.1 config `concentrator`,
//! `0x000D`; 7.2 `NWK_CONCENTRATOR`).
//!
//! Both carry `u8 mode (0 off, 1 low-RAM, 2 high-RAM), u16 min_s, u16 max_s,
//! u8 radius` and set the same volatile [`ConcentratorSetting`] of the port;
//! the config also takes a 1-byte mode that keeps the intervals and radius
//! (a host that only turns the concentrator off). The NWK layer owns the
//! behaviour: MTORRs, Route Records and source routing (zigbee-nwk
//! `NwkLayer::configure_concentrator`).
//!
//! Own frames: these handlers run beside the dispatcher's deepest stack
//! chain and must not grow it.

use zigbee_zrhp::msg::network::NwkConcentrator;
use zigbee_zrhp::msg::{RawMessage, ids};
use zigbee_zrhp::queue::EndpointQueues;
use zigbee_zrhp::types::{Endpoint, Status};

use crate::ncp::{QUEUE_BYTES, op_status};
use crate::port::{ConcentratorSetting, CoordinatorPort};

/// `SYS_SET_CONFIG` of config `concentrator`.
#[inline(never)]
pub fn set_config<C: CoordinatorPort>(port: &mut C, value: &[u8]) -> Status {
    let Some(current) = port.concentrator() else {
        return Status::UnsupportedCommand;
    };
    match current.decode(value) {
        Some(setting) if setting.is_valid() => op_status(port.set_concentrator(setting)),
        _ => Status::InvalidParameter,
    }
}

/// `SYS_GET_CONFIG` value of config `concentrator`; `None` without the
/// `CONCENTRATOR` capability.
pub fn config_value<C: CoordinatorPort>(port: &C) -> Option<[u8; ConcentratorSetting::LEN]> {
    port.concentrator().map(|setting| setting.encode())
}

pub fn is_concentrator_request(id: u16) -> bool {
    id == ids::NWK_CONCENTRATOR
}

/// `NWK_CONCENTRATOR`: the same setting as the config, with or without a
/// network.
#[inline(never)]
pub fn dispatch_concentrator<C: CoordinatorPort>(
    queues: &mut EndpointQueues<QUEUE_BYTES>,
    endpoint: Endpoint,
    message: &RawMessage<'_>,
    port: &mut C,
) {
    let status = match message.decode::<NwkConcentrator>() {
        Err(_) => Status::InvalidParameter,
        Ok(_) if port.concentrator().is_none() => Status::UnsupportedCommand,
        Ok(request) => {
            let setting = ConcentratorSetting {
                mode: request.mode,
                min_s: request.min_s,
                max_s: request.max_s,
                radius: request.radius,
            };
            if setting.is_valid() {
                op_status(port.set_concentrator(setting))
            } else {
                Status::InvalidParameter
            }
        }
    };
    let (id, tid) = (message.header.msg_id, message.header.tid);
    let _ = queues
        .queue(endpoint)
        .push_with(|w| w.response_status(id, tid, status));
}
