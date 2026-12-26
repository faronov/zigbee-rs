//! FIRMWARE group (`0x08xx`, endpoint BULK), spec 7.9: NCP firmware update
//! into the inactive A/B slot, trial boot, host confirmation.
//!
//! The NCP only routes the commands; the product's [`NcpPlatform`] owns the
//! slot, the image checks, the signature policy and `otadata`. Rollback is
//! the H2's own (decision N6, amended 2026-11-18): an image activated with
//! `FW_ACTIVATE` boots once as a trial; without `FW_CONFIRM` (window
//! expired, crash, any reset) the bootloader returns to the previous slot.
//!
//! A product may verify (`FW_FINISH`) and activate (`FW_ACTIVATE`) in
//! bounded steps ([`platform::FwProgress::Working`]): the request is then
//! answered by [`poll_fw`] when the last step completed, and the NCP keeps
//! servicing its host link (acknowledgements, keepalives, other requests)
//! meanwhile instead of falling silent for the whole image.

use zigbee_zrhp::codec::List;
use zigbee_zrhp::msg::firmware::{
    FwActivate, FwBegin, FwBeginRsp, FwFinishRsp, FwGetSlotsRsp, FwSlot, FwWrite, FwWriteRsp,
};
use zigbee_zrhp::msg::{RawMessage, ids};
use zigbee_zrhp::queue::EndpointQueues;
use zigbee_zrhp::types::{Endpoint, Status};

use crate::ncp::QUEUE_BYTES;
use crate::platform::{self, FwDone, FwProgress, FwStep, NcpPlatform, PlatformError};
use crate::port::{CoordinatorPort, NetworkState};

/// Largest `FW_WRITE` data the NCP announces: a power of two that fits
/// one message with its `u32 offset` (`MAX_MESSAGE_PAYLOAD` = 633 B).
pub const MAX_WRITE_DATA: u16 = 512;
const _: () = assert!(MAX_WRITE_DATA as usize + 4 <= zigbee_zrhp::msg::MAX_MESSAGE_PAYLOAD);

/// Whether `id` belongs to the FIRMWARE group.
pub(crate) const fn is_fw_request(id: u16) -> bool {
    matches!(
        id,
        ids::FW_BEGIN
            | ids::FW_WRITE
            | ids::FW_FINISH
            | ids::FW_ACTIVATE
            | ids::FW_CONFIRM
            | ids::FW_ABORT
            | ids::FW_GET_SLOTS
    )
}

pub(crate) fn status_of(error: PlatformError) -> Status {
    match error {
        PlatformError::Unsupported => Status::UnsupportedCommand,
        PlatformError::InvalidState => Status::InvalidState,
        PlatformError::InvalidParameter => Status::InvalidParameter,
        PlatformError::TooLarge => Status::TooLarge,
        PlatformError::Conflict => Status::Conflict,
        PlatformError::Storage => Status::StorageError,
        PlatformError::AccessDenied => Status::AccessDenied,
        PlatformError::VerifyFailed => Status::SecurityError,
        PlatformError::Hardware => Status::Failure,
    }
}

/// A `FW_FINISH` or `FW_ACTIVATE` the product carries out in steps: its
/// answer goes out when [`poll_fw`] sees the last one.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct FwWait {
    msg_id: u16,
    tid: u16,
    /// `FW_ACTIVATE.delay_ms`.
    delay_ms: u16,
    /// The request is of the current host session (a new session drops
    /// owed answers; the work goes on).
    answer: bool,
}

impl FwWait {
    /// The host session of the request ended: no answer goes out.
    pub(crate) fn orphan(&mut self) {
        self.answer = false;
    }
}

/// The next step of a `FW_FINISH`/`FW_ACTIVATE` under way, once per pass;
/// its answer when it completed (a successful activation schedules the
/// reboot).
pub(crate) fn poll_fw<P: NcpPlatform>(
    queues: &mut EndpointQueues<QUEUE_BYTES>,
    platform: &mut P,
    wait: &mut Option<FwWait>,
    pending_reset: &mut Option<(u8, u64)>,
    now_us: u64,
) {
    let Some(w) = *wait else { return };
    let done = match platform.fw_step() {
        FwStep::Working => return,
        FwStep::Done(done) => done,
        FwStep::Idle => {
            // Nothing runs any more (it failed, or the product dropped it):
            // the owed answer is a refusal, and the loop stops polling.
            *wait = None;
            if w.answer {
                let _ = queues
                    .queue(Endpoint::Bulk)
                    .push_with(|q| q.response_status(w.msg_id, w.tid, Status::InvalidState));
            }
            return;
        }
    };
    *wait = None;
    if let FwDone::Activate(Ok(())) = done {
        *pending_reset = Some((0, now_us + u64::from(w.delay_ms) * 1000));
    }
    if !w.answer {
        return;
    }
    match done {
        FwDone::Finish(Ok(verify_result)) => {
            let _ = queues.response(w.tid, Status::Success, Some(&FwFinishRsp { verify_result }));
        }
        FwDone::Activate(Ok(())) => {
            let _ = queues
                .queue(Endpoint::Bulk)
                .push_with(|q| q.response_status(w.msg_id, w.tid, Status::Success));
        }
        FwDone::Finish(Err(error)) | FwDone::Activate(Err(error)) => {
            let _ = queues
                .queue(Endpoint::Bulk)
                .push_with(|q| q.response_status(w.msg_id, w.tid, status_of(error)));
        }
    }
}

/// The request a verification or activation owed an answer to is refused
/// (`INVALID_STATE`), unless it belongs to an earlier host session; the
/// wait ends.
fn refuse_waiting(queues: &mut EndpointQueues<QUEUE_BYTES>, wait: &mut Option<FwWait>) {
    if let Some(w) = wait.take().filter(|w| w.answer) {
        let _ = queues
            .queue(Endpoint::Bulk)
            .push_with(|q| q.response_status(w.msg_id, w.tid, Status::InvalidState));
    }
}

/// Handle one FIRMWARE request. `FW_ACTIVATE` schedules the reboot into
/// the trial image through `pending_reset` (mode 0 after `delay_ms`); a
/// `FW_FINISH`/`FW_ACTIVATE` the product carries out in steps leaves its
/// answer to [`poll_fw`] (`wait`; a retried request takes it over).
/// `transfer_us`: when the host last went on with the open transaction.
#[allow(clippy::too_many_arguments)]
// Own frame: its buffers stay out of the root future's poll frame.
#[inline(never)]
pub(crate) fn dispatch_fw<P: NcpPlatform, C: CoordinatorPort>(
    queues: &mut EndpointQueues<QUEUE_BYTES>,
    endpoint: Endpoint,
    message: &RawMessage<'_>,
    platform: &mut P,
    port: &C,
    pending_reset: &mut Option<(u8, u64)>,
    wait: &mut Option<FwWait>,
    transfer_us: &mut Option<u64>,
    now_us: u64,
) {
    let id = message.header.msg_id;
    let tid = message.header.tid;
    let status = |queues: &mut EndpointQueues<QUEUE_BYTES>, status: Status| {
        let _ = queues
            .queue(endpoint)
            .push_with(|w| w.response_status(id, tid, status));
    };
    if !platform.fw_supported() {
        status(queues, Status::UnsupportedCommand);
        return;
    }
    macro_rules! decode {
        ($ty:ty) => {
            match message.decode::<$ty>() {
                Ok(value) => value,
                Err(_) => {
                    status(queues, Status::InvalidParameter);
                    return;
                }
            }
        };
    }
    match id {
        ids::FW_BEGIN => {
            let request = decode!(FwBegin);
            let image = platform::FwImage {
                image_size: request.image_size,
                format: request.format,
                sha256: request.sha256,
                version: request.version,
                flags: request.flags,
            };
            match platform.fw_begin(&image) {
                Ok(begin) => {
                    // A new transaction: a verification or activation that
                    // was under way ended with it; its request is refused.
                    refuse_waiting(queues, wait);
                    *transfer_us = Some(now_us);
                    let response = FwBeginRsp {
                        // A FW_WRITE (u32 offset + data) must fit one frame.
                        max_chunk: begin.max_chunk.min(MAX_WRITE_DATA),
                        slot: begin.slot,
                    };
                    let _ = queues.response(tid, Status::Success, Some(&response));
                }
                Err(error) => status(queues, status_of(error)),
            }
        }
        ids::FW_WRITE => {
            let request = decode!(FwWrite);
            match platform.fw_write(request.offset, request.data.0) {
                Ok(next_offset) => {
                    *transfer_us = Some(now_us);
                    let _ =
                        queues.response(tid, Status::Success, Some(&FwWriteRsp { next_offset }));
                }
                Err(error) => status(queues, status_of(error)),
            }
        }
        ids::FW_FINISH => match platform.fw_finish() {
            Ok(FwProgress::Done(verify_result)) => {
                let _ = queues.response(tid, Status::Success, Some(&FwFinishRsp { verify_result }));
            }
            Ok(FwProgress::Working) => {
                *wait = Some(FwWait {
                    msg_id: id,
                    tid,
                    delay_ms: 0,
                    answer: true,
                })
            }
            Err(error) => status(queues, status_of(error)),
        },
        ids::FW_ACTIVATE => {
            let request = decode!(FwActivate);
            match platform.fw_activate() {
                Ok(FwProgress::Done(())) => {
                    status(queues, Status::Success);
                    *pending_reset = Some((0, now_us + u64::from(request.delay_ms) * 1000));
                }
                Ok(FwProgress::Working) => {
                    *wait = Some(FwWait {
                        msg_id: id,
                        tid,
                        delay_ms: request.delay_ms,
                        answer: true,
                    })
                }
                Err(error) => status(queues, status_of(error)),
            }
        }
        ids::FW_CONFIRM => {
            // The trial image proves itself by resuming the network first
            // (spec 7.9); an NCP without a network may confirm right away.
            if port.state() == NetworkState::FormedDown {
                status(queues, Status::InvalidState);
                return;
            }
            match platform.fw_confirm() {
                Ok(()) => status(queues, Status::Success),
                Err(error) => status(queues, status_of(error)),
            }
        }
        ids::FW_ABORT => match platform.fw_abort() {
            Ok(()) => {
                // A verification or activation under way stops: its
                // request is answered as refused.
                refuse_waiting(queues, wait);
                *transfer_us = None;
                status(queues, Status::Success)
            }
            Err(error) => status(queues, status_of(error)),
        },
        ids::FW_GET_SLOTS => {
            let mut slots = [platform::FwSlot {
                slot: 0,
                state: 0,
                version: 0,
                sha256: [0; 32],
            }; 2];
            match platform.fw_slots(&mut slots) {
                Ok(count) => {
                    let out: [FwSlot; 2] = core::array::from_fn(|index| FwSlot {
                        slot: slots[index].slot,
                        state: slots[index].state,
                        version: slots[index].version,
                        sha256: slots[index].sha256,
                    });
                    let response = FwGetSlotsRsp {
                        slots: List::new(&out[..count.min(2)]),
                    };
                    let _ = queues.response(tid, Status::Success, Some(&response));
                }
                Err(error) => status(queues, status_of(error)),
            }
        }
        _ => status(queues, Status::UnsupportedCommand),
    }
}
