//! The ESP-IDF v6.1.1 C API used by this crate, declared by hand.
//!
//! Every declaration mirrors the ESP-IDF v6.1.1 header named next to it
//! (paths relative to `components/`). The crate deliberately does not depend
//! on `esp-idf-sys`: the ESP-IDF application that links it (the zigbee-rs-hub
//! S31 image) provides the symbols, and zigbee-rs CI never builds ESP-IDF.
//!
//! ABI notes (RISC-V ILP32, the only ESP-IDF targets with an 802.15.4
//! radio):
//!
//! - C enums are `int`-sized (ESP-IDF does not build with `-fshort-enums`);
//!   they are passed as `u32` here, with the enumerator values as constants,
//!   so a value outside the enum can never become an invalid Rust enum.
//! - C `bool` is Rust `bool`; `esp_err_t` is `int` (`esp_common/include/esp_err.h:19`).
//! - Structs passed by value (`esp_ieee802154_event_cb_list_t`) are
//!   `#[repr(C)]`; Rust passes them exactly as the C ABI does.
//!
//! Under `cfg(test)` the symbols come from `crate::fake`, `#[no_mangle]`
//! host fakes whose signatures are checked against these declarations at
//! compile time.

#![allow(dead_code)]

use core::ffi::{c_char, c_int, c_uint, c_void};

/// `esp_err_t` (`esp_common/include/esp_err.h:19`).
pub type EspErr = c_int;
/// `ESP_OK` (`esp_err.h:22`).
pub const ESP_OK: EspErr = 0;
/// `ESP_FAIL` (`esp_err.h:23`).
pub const ESP_FAIL: EspErr = -1;
/// `ESP_ERR_INVALID_STATE` (`esp_err.h:27`).
pub const ESP_ERR_INVALID_STATE: EspErr = 0x103;

// ── ieee802154/include/esp_ieee802154_types.h ──────────────────────────

/// `esp_ieee802154_tx_error_t` (`esp_ieee802154_types.h:33-41`).
pub type TxError = c_uint;
pub const TX_ERR_NONE: TxError = 0;
pub const TX_ERR_CCA_BUSY: TxError = 1;
pub const TX_ERR_ABORT: TxError = 2;
pub const TX_ERR_NO_ACK: TxError = 3;
pub const TX_ERR_INVALID_ACK: TxError = 4;
pub const TX_ERR_COEXIST: TxError = 5;
pub const TX_ERR_SECURITY: TxError = 6;

/// `esp_ieee802154_pending_mode_t` (`esp_ieee802154_types.h:56-61`).
pub type PendingMode = c_uint;
/// `ESP_IEEE802154_AUTO_PENDING_DISABLE`: Frame Pending is always 1 in the
/// ACK to a Data Request (the driver's power-on default).
pub const AUTO_PENDING_DISABLE: PendingMode = 0;
/// `ESP_IEEE802154_AUTO_PENDING_ENABLE`: Frame Pending is 1 in the ACK to a
/// Data Request whose source address is in the source-match table.
pub const AUTO_PENDING_ENABLE: PendingMode = 1;

/// `esp_ieee802154_frame_info_t` (`esp_ieee802154_types.h:78-86`).
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct FrameInfo {
    /// The frame was acknowledged with Frame Pending set.
    pub pending: bool,
    /// The frame needs to be processed by the upper layer (driver-owned).
    pub process: bool,
    pub channel: u8,
    /// RSSI in dBm, ESP-IDF's `IEEE802154_RSSI_COMPENSATION_VALUE` included.
    pub rssi: i8,
    pub lqi: u8,
    /// `esp_timer_get_time()` when the SFD was received.
    pub timestamp: u64,
    /// `esp_ieee802154_multipan_index_t` (`esp_ieee802154_types.h:66-72`).
    pub mpf_index: c_uint,
}

const _: () = assert!(core::mem::size_of::<FrameInfo>() == 24);
const _: () = assert!(core::mem::offset_of!(FrameInfo, timestamp) == 8);
const _: () = assert!(core::mem::offset_of!(FrameInfo, mpf_index) == 16);

/// `esp_ieee802154_receive_done_cb_t` (`esp_ieee802154_types.h:101`).
pub type ReceiveDoneCb = unsafe extern "C" fn(data: *mut u8, frame_info: *mut FrameInfo);
/// `esp_ieee802154_receive_sfd_done_cb_t` (`esp_ieee802154_types.h:107`).
pub type ReceiveSfdDoneCb = unsafe extern "C" fn();
/// `esp_ieee802154_transmit_done_cb_t` (`esp_ieee802154_types.h:113`).
pub type TransmitDoneCb =
    unsafe extern "C" fn(frame: *const u8, ack: *const u8, ack_frame_info: *mut FrameInfo);
/// `esp_ieee802154_transmit_failed_cb_t` (`esp_ieee802154_types.h:119`).
pub type TransmitFailedCb = unsafe extern "C" fn(frame: *const u8, error: TxError);
/// `esp_ieee802154_transmit_sfd_done_cb_t` (`esp_ieee802154_types.h:125`).
pub type TransmitSfdDoneCb = unsafe extern "C" fn(frame: *mut u8);
/// `esp_ieee802154_energy_detect_done_cb_t` (`esp_ieee802154_types.h:131`).
pub type EnergyDetectDoneCb = unsafe extern "C" fn(power: i8);
/// `esp_ieee802154_enh_ack_generator_cb_t` (`esp_ieee802154_types.h:137`).
pub type EnhAckGeneratorCb = unsafe extern "C" fn(
    frame: *mut u8,
    frame_info: *mut FrameInfo,
    enhack_frame: *mut u8,
) -> EspErr;

/// `esp_ieee802154_event_cb_list_t` (`esp_ieee802154_types.h:145-153`).
/// A `None` entry makes the driver call its weak default instead.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct EventCallbacks {
    pub rx_done_cb: Option<ReceiveDoneCb>,
    pub rx_sfd_done_cb: Option<ReceiveSfdDoneCb>,
    pub tx_done_cb: Option<TransmitDoneCb>,
    pub tx_failed_cb: Option<TransmitFailedCb>,
    pub tx_sfd_done_cb: Option<TransmitSfdDoneCb>,
    pub ed_done_cb: Option<EnergyDetectDoneCb>,
    pub enh_ack_generator_cb: Option<EnhAckGeneratorCb>,
}

const _: () =
    assert!(core::mem::size_of::<EventCallbacks>() == 7 * core::mem::size_of::<*const c_void>());

// ── mbedtls/port/include/aes/esp_aes.h ─────────────────────────────────

/// `esp_aes_context` (`mbedtls/port/include/aes/esp_aes.h:42-46`).
#[repr(C)]
pub struct EspAesContext {
    pub key_bytes: u8,
    /// `volatile` in C; only ESP-IDF reads or writes it.
    pub key_in_hardware: u8,
    pub key: [u8; 32],
}

const _: () = assert!(core::mem::size_of::<EspAesContext>() == 34);

impl EspAesContext {
    pub const ZEROED: Self = Self {
        key_bytes: 0,
        key_in_hardware: 0,
        key: [0; 32],
    };
}

/// `ESP_AES_ENCRYPT` (`esp_hal_security/include/hal/aes_types.h:13`).
pub const ESP_AES_ENCRYPT: c_int = 1;

// ── esp_timer/include/esp_timer.h ──────────────────────────────────────

/// `esp_timer_handle_t` (`esp_timer.h:49`), an opaque pointer.
pub type EspTimerHandle = *mut c_void;
/// `esp_timer_cb_t` (`esp_timer.h:55`).
pub type EspTimerCb = unsafe extern "C" fn(arg: *mut c_void);
/// `esp_timer_dispatch_t` (`esp_timer.h:60-66`): `ESP_TIMER_TASK`.
pub const ESP_TIMER_TASK: c_uint = 0;

/// `esp_timer_create_args_t` (`esp_timer.h:71-79`).
#[repr(C)]
pub struct EspTimerCreateArgs {
    pub callback: Option<EspTimerCb>,
    pub arg: *mut c_void,
    pub dispatch_method: c_uint,
    pub name: *const c_char,
    pub skip_unhandled_events: bool,
}

// ── esp_hw_support/include/esp_mac.h ───────────────────────────────────

/// `ESP_MAC_IEEE802154` of `esp_mac_type_t` (`esp_mac.h:21-31`, fifth
/// enumerator): the 8-byte EUI-64, most significant octet first.
pub const ESP_MAC_IEEE802154: c_uint = 4;

unsafe extern "C" {
    // ── ieee802154/include/esp_ieee802154.h ────────────────────────────
    /// `esp_ieee802154.h:31`.
    pub fn esp_ieee802154_enable() -> EspErr;
    /// `esp_ieee802154.h:40`.
    pub fn esp_ieee802154_disable() -> EspErr;
    /// `esp_ieee802154.h:67`. The driver `assert`s 11..=26.
    pub fn esp_ieee802154_set_channel(channel: u8) -> EspErr;
    /// `esp_ieee802154.h:86`.
    pub fn esp_ieee802154_set_txpower(power: i8) -> EspErr;
    /// `esp_ieee802154.h:153`. Also sets auto-ACK RX/TX and Enh-ACK TX to
    /// `!enable` (`esp_ieee802154.c:110-117`).
    pub fn esp_ieee802154_set_promiscuous(enable: bool) -> EspErr;
    /// `esp_ieee802154.h:171`.
    pub fn esp_ieee802154_sleep() -> EspErr;
    /// `esp_ieee802154.h:184`.
    pub fn esp_ieee802154_receive() -> EspErr;
    /// `esp_ieee802154.h:206`. `frame` is `[PHR, MHR.., payload.., FCS(2)]`
    /// and must stay valid until TX done/failed: the radio DMA reads it.
    pub fn esp_ieee802154_transmit(frame: *const u8, cca: bool) -> EspErr;
    /// `esp_ieee802154.h:244`.
    pub fn esp_ieee802154_set_panid(panid: u16) -> EspErr;
    /// `esp_ieee802154.h:263`.
    pub fn esp_ieee802154_set_short_address(short_address: u16) -> EspErr;
    /// `esp_ieee802154.h:287`. Eight octets in over-the-air (least
    /// significant first) order: `ieee802154_ll_set_multipan_ext_addr`
    /// packs `ext_addr[0]` into the low byte of the first register.
    pub fn esp_ieee802154_set_extended_address(ext_addr: *const u8) -> EspErr;
    /// `esp_ieee802154.h:308`.
    pub fn esp_ieee802154_set_coordinator(enable: bool) -> EspErr;
    /// `esp_ieee802154.h:327`.
    pub fn esp_ieee802154_set_pending_mode(pending_mode: PendingMode) -> EspErr;
    /// `esp_ieee802154.h:341`. `addr` in over-the-air order (the driver
    /// `memcmp`s it against the received source address field).
    pub fn esp_ieee802154_add_pending_addr(addr: *const u8, is_short: bool) -> EspErr;
    /// `esp_ieee802154.h:355`.
    pub fn esp_ieee802154_clear_pending_addr(addr: *const u8, is_short: bool) -> EspErr;
    /// `esp_ieee802154.h:367`.
    pub fn esp_ieee802154_reset_pending_table(is_short: bool) -> EspErr;
    /// `esp_ieee802154.h:419`.
    pub fn esp_ieee802154_set_rx_when_idle(enable: bool) -> EspErr;
    /// `esp_ieee802154.h:440`. `duration` in symbols (16 µs); the driver
    /// writes it to a 16-bit register field (`ieee802154_ll_set_ed_duration`).
    pub fn esp_ieee802154_energy_detect(duration: u32) -> EspErr;
    /// `esp_ieee802154.h:453`.
    pub fn esp_ieee802154_receive_handle_done(frame: *const u8) -> EspErr;
    /// `esp_ieee802154.h:675`. Only while the radio is disabled.
    pub fn esp_ieee802154_event_callback_list_register(cb_list: EventCallbacks) -> EspErr;
    /// `esp_ieee802154.h:688`. Only while the radio is disabled.
    pub fn esp_ieee802154_event_callback_list_unregister() -> EspErr;

    // ── libbtbb (the PHY library ESP-IDF links) ────────────────────────
    /// `const int8_t *bt_bb_get_tx_pwr_table(uint8_t *length)`, declared by
    /// ESP-IDF's own driver (`ieee802154/driver/esp_ieee802154_pib.c:17`):
    /// the TX power (dBm) of each register index, ascending.
    pub fn bt_bb_get_tx_pwr_table(length: *mut u8) -> *const i8;

    // ── mbedtls/port/include/aes/esp_aes.h ─────────────────────────────
    /// `esp_aes.h:88`.
    pub fn esp_aes_init(ctx: *mut EspAesContext);
    /// `esp_aes.h:95`.
    pub fn esp_aes_free(ctx: *mut EspAesContext);
    /// `esp_aes.h:123`.
    pub fn esp_aes_setkey(ctx: *mut EspAesContext, key: *const u8, keybits: c_uint) -> c_int;
    /// `esp_aes.h:135`. Takes and releases the AES hardware lock itself.
    pub fn esp_aes_crypt_ecb(
        ctx: *mut EspAesContext,
        mode: c_int,
        input: *const u8,
        output: *mut u8,
    ) -> c_int;

    // ── esp_hw_support/include/esp_random.h ────────────────────────────
    /// `esp_random.h:32`.
    pub fn esp_random() -> u32;
    /// `esp_random.h:43`.
    pub fn esp_fill_random(buf: *mut c_void, len: usize);

    // ── esp_hw_support/include/esp_mac.h ───────────────────────────────
    /// `esp_mac.h:131`.
    pub fn esp_read_mac(mac: *mut u8, mac_type: c_uint) -> EspErr;

    // ── esp_timer/include/esp_timer.h ──────────────────────────────────
    /// `esp_timer.h:325`.
    pub fn esp_timer_get_time() -> i64;
    /// `esp_timer.h:143`.
    pub fn esp_timer_create(
        create_args: *const EspTimerCreateArgs,
        out_handle: *mut EspTimerHandle,
    ) -> EspErr;
    /// `esp_timer.h:158`.
    pub fn esp_timer_start_once(timer: EspTimerHandle, timeout_us: u64) -> EspErr;
    /// `esp_timer.h:263`.
    pub fn esp_timer_stop(timer: EspTimerHandle) -> EspErr;
}
