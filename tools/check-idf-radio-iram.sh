#!/usr/bin/env bash
# esp-idf-radio: the ESP-IDF 802.15.4 driver callbacks must stay in IRAM and
# touch only internal-RAM data. Build the crate for the ESP32-S31 target and
# check its object code:
#   - every callback is in its own `.iram1.zrs_idf_*` section;
#   - `SHARED` and `TX_FRAME` are in `.dram1.zrs_idf_*` sections;
#   - the callbacks reference nothing but those statics,
#     `esp_ieee802154_receive_handle_done` and `esp_timer_start_once` (the
#     wake-up of a parked PHY future; ESP-IDF places it in IRAM with the
#     default CONFIG_ESP_TIMER_IN_IRAM): no memcpy, no panic path, no other
#     Rust code that could land in flash.
# Needs the target's rust-std and the llvm-tools component.
# usage: tools/check-idf-radio-iram.sh [cargo toolchain, e.g. +nightly-2026-08-01]
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
TOOLCHAIN="${1:-}"
TARGET=riscv32imafc-unknown-none-elf
TARGET_DIR="${CARGO_TARGET_DIR:-$ROOT/target}/idf-radio-iram"
SYSROOT="$(rustc ${TOOLCHAIN:+"$TOOLCHAIN"} --print sysroot)"
BIN="$(dirname "$(find "$SYSROOT" -name llvm-objdump -type f | head -n1)")"
[ -x "$BIN/llvm-objdump" ] || { echo "llvm-tools component missing" >&2; exit 1; }

for features in "" "time-driver,rx-rssi"; do
  cargo ${TOOLCHAIN:+"$TOOLCHAIN"} build --manifest-path "$ROOT/Cargo.toml" \
    -p esp-idf-radio --release --locked --target "$TARGET" \
    --target-dir "$TARGET_DIR" ${features:+--features "$features"}
  WORK="$(mktemp -d)"
  (cd "$WORK" && "$BIN/llvm-ar" x "$TARGET_DIR/$TARGET/release/libesp_idf_radio.rlib")
  OBJECTS=("$WORK"/*.o)
  HEADERS="$("$BIN/llvm-objdump" -h "${OBJECTS[@]}")"
  status=0
  for callback in rx_done tx_done tx_failed ed_done rx_sfd tx_sfd enh_ack; do
    if ! grep -q " \.iram1\.zrs_idf_$callback " <<<"$HEADERS"; then
      echo "callback $callback is not in .iram1.zrs_idf_$callback" >&2
      status=1
      continue
    fi
    REFS="$("$BIN/llvm-objdump" -dr --section=".iram1.zrs_idf_$callback" "${OBJECTS[@]}" |
      { grep -oE 'R_RISCV_[A-Z0-9_]+[[:space:]]+[^[:space:]]+' || true; } | awk '{print $2}' |
      sed 's/+0x[0-9a-f]*$//' | sort -u || true)"
    while read -r symbol; do
      [ -z "$symbol" ] && continue
      case "$symbol" in
        *6shared6SHARED | *6shared8TX_FRAME | esp_ieee802154_receive_handle_done | esp_timer_start_once | .L*) ;;
        *)
          echo "callback $callback references $symbol (not IRAM/DRAM-safe)" >&2
          status=1
          ;;
      esac
    done <<<"$REFS"
  done
  for data in radio_shared tx_frame; do
    if ! grep -q " \.dram1\.zrs_idf_$data " <<<"$HEADERS"; then
      echo "$data is not in .dram1.zrs_idf_$data" >&2
      status=1
    fi
  done
  rm -rf "$WORK"
  [ "$status" -eq 0 ] || exit "$status"
  echo "esp-idf-radio callbacks IRAM/DRAM-only (features: ${features:-none})"
done
