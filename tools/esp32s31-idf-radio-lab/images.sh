#!/usr/bin/env bash
# Collect the ESP32-S31 IDF radio lab's flash images into target/images and
# print the flash command:
#   bootloader.bin       (ESP-IDF v6.1.1 second stage bootloader, 0x2000)
#   partition-table.bin  (partitions.csv, 0x8000)
#   esp32s31-idf-radio-lab.bin (the app image, factory partition 0x10000)
# The bootloader and the table come from the esp-idf-sys build (copied next
# to the ELF); the app image is made with ESP-IDF's esptool (5.7.0, knows
# the S31) with the build's flash settings, as zigbee-rs-hub's
# tools/make-app-image.sh does.
# usage: tools/esp32s31-idf-radio-lab/images.sh [release|debug]
set -euo pipefail
LAB="$(cd "$(dirname "$0")" && pwd)"
PROFILE="${1:-release}"
BUILD="$LAB/target/riscv32imafc-esp-espidf/$PROFILE"
ELF="$BUILD/esp32s31-idf-radio-lab"
OUT="$LAB/target/images"
PYTHON="$(ls -d "$LAB"/.embuild/espressif/python_env/*/bin/python | head -n1)"
[ -x "$PYTHON" ] || { echo "no ESP-IDF Python environment in $LAB/.embuild" >&2; exit 1; }
[ -f "$ELF" ] || { echo "build first: cargo build --$PROFILE ($ELF missing)" >&2; exit 1; }

# The flash settings of this build's sdkconfig (esp-idf-sys's out/).
SDKCONFIG="$(ls -t "$BUILD"/build/esp-idf-sys-*/out/sdkconfig | head -n1)"
setting() { sed -n "s/^CONFIG_ESPTOOLPY_$1=\"\{0,1\}\([^\"]*\)\"\{0,1\}$/\1/p" "$SDKCONFIG"; }
MODE="$(setting FLASHMODE)"
FREQ="$(setting FLASHFREQ)"
SIZE="$(setting FLASHSIZE)"
MAX_REV="$(sed -n 's/^CONFIG_ESP32S31_REV_MAX_FULL=//p' "$SDKCONFIG")"
MIN_REV="$(sed -n 's/^CONFIG_ESP32S31_REV_MIN_FULL=//p' "$SDKCONFIG")"

mkdir -p "$OUT"
cp "$BUILD/bootloader.bin" "$BUILD/partition-table.bin" "$OUT/"
"$PYTHON" -m esptool --chip esp32s31 elf2image --flash-mode "$MODE" --flash-freq "$FREQ" \
  --flash-size "$SIZE" --elf-sha256-offset 0xb0 --min-rev-full "${MIN_REV:-0}" \
  --max-rev-full "${MAX_REV:-99}" -o "$OUT/esp32s31-idf-radio-lab.bin" "$ELF" >/dev/null
(cd "$OUT" && for f in bootloader.bin partition-table.bin esp32s31-idf-radio-lab.bin; do
  printf '%-28s %8d B  sha256 %s\n' "$f" "$(wc -c < "$f" | tr -d ' ')" "$(shasum -a 256 "$f" | cut -c1-16)"
done)
echo
echo "flash (PORT: the board's USB-Serial/JTAG port):"
echo "  $PYTHON -m esptool --chip esp32s31 -p \$PORT -b 921600 write-flash \\"
echo "    0x2000 $OUT/bootloader.bin 0x8000 $OUT/partition-table.bin 0x10000 $OUT/esp32s31-idf-radio-lab.bin"
