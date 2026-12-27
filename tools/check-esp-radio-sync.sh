#!/usr/bin/env bash
# The ESP32-C5 (vendor/esp-radio-0.18) and ESP32-S31 (vendor/esp-radio-1.0)
# 802.15.4 drivers are the C6/H2 driver (vendor/esp-radio/src/ieee802154)
# adapted to newer esp-radio internals (each copy's LOCAL-PATCHES.md). Fail
# when a copy drifts from the C6/H2 driver: the shared files must be
# identical and mod.rs/raw.rs may differ only by the copy's recorded port
# diff. After changing the C6/H2 driver, port the change to every copy and
# regenerate the records with `--update`.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OLD="$ROOT/vendor/esp-radio/src/ieee802154"
COPIES=(esp-radio-0.18 esp-radio-1.0)

port_diff() {
  local new="$1"
  for file in mod.rs raw.rs; do
    diff -u --label "a/$file" --label "b/$file" "$OLD/$file" "$new/$file" || true
  done
}

status=0
for copy in "${COPIES[@]}"; do
  NEW="$ROOT/vendor/$copy/src/ieee802154"
  RECORD="$ROOT/vendor/$copy/ieee802154-port.diff"
  for file in hal.rs frame.rs fcf.rs suspend.rs rx_queue.rs stall.rs modem_reset.rs energy.rs; do
    if ! cmp -s "$OLD/$file" "$NEW/$file"; then
      echo "vendor/$copy/src/ieee802154/$file differs from vendor/esp-radio" >&2
      status=1
    fi
  done
  if [[ "${1:-}" == "--update" ]]; then
    port_diff "$NEW" >"$RECORD"
    echo "updated $RECORD"
    continue
  fi
  if ! diff -u "$RECORD" <(port_diff "$NEW"); then
    echo "the $copy driver port diff changed; see vendor/$copy/LOCAL-PATCHES.md" >&2
    status=1
  else
    echo "$copy driver in sync with the C6/H2 driver"
  fi
done
exit "$status"
