#!/usr/bin/env bash
# Build the bootloader of this directory with ESP-IDF v5.5.1.
#
#   docker run --rm -v "$PWD:/b" -w /b espressif/idf:v5.5.1 ./build.sh [out-dir]
#
# or in a shell where ESP-IDF v5.5.1 is set up (`. export.sh`). Writes
# esp32c6-4mb.bin to out-dir (default: build) and compares it with the one here.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
out="${1:-$here/build}"
name=esp32c6-4mb.bin
idf.py --version | grep -q 'v5\.5\.1' || { echo "ESP-IDF v5.5.1 is needed" >&2; exit 1; }
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
cp -R "$here/project/." "$work/"
(cd "$work" && idf.py -DIDF_TARGET=esp32c6 bootloader)
mkdir -p "$out"
cp "$work/build/bootloader/bootloader.bin" "$out/$name"
if cmp "$out/$name" "$here/$name"; then
  echo "$name: the same bytes as in the repository"
else
  echo "$name differs from the one in the repository" >&2
  exit 1
fi
