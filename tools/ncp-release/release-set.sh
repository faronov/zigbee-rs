#!/usr/bin/env bash
# The NCP release set from the build jobs' artifacts (boards/ncp-*, gecko/mg24,
# ti/cc2652p7, nrf/nrf52840): dist/ (the images, release-manifest.json,
# SHA256SUMS). ncp-release.yml runs it in the job `assemble` (unsigned: dry
# runs, development builds) and in `sign` after the FW_* files are signed.
# VERSION and TAG from the meta job; the toolchains from the workflow's env.
# SET_IN (default .) holds those artifacts, SET_OUT (default dist) gets the
# set: the dry run's signing rehearsal works on copies.
set -euo pipefail
: "${VERSION:?}" "${TAG:?}" "${GITHUB_SHA:?}"
in="${SET_IN:-.}" out="${SET_OUT:-dist}"
toolchain=$(jq -cn --arg rust "$ESP_PHY_RUST_TOOLCHAIN" --arg espflash "$ESPFLASH_VERSION" \
  --arg rust_efr32 "$MG24_RUST_TOOLCHAIN" --arg rust_cc26x2 "$CC26X2_RUST_TOOLCHAIN" \
  --arg rust_nrf "$NRF_RUST_TOOLCHAIN" \
  '{rust: $rust, espflash: $espflash, rust_efr32: $rust_efr32, rust_cc26x2: $rust_cc26x2, rust_nrf: $rust_nrf}')
python3 tools/ncp-release/esp_release.py manifest --dirs "$in"/boards/ncp-* --gecko "$in/gecko/mg24" \
  --ti "$in/ti/cc2652p7" --nrf "$in/nrf/nrf52840" --out "$out" \
  --tag "$TAG" --version "$VERSION" --commit "$GITHUB_SHA" \
  --date "$(TZ=UTC git log -1 --date=format-local:%Y-%m-%dT%H:%M:%SZ --format=%cd)" \
  --toolchain "$toolchain"
ls -l "$out"
