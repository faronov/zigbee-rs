# Build and validation

This file records build commands and dated image measurements for `master`.
A successful build proves compilation, linking, and the checks named below.
It does not prove radio timing, flash
durability, sleep current, or OTA activation on hardware.

Validation terms in this file are strict:

- **protocol implementation** means the code path exists and unsupported
  capabilities fail explicitly;
- **host-tested** means portable state-machine or wire behavior passed host
  tests;
- **cross-compiled/build-tested** means the pinned target image and named
  layout/symbol checks passed;
- **exact-image HIL/packet capture** means that exact byte image was flashed
  and observed on hardware or over the air;
- **certified** means an external Zigbee certification result.

The project targets Zigbee Core R22 (`05-3474-22`) and BDB 3.0.1
(`16-02828-012`). BDB 3.1 is R23-or-newer future guidance. Nothing in this
file is a certification claim.

## Pinned tools

| use | pinned version |
|---|---|
| workspace, nRF, BL702, CC2340, EFR32, STM32WB | `nightly-2026-03-23` |
| ESP32-C6/H2 and PHY6222 | `nightly-2026-08-01` |
| Telink host tools | Rust `1.94.1` |
| Telink target | `tc32-1.98.1-20261003-31a272` (LLVM 23.1.2) |
| `espflash` | `4.5.0` |
| TI CC2340 SDK source | commit `68ca021502383f367d0bf2a5517fdd0dcb0ef909` |
| Microsoft UF2 | revision `90e9741f217f5a40c98ba74d663e408041037578` |
| mdBook | `0.5.4` |

Do not replace either pinned nightly with a moving `nightly`. Compiler changes
have already produced material Cortex-M and ESP image-size differences without
source changes.

## Host validation

From the repository root:

```bash
cargo +nightly-2026-03-23 check --workspace --all-targets --locked
cargo +nightly-2026-03-23 test --workspace --locked
cargo +nightly-2026-03-23 test -p sensor-sed-app --features ota --locked
cargo +nightly-2026-03-23 test -p zigbee-runtime --features router --locked
cargo +nightly-2026-03-23 test -p zigbee-zdo --features router --locked
cargo +nightly-2026-03-23 clippy --workspace --all-targets --locked -- -D warnings
cargo +nightly-2026-03-23 fmt --all -- --check
```

The root workspace deliberately excludes most hardware images. Build those
from their own manifest or directory.

## Size policy and recorded measurements

Artificial regression budgets are no longer enforced. Size reports still
measure final artifacts, but exceeding a former budget does not fail the
build. Physical Flash/RAM limits, protected partitions, OTA-slot bounds,
stack reserves, and linker/layout checks remain mandatory.

Recorded image sizes, physical limits, and RAM/stack snapshots are kept in a
single place: the book's
[Firmware Size](docs/book/src/advanced/firmware-size.md) page. CI firmware
jobs also upload `*.size.json` measurements with their artifacts (PHY62x2 is
measured by its layout check instead); those describe the exact commit that
was built, whereas the book's tables are dated snapshots.

### Source paths in firmware images

Every embedded build configuration (the `.cargo/config.toml` of each
example, lab tool and bootloader) sets Cargo's `trim-paths = "macro"` for
the `release` profile, enabled by `[unstable] trim-paths = true`. All of them
already build with a pinned nightly or the TC32 toolchain; a stable `cargo`
stops with "feature `trim-paths` is required".

The paths compiled into an image (panic and `log` record locations,
`file!()`) then name each source relative to its package instead of the
build machine's absolute path. Panic messages keep `file:line:column`
(except in images built with `-Zlocation-detail=none`), and `log`/`defmt`
targets (module paths) are unchanged:

| path in the image | source file |
|---|---|
| `src/main.rs` | the crate being built, e.g. `examples/nrf52840-sensor/src/main.rs` |
| `zigbee-runtime-0.1.0/src/lib.rs` | a path dependency: `<package>-<version>` is that package's directory, here `zigbee-runtime/` |
| `index.crates.io-<hash>/embassy-nrf-0.3.1/src/...` | `$CARGO_HOME/registry/src/index.crates.io-<hash>/embassy-nrf-0.3.1/src/...` |
| `/rustc/<commit>/library/core/src/...` | `$(rustc --print sysroot)/lib/rustlib/src/rust/library/core/src/...` |

Only the `macro` scope is trimmed: debug info keeps absolute paths, so
probe-rs, gdb and defmt location printing work exactly as before, with no
source mapping. Anyone who widens the setting to `"object"` or `"all"`
remaps the debug info as well and has to map it back, e.g. in gdb with one
`set substitute-path zigbee-runtime-0.1.0 <repo>/zigbee-runtime` per package
and `set substitute-path /rustc/<commit> <sysroot>/lib/rustlib/src/rust`.

No string in the image depends on where the repository is checked out any
more, so local and CI sizes of the same commit agree to within about 150 B.
They are not byte-identical: Cargo derives the crate hash of a path
dependency outside the example's own workspace from its absolute path, and
the different symbol names reorder functions and can move a few small ones
in or out of line (measured: nRF52840 sensor 132 B, ESP32-H2 sensor 0 B
between two checkouts). A rebuild in the same checkout is unchanged. A Cargo
registry mirror configured through source replacement names its directory
differently from `index.crates.io-<hash>`, which changes the length of
registry-crate paths.

Both PHY62x2 EVK variants fit their mandatory 187,104 B XIP slot and the
PB-03F-Kit image its 200,448 B slot (see [PHY6222 / PHY6252](#phy6222--phy6252)).

Sensor drivers (BME280, SHT3x and others) are not in this repository. Examples
take them from [`zigbee-rs-drivers`](https://github.com/faronov/zigbee-rs-drivers)
as git dependencies pinned by `rev`, so builds need network access to GitHub
or a populated Cargo git cache.

## nRF52840 and nRF52833

```bash
cd examples/nrf52840-sensor
cargo +nightly-2026-03-23 build --release --locked
cargo +nightly-2026-03-23 build --release --locked --features sensor-bme280
cargo +nightly-2026-03-23 build --release --locked --features sensor-sht31

cd ../nrf52833-sensor
cargo +nightly-2026-03-23 build --release --locked
cargo +nightly-2026-03-23 build --release --locked --features sensor-bme280
cargo +nightly-2026-03-23 build --release --locked --features sensor-sht31

cargo +nightly-2026-03-23 build --release --locked --no-default-features --features ed
cargo +nightly-2026-03-23 build --release --locked --no-default-features --features router       # with Green Power
cargo +nightly-2026-03-23 build --release --locked --no-default-features --features router-core  # without

cd ../nrf52840-router
cargo +nightly-2026-03-23 build --release --locked          # always-on End Device
cargo +nightly-2026-03-23 build --release --locked --no-default-features --features router       # with Green Power
cargo +nightly-2026-03-23 build --release --locked --no-default-features --features router-core  # without
```

The sensor products use `Idle` for both fast and slow waits and pair their
non-OTA profiles with `NoOta`. The `ed` bins are `AlwaysOnEndDeviceApp` and
never advertise `DeviceType::Router`; the `router` bins are `ParentRouterApp`
over `NrfRouterMac`.

All nRF images now use the shared `SoftMacCore<NrfRadioPhy>`. Earlier
nRF52840/nRF52833 sensor images, on the since-deleted `NrfMac`, produced
hardware evidence for commissioning, reporting, hardware AES, persistence, and
reset/resume. The current `SoftMacCore` images have build/host evidence only.
The always-on End Device composition still needs its complete HIL acceptance
run.

### UF2 variants

```bash
cd examples/nrf52840-sensor-uf2
cargo +nightly-2026-03-23 build --release --locked \
  --no-default-features --features board-promicro
cargo +nightly-2026-03-23 build --release --locked \
  --no-default-features --features board-mdk
cargo +nightly-2026-03-23 build --release --locked \
  --no-default-features --features board-nrf-dongle
cargo +nightly-2026-03-23 build --release --locked \
  --no-default-features --features board-nrf-dk
```

Convert ELF → Intel HEX → UF2 with the pinned Microsoft UF2 revision. The
board feature selects the product linker map; never guess the application
base from a flat binary.

## ESP32-C6 and ESP32-H2

Use the fixed ESP/PHY nightly:

```bash
cd examples/esp32c6-sensor
cargo +nightly-2026-08-01 build --release --locked -Z build-std=core,alloc

cd ../esp32h2-sensor
cargo +nightly-2026-08-01 build --release --locked -Z build-std=core,alloc
```

Install and use `espflash 4.5.0`. The configured runner writes the
product-owned OTA partition table, places the wired image in `ota_0`, and
clears `otadata`:

```bash
cargo +nightly-2026-08-01 run --release --locked -Z build-std=core,alloc
```

Both products use `Active` for fast and slow waits. C6 selects `NoStatus`; H2
has an active-low status LED. Both use a concrete OTA transport with
`WithOta`, and OTA events enter the OTA lifecycle before generic
application handling.

These are real pure-Rust `esp-radio` IEEE 802.15.4 backends, not scaffolds.
Earlier hardware runs provide narrow path evidence:

- H2: a full v1→v2 download, activation, reboot, and retained commissioned
  state were demonstrated.
- C6: commissioning/reporting were demonstrated, and a signed TEST-ONLY
  0.2.0→0.2.1 ZHA OTA completed download, activation, reboot, confirm and
  network retention on 2026-11-13. The default (unsigned) image has no
  OTA hardware run.

Those runs are not recorded as reruns of the exact 369,248 B and 354,096 B
images in the recorded measurement table. That C6 image fits its physical OTA
slot but failed its then-enforced regression budget. A controlled build before
the shared OTA deadline fix was already 369,184 B; the fix added 64 B without
changing the budget or selected compiler at the time. That artificial budget
has since been removed; physical OTA and other validation checks remain.

### ESP-IDF radio backend (`esp-idf-radio`)

`esp-idf-radio` is a workspace member (no ESP-IDF build involved; it
declares the ESP-IDF v6.1.1 C API itself). Host tests run against fakes of
that API; the target is only checked, never linked, here:

```bash
cargo test -p esp-idf-radio --locked
cargo test -p esp-idf-radio --features time-driver,rx-rssi --locked
cargo +nightly-2026-08-01 check -p esp-idf-radio --target riscv32imafc-unknown-none-elf --locked
cargo +nightly-2026-08-01 clippy -p esp-idf-radio --no-deps --target riscv32imafc-unknown-none-elf --locked -- -D warnings
tools/check-idf-radio-iram.sh +nightly-2026-08-01
```

The ESP-IDF application (zigbee-rs-hub) links it and sets the sdkconfig
listed in the ESP32 platform guide.

Its hardware lab, `tools/esp32s31-idf-radio-lab`, is an ESP-IDF v6.1.1
application (own workspace and `Cargo.lock`, `nightly-2026-07-27`) built
locally only; it needs ESP-IDF v6.1.1 in its `.embuild` (about 3.5 GB; link
an existing install):

```bash
cd tools/esp32s31-idf-radio-lab
ln -s <existing>/.embuild .embuild      # optional: reuse an ESP-IDF v6.1.1 install
cargo build --release
cargo clippy --release -- -D warnings
./images.sh                             # bootloader.bin, partition-table.bin, app image, flash command
```

## BL702 XT-ZB1

```bash
python3 -m pip install --require-hashes --no-deps \
  -r tools/bl702-image-tool/build-requirements.txt
python3 -m pip install --require-hashes --no-deps --no-build-isolation \
  -r tools/bl702-image-tool/requirements.txt
cd examples/bl702-sensor
./build-image.sh
```

The script builds the production hardware-AES application and the
`bl702-xt-zb1-boot` loader, signs both with the key in `BL702_OTA_KEY`
(ECDSA P-256 via `imgtool`; CI uses a throwaway key) and writes to
`target/riscv32imc-unknown-none-elf/release/ota/` a full flash image for
`0x0`, the signed MCUboot slot image and the Zigbee OTA file.
`BL702_DIAGNOSTIC_LOG=1 ./build-image.sh` retains the larger UART diagnostic
trace. CI rejects a raw application larger than the `0x75C00` B primary slot
and checks the OTA file with `tools/bl702_ota.py check`.

The product owns `0x000FE000..0x00100000` as the two-sector security journal.
The shared sensor uses `NoStatus`, the product OTA lifecycle, product user
actions, and `Idle`/`Idle` waits (250 ms / 10 s polls). Temperature and
humidity are synthetic; battery uses the GPADC path. One XT-ZB1 has hardware
evidence for commissioning, journal commits with reset/resume, Idle sleep,
and a signed 0.1.0→0.1.1 Zigbee OTA (see the
[BL702 guide](docs/book/src/platform-guides/bl702.md)). Power loss during
journal writes or the loader copy remains untested.

## CC2340R5

CI builds two forms:

1. a fallback compile with `CC2340_SDK_DIR` unset, which must fail radio
   initialization with `FirmwareUnavailable`;
2. the release image against the pinned TI SDK commit.

The fallback command used by CI is:

```bash
cd examples/cc2340-sensor
env -u CC2340_SDK_DIR \
  cargo +nightly-2026-03-23 build --release --locked \
  --target-dir target/fallback
```

```bash
git clone https://github.com/TexasInstruments/simplelink-lowpower-f3-sdk.git
git -C simplelink-lowpower-f3-sdk checkout \
  68ca021502383f367d0bf2a5517fdd0dcb0ef909

cd examples/cc2340-sensor
CC2340_SDK_DIR=/absolute/path/to/simplelink-lowpower-f3-sdk \
  cargo +nightly-2026-03-23 build --release --locked --target-dir target/sdk
```

The board exposes real SysTick time, IOC button/LED setup, typed physical
resources, reset, and flash. The firmware composition maps those raw resources
to RTT diagnostics and the selected lifecycle action/status behavior. The
product reserves `0x0007E000..0x00080000` for security state and selects
`Idle`/`Retention` waits, BATMON temperature/supply plus synthetic humidity,
and software AES. Commissioning is not claimed: one LaunchPad has radio,
interview and standby-current evidence, but the entropy backend deliberately
fails closed (see the
[CC2340 guide](docs/book/src/platform-guides/cc2340.md)). The recorded pre-static-task pinned-SDK image is
223,536 B; its 4,772 B static-RAM figure is not a current task-capacity check.
The physical application slot remains 516,096 B.

## PHY6222 / PHY6252

```bash
cd examples/phy6222-sensor
cargo +nightly-2026-08-01 build --release --locked

# PHY6252 feature build; same physical XIP gate.
cargo +nightly-2026-08-01 build --release --locked \
  --no-default-features --features phy6252
```

The default PHY6222 occupied XIP span is currently 135,680 B against the hard
187,104 B gate, and the PHY6252 feature build is 135,744 B. The slot ends below
the PHY6252 security partition at 0x3E000 with room for the image tail that
`phy62x2-image` appends. Release builds from
`examples/phy6222-sensor` use the `immediate-abort` panic strategy (configured
in its `.cargo/config.toml`): panics trap into the halting `HardFault` handler.
These limits remain mandatory after removal of artificial regression budgets.
Neither measurement is hardware proof.

Package the default PHY6222 image exactly as CI does:

```bash
ELF=target/thumbv6m-none-eabi/release/phy6222-sensor
OBJCOPY=$(find "$(rustc +nightly-2026-08-01 --print sysroot)" \
  -name llvm-objcopy -print -quit)
"$OBJCOPY" -O ihex "$ELF" "$ELF.hex"
sh check-layout.sh "$ELF"
cargo +nightly-2026-08-01 run --quiet --locked \
  --manifest-path ../../Cargo.toml -p phy62x2-image -- \
  "$ELF.hex" "$ELF.phy6.bin"
```

The products reserve:

- PHY6222: `0x0007E000..0x00080000`
- PHY6252: `0x0003E000..0x00040000`

Fast and slow waits use `Idle` radio sleep. `Retention` is rejected. No AON
current value is claimed; the entire ROM boot/radio/join/journal path remains
hardware-unverified.

### PB-03F-Kit (PHY6252)

```bash
cd examples/pb03f-kit
cargo +nightly-2026-08-01 build --release --locked   # pb03f-zigbee, pb03f-lab, pb03f-radio-lab

ELF=target/thumbv6m-none-eabi/release/pb03f-zigbee
OBJCOPY=$(find "$(rustc +nightly-2026-08-01 --print sysroot)" \
  -name llvm-objcopy -print -quit)
"$OBJCOPY" -O ihex "$ELF" "$ELF.hex"
XIP_SLOT_BYTES=200448 sh ../phy6222-sensor/check-layout.sh "$ELF"
cargo +nightly-2026-08-01 run --quiet --locked \
  --manifest-path ../../Cargo.toml -p phy62x2-image -- --rom-boot \
  "$ELF.hex" "$ELF.table.bin" "$ELF.app.bin"
```

Program `$ELF.app.bin` at flash `0x5000`, then `$ELF.table.bin` at `0x2000`,
through the boot ROM's SPIF routines; `0x3000..0x4FFF` (factory record and BLE
address) is never written. See the
[PHY6222 platform guide](docs/book/src/platform-guides/phy6222.md#pb-03f-kit-phy6252).

## EFR32MG1, EFR32MG21 and EFR32MG22

```bash
cd examples/efr32mg1-sensor
cargo +nightly-2026-03-23 build --release --locked
cargo +nightly-2026-03-23 clippy --release --locked \
  --target thumbv7em-none-eabi -- -D warnings
python3 tools/verify-layout.py \
  target/thumbv7em-none-eabi/release/efr32mg1-sensor

cd ../efr32mg21-sensor
cargo +nightly-2026-03-23 build --release --locked
cargo +nightly-2026-03-23 clippy --release --locked \
  --target thumbv8m.main-none-eabihf -- -D warnings
python3 tools/verify-layout.py \
  target/thumbv8m.main-none-eabihf/release/efr32mg21-sensor

cd ../efr32mg22-sensor
cargo +nightly-2026-03-23 build --release --locked
cargo +nightly-2026-03-23 clippy --release --locked \
  --target thumbv8m.main-none-eabihf -- -D warnings
python3 tools/verify-layout.py \
  target/thumbv8m.main-none-eabihf/release/efr32mg22-sensor

cd ../../tools/efr32s2-lab   # MG22 bring-up gates, not production
cargo +nightly-2026-03-23 build --release --locked --bins
```

EFR32MG1 uses `Active` fast waits and `Retention` slow waits. The 2026-10-31
local build is 171,792 B; `.data` is 288 B, `.bss` is 15,056 B, and 16,400 B
remains for the linked stack (only 16 B above the 16 KiB gate). The prior 162,538 B Zigbee OTA
container has not been regenerated; it assumes the resident Gecko bootloader.
Earlier images produced
hardware evidence for commissioning, hardware AES, SHT3x and battery
reporting, Identify, persistence, reset/resume, RTCC wake, and EM2. A real OTA
install/reboot remains open, and the current exact image has no recorded HIL
rerun.

EFR32MG21 targets BRD4181A on BRD4001A:

- PB0: active-high LED
- PD2: active-low button
- HFXO: 38.4 MHz, CTUNE 133
- bootloader: `0x00000000..0x00004000`
- application: `0x00004000..0x0007C000`
- persistence: `0x0007C000..0x00080000`

MG21 and MG22 share `efr32s2-hal` and `Efr32s2SoftMac`. Time comes from the
RTCC, and slow polls sleep in EM2. The xG21 radio tables were captured on
the ZBT-1 and are lab-tested there. The BRD4181A image has not run: its
A010 part has no 20 dBm PA, and EM2 is untested on xG21. The 2026-10-31
local build is 231,248 B; `.data` is 336 B, `.bss` is 14,600 B, and the
linked available stack is 50,424 B.

The Home Assistant Connect ZBT-1 (`examples/ha-connect-zbt1`, bin
`ha-connect-zbt1-ed`, EFR32MG21A020F1024) is an always-on End Device:

- bootloader: `0x00000000..0x00004000` (stock Gecko Bootloader, kept)
- application: `0x00004000..0x000FC000`
- persistence: `0x000FC000..0x00100000`
- logs: SEGGER RTT

The 2026-10-31 build is 230,012 B with 20,748 B `.bss` and 77,044 B of
linked stack. On one dongle it joined ZHA, completed the interview, handled
Identify and resumed from the journal after a reset.

EFR32MG22 targets BRD4183A on BRD4001A:

- PB1: active-high LED
- PB0: active-low button (EM2 wake)
- HFXO: 38.4 MHz, CTUNE 120
- application: `0x00000000..0x0007C000` (no bootloader)
- persistence: `0x0007C000..0x00080000`

On one board it joined ZHA, completed the interview, reported, resumed from
the journal, and averaged 13.2 µA in slow-poll EM2. The 2026-10-31 local
build is 231,052 B; `.data` is 336 B, `.bss` is 14,600 B, and the linked
available stack is 17,656 B (14 KiB gate). Neither chip has an OTA
packaging path.

## STM32WB5MM-DK

The STM32WB55 runs the Zigbee stack on CPU1. The IEEE 802.15.4 MAC runs
on CPU2 as ST's `stm32wb5x_Mac_802_15_4_fw.bin`, version 1.24.0, under
FUS 1.2.0. ST binaries are not in this repository.

Before flashing:

1. Install that coprocessor image with ST's tools, or with HWLab's
   `stm32wb` FUS operations.
2. Confirm that SFSA is `0xE1`. The product linker script places the
   journals directly below `0x080E1000` and fails the link if the secure
   boundary moves.

```bash
cd examples/stm32wb5mm-dk-router
cargo +nightly-2026-03-23 build --release --locked
cargo +nightly-2026-03-23 clippy --release --locked -- -D warnings
```

The layers are split as follows:

| Crate | Provides |
|---|---|
| `stm32wb-hal` | IPCC/MAC transport, flash, identity and reset |
| board crate | VCOM USART1 (PB6/PB7), buttons and the fitted peripherals |
| product crate | identity, layout, journals, router policy, actions, LED/LCD/sensor mapping |
| `zigbee-mac` (`stm32wb` feature) | maps MLME/MCPS onto the coprocessor SAP |

The default build enables every on-board peripheral (`rgb-led`, `lcd`,
`touch`, `sensors` and `mic`) and the Green Power Proxy Basic
(`green-power`, journal at `0x080CF000`, so the application slot ends
there). Use `--no-default-features` for the plain router without GP, or
`--no-default-features --features <list>` for a subset. The table below
predates GP; the GP cost is in the Green Power chapter (§4.1).

The 2026-11-14 builds (application slot `0x08000000..0x080D3000`, 844 KiB;
the settings journal follows at `0x080D3000`):

| Image | text | data | bss |
|---|---|---|---|
| plain router (`--no-default-features`) | 388,422 | 32 | 39,352 |
| `rgb-led` | 390,878 | 48 | 39,480 |
| `lcd` | 398,426 | 48 | 41,584 |
| `touch` (implies `lcd`) | 405,374 | 48 | 41,888 |
| `mic` | 409,482 | 32 | 52,504 |
| `sensors` | 425,834 | 56 | 41,416 |
| default (all) | 449,510 | 72 | 57,136 |

The default raw binary is 449,602 B (plain: 388,482 B). One DK has joined a ZHA network as a
router and relayed traffic on air.

Beacon response, child association and indirect delivery have not been
observed yet (see the
[STM32WB guide](docs/book/src/platform-guides/stm32wb.md)).

## P-NUCLEO-WB55 (Nucleo-WB55 and USB dongle)

Both kit boards share the DK's coprocessor requirement (FUS 1.2.0, MAC
1.24.0, SFSA `0xE1`). They also share its linker layout and journals
through `products/stm32wb-router` and `apps/stm32wb-router`.

```bash
cd examples/nucleo-wb55-router      # ST-LINK VCP log
cargo +nightly-2026-03-23 build --release --locked
cd ../wb55-dongle-router            # USB CDC log (feature usb-log)
cargo +nightly-2026-03-23 build --release --locked
```

The dongle has no SWD connector. It is programmed through its ROM USB
DFU bootloader (SW2 on BOOT0, then replug). Its coprocessor is serviced
by `tools/stm32wb-fus-shim`, a CPU1 SRAM helper that runs the FUS
commands. See its README and the
[STM32WB guide](docs/book/src/platform-guides/stm32wb.md).

## Telink TLSR8258

Install the [pinned TC32 release](https://github.com/modern-tc32/rust/releases/tag/tc32-1.98.1-20261003-31a272)
under `.toolchains/tc32-1.98.1-20261003-31a272`, stripping the archive's
single top-level directory. Select the archive matching the build host:

| host | archive | SHA-256 |
|---|---|---|
| Linux x86-64 (Actions) | `tc32-rust-toolchain-linux-amd64.tar.gz` | `d72e68cfb7490583911323c358fd9dcc760baaa7ebdf1145cdc7208bae6b931b` |
| macOS x86-64 | `tc32-rust-toolchain-macos-amd64.tar.gz` | `6c8fb85675a97a79eb51d52f69005620516d49a32e5202c9fb527ec6fa2138cf` |
| macOS ARM64 | `tc32-rust-toolchain-macos-arm64.tar.gz` | `5f4eca476474d91c20b5dcc9b6779fbb7a6b9bdf77696c788a5886e16da9653d` |

Verify the archive checksum before extraction (`sha256sum` on Linux,
`shasum -a 256` on macOS). The packaged compiler identifies itself as
`1.98.1-dev`, LLVM `23.1.2`, with `commit-hash: unknown`; the pinned release
asset checksum, not that missing compiler metadata, establishes provenance.
`TC32_TOOLCHAIN` can override the installation path for all production and
radio-harness helpers. Host tests/Clippy remain on Rust `1.94.1`.

Then run:

```bash
./scripts/tlsr8258.sh build sensor
./scripts/tlsr8258.sh build sensor-retention
./scripts/tlsr8258.sh build sensor-retention-10s
./scripts/tlsr8258.sh build router
```

Production and radio-harness builds explicitly enable LLVM tail merging with the
pinned compiler. The October 4 macOS rebuild measured 195,688 B for the default
sensor, 198,764/198,768 B for the two LOW32K variants, and 288,508 B for the
router. See the
[tail-merge comparison](docs/book/src/advanced/firmware-size.md#tlsr8258-tail-merging-2026-10-04)
and the separate compiler-only baseline on that page.
The earlier measurements below remain historical; the new images are not
hardware-qualified.

The sensors run on the shared `SoftMacCore<TelinkRadioPhy, EndDevice>`
(`type Tx = FullTx`) and the router on its parent role,
`SoftMacCore<TelinkRadioPhy, Parent<8, 8, 0>>`. The `SoftMacCore` images are
build/layout/symbol-checked only.

The default sensor uses:

- fast wait: `Active`;
- slow wait: `Idle`, joined slow poll 5 s (`RESPONSIVE_SLOW_POLL_MS`);
- atomic full-SRAM timer `SUSPEND`.

`sensor-retention` is a feature-gated reset-on-wake LOW32K image with a
250 ms wake-stress slow poll. `sensor-retention-10s` uses the same restoration path with a
10-second steady-state slow poll. Neither changes the default production
selection.

The former independent retention lab (`diag-retention`, marker `0x5254600D`)
was removed with `tools/telink-tlsr8258-lab`. LOW32K hardware proof must run
on the `sensor-retention` images; a compile-time symbol/layout pass is not
that proof.

The router is `ParentRouterApp + PersistentChildren`. Its product partitions
are `0x70000..0x72000` for APS bindings/groups/application keys,
`0x72000..0x74000` for children, `0x74000..0x76000` for security,
`0x76000..0x77000` for factory EUI, and `0x77000..0x78000` for factory
configuration/calibration.

The recorded router snapshot (2026-09-10) measured 436,072 B, exceeding its
then-enforced 430,080 B (`0x69000`) regression budget by 5,992 B. That historical gate was
introduced above the earlier 427,776 B R22 image, replacing the pre-R22
356,352 B budget. Artificial regression budgets no longer block builds.
The mandatory physical `0x70000` boundary and all journals are unchanged:
that snapshot has 22,680 B of physical headroom. The 28,672 B difference
between the former budget and physical boundary is not a reserved partition.

The LOW32K images place their 24 KiB fresh-root SVC stack, its 64 B guard and
the IRQ stack in non-retained SRAM (`[0x849BC0, 0x850000)`); only retained
state stays below `0x848000`. The build runs the static stack analyzer over
both entry roots against that budget
(`tools/tlsr8258-sensor-retention-stack-gate.args`).

The default sensor and End Device use the same 24 KiB SVC stack and guard
placement in fully retained SRAM; the router keeps a 20 KiB stack
(`[0x84AC00, 0x84FC00)`, selected by its `TELINK_TB04_ROUTER_IMAGE` marker)
because its `.bss` leaves no room for more above the 4 KiB static gap. Each
build runs its own static stack gate
(`tools/tlsr8258-{sensor,ed,router}-stack-gate.args`), and every image checks
the 64 B guard in its main loop and before each flash erase/program.

## Documentation

```bash
cargo install mdbook --version 0.5.4 --locked
mdbook build docs/book
```

The CI `deploy-site` job (`.github/workflows/site.yml`) publishes this book to
GitHub Pages, together with the release web flasher (`docs/flasher/index.html`,
images of tagged releases, see the book's "Web Flasher" chapter) and the CI
sensor flasher (`docs/flasher/sensor.html` at `/flasher/sensor/`), assembled by
`tools/prepare-pages.py`. Deployment is intentionally gated to pushes on
`main`/`master`; other runs build the site as a preview artifact.
`site-refresh.yml` republishes it when releases change.
Documentation can deploy after its core/code checks succeed even when a
required firmware job fails, but prebuilt binaries and one-click installation
require successful firmware jobs. Removing artificial size budgets does not
bypass physical layout, image, or other required checks.
