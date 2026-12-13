**English** | [Русский](firmware-size.ru.md)

# Firmware Size

Embedded size is measured from the final release artifact produced by the
target's pinned toolchain. The ELF file size on the host is not a flash-usage
number.

Size reports remain measurements, but artificial regression budgets are no
longer enforced. A larger image does not fail a build merely for exceeding a
previous snapshot's budget. Physical Flash/RAM limits, protected partitions,
OTA-slot bounds, stack reserves, and linker/layout checks remain mandatory.

## ESP32-S31 images (2026-12-09)

First build of the ESP32-S31 images (`examples/esp32s31-sensor`, esp-hal
1.2.3 / esp-radio 1.0.0-beta.1, `nightly-2026-08-01`, local macOS build).
Build, layout and host tests only; no hardware run. "File-backed" is
`.trap` + `.rwtext` + `.data` + `.flash.appdesc` + `.rodata` + `.text`
(with the `.wifi` parts) from `llvm-size -A`; the application image is
`espflash save-image` output and includes the `.text` page padding.

| image | application image | file-backed | `.text` | `.rodata` | `.data` | `.bss` |
|---|---:|---:|---:|---:|---:|---:|
| esp32s31-sensor (`sed`, `identify-led`) | 475,712 | 426,604 | 344,568 | 66,264 | 7,216 | 50,868 |
| esp32s31-ed | 382,368 | 382,264 | 307,656 | 59,224 | 6,824 | 48,436 |
| esp32s31-router (GP proxy, status LED) | 601,744 | 563,654 | 470,598 | 76,280 | 8,216 | 64,624 |
| esp32c5-sensor, same tree, for comparison | — | 433,526 | 349,182 | 65,816 | 4,636 | 53,296 |
| esp32c5-router, same tree, for comparison | — | 570,692 | 475,828 | 75,896 | 5,004 | 67,620 |

All three fit the 2,031,616 B OTA slot. esp-hal is built at `opt-level = 2`
(its S31 flash and sleep paths require ≥ 2); against esp-hal at `s` this
costs the sensor `.text` +1,842 B, `.rodata` +240 B, `.rwtext` +120 B
(image +1,840 B) and the router `.text` +1,684 B, `.rodata` +232 B,
`.rwtext` −812 B (image +1,680 B). `text-page.x` puts `.text` on its own
64 KiB MMU page; without it the sensor image is 426,704 B but fails the
layout check (`.rodata` and `.text` share the page at 0x40010000), so the
page alignment costs that image 49,008 B of flash padding, not RAM.

### ESP32-S31 ZRHP NCP (2026-12-10)

`examples/esp32s31-ncp` (`s31-usj`, the `c6-usj` NCP on the S31), same
tree and toolchain, against the C6 `c6-usj` image (`--locked`, no change to
its lockfile). Build-tested only.

| image | application image | file-backed | `.text` | `.rodata` | `.data` | `.bss` |
|---|---:|---:|---:|---:|---:|---:|
| esp32-ncp `s31-usj` | 803,664 | 803,556 | 719,452 | 62,976 | 12,636 | 160,324 |
| esp32-ncp `c6-usj` | 786,544 | 786,188 | 708,620 | 61,652 | 8,288 | 159,752 |

Both fit the NCP's 1,966,080 B `ota_0` slot. The S31 image is 17.4 KB
larger in file-backed flash, mostly esp-hal 1.2.3 / esp-radio 1.0 code and
data. It has firmware update disabled (no rollback bootloader yet): the
`otadata` boot check is not linked, which saved 1,466 B, while the unused
`FW_*` staging engine stays linked behind the always-empty platform slot.
Its stack gate leaves 228,172 B above the static worst case (265,068 B
usable). Against the base commit the `c6-usj` and `h2-usj` images keep
`.data` and `.bss`; `.text` is 18 B and `.rodata` 4 B smaller (the boot's
identity read moved into a helper; a panic-location path).

## Trimmed source paths (2026-12-08)

Panic and `log` locations used to embed the absolute path of every source
file on the build machine, so an image's size depended on where the
repository was checked out, and local and CI measurements of the same commit
differed. Every embedded `.cargo/config.toml` now sets
`[profile.release] trim-paths = "macro"` (see "Source paths in firmware
images" in `BUILD.md`): those strings name sources relative to their package
(`zigbee-runtime-0.1.0/src/lib.rs`, `src/main.rs`, `/rustc/<commit>/...`), and
no string in the image depends on the checkout location any more. Debug
info is unchanged. Two checkouts at different paths still differ by up to
about 150 B, because Cargo hashes the absolute path of path dependencies into
their symbol names, which reorders functions (see `BUILD.md`).

Release builds of the same commit (`17b7758`), before and after, with the
pinned toolchains. "Before" was built from a checkout whose absolute path is
55 characters long; CI's `/home/runner/work/zigbee-rs/zigbee-rs/` is 38, so
CI saves about 17 B less per embedded path. Sizes are `text + data` from
`llvm-size`; `.bss` is unchanged everywhere.

| image | text + data before | after | change |
|---|---:|---:|---:|
| nrf52840-sensor | 232,992 | 230,096 | -2,896 |
| nrf52840-router | 229,840 | 227,272 | -2,568 |
| nrf52833-sensor | 232,984 | 230,100 | -2,884 |
| nrf52840-ncp | 472,860 | 472,844 | -16 |
| efr32mg1-sensor | 179,316 | 179,336 | +20 |
| efr32mg1-ed | 162,252 | 162,264 | +12 |
| efr32mg21-sensor | 237,628 | 234,928 | -2,700 |
| efr32mg21-router | 389,564 | 386,120 | -3,444 |
| efr32mg22-sensor | 236,496 | 234,104 | -2,392 |
| efr32mg24-ncp | 476,668 | 476,652 | -16 |
| efr32mg24-router | 347,752 | 347,808 | +56 |
| zbt1-ed | 231,036 | 228,568 | -2,468 |
| zbt1-router | 389,440 | 386,088 | -3,352 |
| cc2340-sensor | 225,636 | 224,468 | -1,168 |
| phy6222-sensor | 141,436 | 141,432 | -4 |
| pb03f-ed | 198,100 | 197,148 | -952 |
| bl702-sensor | 228,046 | 228,046 | +0 |
| bl702-router | 313,902 | 313,902 | +0 |
| cc26x2-router | 284,204 | 284,224 | +20 |
| cc26x2-ncp | 469,544 | 469,548 | +4 |
| stm32wb5mm-router | 484,398 | 479,862 | -4,536 |
| nucleo-wb55-router | 423,338 | 419,202 | -4,136 |
| esp32c6-sensor | 793,452 | 789,136 | -4,316 |
| esp32h2-sensor | 584,896 | 580,624 | -4,272 |
| esp32c5-sensor | 684,642 | 680,250 | -4,392 |
| esp32h2-ncp | 845,654 | 843,876 | -1,778 |
| tlsr8258-sensor | 163,047 | 163,047 | +0 |
| tlsr8258-sensor-retention | 166,963 | 166,963 | +0 |
| tlsr8258-sensor-retention-10s | 166,975 | 166,975 | +0 |
| tlsr8258-router-core | 265,011 | 265,011 | +0 |
| tlsr8258-router | 292,561 | 292,561 | +0 |
| tlsr8258-ed | 161,756 | 161,756 | +0 |
| mg22-zrs-boot (`sed,zrs-boot`, 236,288 B loader slot) | did not link at that path length (FLASH overflow by 484 B) | 234,611 B signed image | slot margin 2,957 B |

Images that keep panic locations and `log` records save 1-4.5 KB. Images
whose panics carry no location (`-Zlocation-detail=none`: NCPs, CC26x2,
EFR32MG24, BL702; `immediate-abort`: PHY62x2; EFR32MG1 and TLSR8258, whose
panic handlers discard the location) change by -16 to +56 B: the changed
compiler flags give every crate new symbol hashes, which moves a few
`core::fmt` helpers in or out of line. All layout, retention, stack and slot
gates pass unchanged.

Size snapshots recorded before this date include the measuring machine's
absolute source paths.

## TLSR8258 tail merging (2026-10-04)

The production and radio-harness Cargo configurations (and, until its removal,
the lab's) explicitly enable
LLVM tail merging (`-enable-tail-merge=true`) with the pinned
`tc32-1.98.1-20261003-31a272` toolchain. This is a separate change from the
compiler-only comparison below; the initial compiler upgrade retained the
old disabled setting.

The macOS x86-64 rebuild with only this flag changed measured:

| image | tail merge off (`19db883`) | tail merge on | additional reduction | physical headroom |
|---|---:|---:|---:|---:|
| default SUSPEND sensor | 203,640 B | 195,688 B | 7,952 B | 263,064 B |
| LOW32K 250 ms proof | 206,904 B | 198,764 B | 8,140 B | 259,988 B |
| LOW32K 10 s proof | 206,908 B | 198,768 B | 8,140 B | 259,984 B |
| parent router | 300,116 B | 288,508 B | 11,608 B | 170,244 B |

The cumulative reduction from the old `tc32-45` builds is **32.4%** for the
default sensor and **33.8%** for the router. Production features, `opt-level=s`,
fat LTO, single codegen unit, linker layout, and all memory checks are unchanged.
Headroom is relative to the `0x70000` application boundary, not an OTA slot.
The LOW32K SVC stack reserve remains 8,448 B.

All four production variants, six lab modes, and the standalone radio harness
passed their local link/layout checks. These are build results, not exact-image
hardware qualification; no device was flashed. Actions builds the same Cargo
configurations, and its firmware cache key includes `.cargo/config.toml` files.

## TLSR8258 compiler comparison (2026-10-04)

The current pinned toolchain is
[`tc32-1.98.1-20261003-31a272`](https://github.com/modern-tc32/rust/releases/tag/tc32-1.98.1-20261003-31a272),
using LLVM 23.1.2. The initial compiler-only upgrade, before enabling tail
merging, used a controlled macOS x86-64 rebuild of the `df6e934`
firmware sources and locked dependencies:

| image | old `tc32-45` | new toolchain | reduction | new physical headroom |
|---|---:|---:|---:|---:|
| default SUSPEND sensor | 289,540 B | 203,640 B | 85,900 B (29.7%) | 255,112 B |
| LOW32K 250 ms proof | 294,444 B | 206,904 B | 87,540 B (29.7%) | 251,848 B |
| LOW32K 10 s proof | 294,448 B | 206,908 B | 87,540 B (29.7%) | 251,844 B |
| parent router | 436,072 B | 300,116 B | 135,956 B (31.2%) | 158,636 B |

These are complete raw binaries, including the unchanged fixed `.text`
placement at `0x8000`. The source, features, linker scripts, `opt-level=s`,
fat LTO, single codegen unit, and disabled tail merge were held constant:
no protocol functionality or memory safeguards were removed for this reduction.
Physical headroom is relative to the unchanged `0x70000` application boundary,
not a new regression budget or a promise of dual-slot OTA support.

All four production variants and the six lab modes plus the standalone radio
harness passed their local link/layout checks. This is build evidence, not
exact-image hardware validation; no device was flashed. The LOW32K SVC stack
reserve remains 8,448 B.

## Local image snapshots

This page is the single source of truth for recorded sizes; `BUILD.md` and the
README link here instead of duplicating tables. CI firmware jobs also upload
`*.size.json` measurements for the exact commit they built.

Baseline snapshot: **2026-09-06**.
The TLSR8258 parent-router, always-on nRF52840, CC2340 fallback,
and ESP32-C6/H2 rows were refreshed
**2026-09-10**. These are named local build snapshots, not the latest remote
CI results; unrefreshed rows do not describe the current working tree.
PHY6222, PHY6252 and PB-03F-Kit occupied-XIP measurements and the BL702 raw
image, and both EFR32 rows, were refreshed **2026-10-31** (local macOS
builds of `7d45e7e`).
The recorded parent router, all four ESP variants and the current EFR32MG1
image exceed the former regression budgets; those former budgets are no longer build
blockers. Both PHY62x2 variants fit their physical XIP slot.
Prior hardware evidence is not an exact-image HIL rerun unless
explicitly stated.

The reference column contains former, unenforced regression budgets except
for PHY6222, PHY6252, PB-03F-Kit and BL702, where it is the mandatory physical
limit (XIP slot, or the BL702 primary-slot application maximum).
The margin is reference minus measured bytes, not physical headroom for the
former-budget rows.

| image | measured | physical limit / former budget | margin vs reference | metric |
|---|---:|---:|---:|---|
| PHY6222 sensor | 135,680 | 187,104 | 51,424 | occupied XIP span |
| PHY6252 feature-selected sensor | 135,744 | 187,104 | 51,360 | occupied XIP span |
| PB-03F-Kit `pb03f-zigbee` (PHY6252) | 193,216 | 200,448 | 7,232 | occupied XIP span |
| BL702 sensor (OTA-capable) | 227,216 | 482,304 | 255,088 | raw binary |
| nRF52840 default / BME280 / SHT31 | 224,472 / 231,792 / 228,216 | 225,280 / 245,760 / 241,664 | 808 / 13,968 / 13,448 | raw binaries |
| nRF52840 always-on End Device | 231,280 | 253,952 | 22,672 | file-backed flash span |
| nRF52840 UF2 ProMicro / MDK / PCA10059 / DK | 222,968 / 222,848 / 224,536 / 224,552 | 237,568 each | 14,600 / 14,720 / 13,032 / 13,016 | linked images before UF2 |
| nRF52833 default / BME280 / SHT31 | 224,464 / 231,784 / 228,208 | 225,280 / 245,760 / 241,664 | 816 / 13,976 / 13,456 | raw binaries |
| EFR32MG1 sensor | 171,792 | 167,936 | -3,856 | raw binary; above former budget |
| EFR32MG21 sensor | 231,248 | 491,520 | 260,272 | raw binary from `0x4000`; app slot ends at the journal (`0x7C000`) |
| EFR32MG22 sensor | 231,528 | 507,904 | 276,376 | raw binary from `0x0`; app slot ends at the journal (`0x7C000`) |
| Home Assistant Connect ZBT-1 always-on End Device | 230,012 | 1,015,808 | 785,796 | raw binary from `0x4000`; app slot ends at the journal (`0xFC000`) |
| CC2340R5 pinned-SDK sensor (pre-static-task snapshot) | 223,536 | 225,280 | 1,744 | historical raw binary; not rebuilt |
| CC2340R5 fallback sensor | 213,160 | 225,280 | 12,120 | raw binary; radio firmware unavailable |
| ESP32-C6 sensor default / `light-sleep` | 381,056 / 392,080 | 368,640 each | -12,416 / -23,440 | application images; above former budget |
| ESP32-H2 sensor default / `light-sleep` | 365,920 / 376,640 | 356,352 each | -9,568 / -20,288 | application images; above former budget |
| TLSR8258 default / LOW32K 250 ms / LOW32K 10 s | 290,616 / 295,548 / 295,552 | 294,912 / 299,008 / 299,008 | 4,296 / 3,460 / 3,456 | raw binaries |
| TLSR8258 parent router | 436,072 | 430,080 | -5,992 | raw binary; above former budget |
| STM32WB5MM-DK router plain / all peripherals (default) | 388,482 / 449,602 | 864,256 each | 475,774 / 414,654 | raw binaries from `0x08000000`; the application slot ends at the settings journal (`0x080D3000`) |
| Nucleo-WB55 router GP-off / default (GP) | 391,682 / 419,394 | 847,872 each | 456,190 / 428,478 | raw binaries from `0x08000000`; the slot ends at the GP Proxy Table journal (`0x080CF000`) |
| WB55 USB dongle router GP-off / default (GP, USB CDC log) | 414,050 / 441,794 | 847,872 each | 433,822 / 406,078 | as above; without `usb-log` the GP image is 315,214 B of text+data, because no log formatting is linked |

The measurements use:

- `nightly-2026-03-23` for the workspace, nRF, BL702, CC2340, EFR32, and STM32WB;
- `nightly-2026-08-01` for ESP32 and PHY6222;
- `tc32-stage2-tc32-45` for TLSR8258.

These older snapshots use their listed compilers, not the current TC32 pin.
Compiler comparisons require holding source, features, and build flags constant,
as in the controlled TLSR8258 rebuild above.

The PHY62x2 measurements keep `nightly-2026-08-01` and the
existing product feature sets, with target-local identical-code folding and
the `immediate-abort` panic strategy (every panic site is a `udf` trap into
the halting `HardFault` handler instead of a `panic-halt` call with
arguments and `Location` records; this alone saves 3,328 B). They include the
R22/BDB/ZCL conformance and security fixes, which grew the image from
130,752 B to 135,520 B before size work. Both variants link and pass the
layout check locally on macOS. The growth from the October 6 figures
(132,576/132,544 B) to 138,624 B came mostly with the move to `SoftMacCore`
(about +6.2 KB; see "Phase B: PHY62x2" below); the slimmed core brought
them back to 135,680/135,744 B (see "PHY62x2 and TLSR8258 on the slimmed
core").

Additional artifacts and physical limits:

- BL702: overwrite-only loader at `0x2000..0x10000`, primary slot
  `0x10000..0x87000` (application maximum `0x75C00` = 482,304 B after the
  MCUboot header and trailer sector), secondary OTA slot `0x87000..0xFE000`;
  CI rejects a larger raw application.
- EFR32MG1's prior Zigbee OTA container was 162,538 B; it has not been
  regenerated for the current image. Resident Gecko bootloader assumed.
- EFR32MG21/MG22: no OTA packaging path.
- CC2340R5 physical application slot: 516,096 B.
- ESP32-C6 default/light merged flash: 446,592/457,616 B; H2: 431,456/442,176 B.
  OTA slot: 2,031,616 B each. Their regenerated version-1 Zigbee OTA containers
  are 381,122/392,146 B for C6 and 365,986/376,706 B for H2.
  These combined-fix images have host validation, not hardware execution
  evidence. Exceeding their former regression budgets no longer blocks builds;
  the physical OTA-slot and other validation checks still apply.
- The PHY6252 EVK image links within its physical XIP slot; its hardware
  path remains unverified. Only the PB-03F-Kit (PHY6252) has hardware
  evidence.
- TLSR8258 physical application boundary: 450,560 B (`0x6E000`) since
  2026-11-13, followed by the Green Power Proxy Table journal at `0x6E000`
  and the APS/child/security journals at `0x70000`/`0x72000`/`0x74000`.
  Older snapshots below were measured against the former 458,752 B
  (`0x70000`) boundary.

The TLSR8258 router's former 430,080 B (`0x69000`) regression budget replaced
the pre-R22 356,352 B baseline and was set above the earlier 427,776 B image.
The recorded 436,072 B image exceeded it by 5,992 B and failed that historical
gate. That artificial threshold is no longer enforced. The mandatory physical
458,752 B (`0x70000`) boundary and journals did not move: this snapshot has
22,680 B of physical headroom. The 28,672 B gap between the former budget and
the physical boundary was not a reserved partition. The existing TC32
toolchain linked the persistent-APS composition with its physical memory
assertions; removing the regression gate does not establish hardware acceptance.

## RAM and stack snapshot

| image | `.data` | `.bss` | static total | stack |
|---|---:|---:|---:|---:|
| PHY6222 / PHY6252 | 1,216 | 16,572 | 17,788 | 41,540 available |
| PB-03F-Kit `pb03f-zigbee` | 1,304 | 16,628 | 17,932 | 41,396 available |
| BL702 sensor | 592 | 16,592 | 17,184 | 15,360 reserved |
| EFR32MG1 | 288 | 15,056 | 15,344 | 16,400 available |
| EFR32MG21 | 336 | 14,600 | 14,936 | 50,424 available |
| EFR32MG22 | 336 | 14,600 | 14,936 | 17,656 available |
| nRF52840 always-on End Device | 88 | 18,444 | 18,532 | 242,588 available |
| CC2340R5 fallback | 16 | 17,428 | 17,444 | 19,420 available |
| ESP32-C6 default / `light-sleep` | 3,412 / 3,608 | 50,384 | 53,796 / 53,992 | 390,696 / 390,504 linked |
| ESP32-H2 default / `light-sleep` | 3,120 / 3,368 | 50,328 | 53,448 / 53,696 | 201,312 / 200,640 linked |
| TLSR8258 LOW32K fresh-root SVC (non-retained) | — | — | — | 24,576 linked |

ESP32 initialized data includes `.data.wifi` (80 B for C6, 84 B for H2);
the static totals exclude RAM-resident code. The always-on nRF52840 image
also reserves 1,024 B of `.uninit`, for 19,556 B total occupied SRAM.
Its 18,408 B and CC2340's 16,776 B main-task pools now use compiler-sized
static storage rather than the insufficient dynamic arena; both linkers
require at least 16 KiB of stack reserve. CC2340's old pinned-SDK RAM figure
is not a valid measurement of this new task allocation.
EFR32MG1 has exactly `0x7C00` bytes of usable SRAM and only 16 B of margin
above its 16 KiB stack gate. TLSR8258's retained SVC stack has 256 B above its 8 KiB
gate. These linked values are not runtime high-water measurements.

## Measurement versus physical limits

Every production build must retain:

- **size measurement** — reports the final artifact's bytes for comparison;
- **physical boundary checks** — prevent overlap with bootloader, security,
  child-table, factory, or OTA regions and preserve usable RAM and stack reserves.

There is no arbitrary regression-budget failure. A size report is not proof of
physical fit: product linker assertions, layout checks, and image/OTA
validation remain independent, mandatory checks.

## Green Power in router images (2026-11-13)

Every router image carries the Green Power Proxy Basic by default; the
`router-core` builds are the GP-off routers. The GP Proxy Basic costs
about 23.5 KB (TLSR8258) to 32.4 KB (ESP32-H2) of flash, 2.0–2.3 KB of
`.bss` and 16–48 B of static stack. The per-target table, limits and gates
are in [Green Power §4.1](./green-power.md). The `-router` rows of
`tools/mac-footprint-baseline.json` were refreshed with GP on, and
`-router-core` and STM32WB5MM-DK rows were added; the other rows are
unchanged.

The P-NUCLEO-WB55 rows (`nucleo-wb55-router`, `wb55-dongle-router` and
their `-core` variants) were added with the shared STM32WB router kit.
The DK rows were refreshed in the same change. Moving the DK's
composition into `apps/stm32wb-router` costs it about 2.1 KB of flash
and 32 B of `.bss`. That cost comes from code generation across the new
crate boundary (the outlined composition and memory-manager task); the
DK's behaviour is unchanged.

## Why the application model remains small

The shared applications use concrete generic capabilities:

- `NoStatus` removes status-only timing and indication paths;
- `NoOta` removes OTA only when the profile is statically non-OTA;
- `AlwaysOnEndDeviceApp` removes router and parent/child lifecycle;
- an end-device role removes router/parent maintenance;
- products drop unused peripheral tokens and let dead-code elimination remove
  their drivers.

`compact-single-endpoint` is a product-capacity feature, not a protocol or
role feature. It keeps two application-endpoint slots and four reporting
entries without removing Zigbee behavior. The EFR32MG1, PHY62x2 sensor, and
TLSR8258 sensor/router products currently select it, after profile-capacity
assertions.

There is no heap allocator or public trait-object application graph. One
internal pinned `dyn Future` outlining path controls TC32 code duplication
without allocating.

CI uses symbol gates in addition to byte counts. For example:

- sensor images must not contain parent/router maintenance;
- the nRF always-on End Device must contain neither routing/parent maintenance
  nor coordinator startup;
- hardware-AES products must contain the selected backend and no software
  fallback;
- Telink sensor/router images must preserve their role-specific partitions.

## MAC unification footprint baseline

Phase A of the MAC unification (all MAC logic in the shared `SoftMacCore`,
backends reduced to `RadioPhy`) was measured against commit `44d457c`, the
last commit before the core API changed. Every image that CI builds was
rebuilt with its CI toolchain, features and `--locked`, and then measured
with `tools/mac-footprint.py`:

```bash
python3 tools/mac-footprint.py build --keep-going --out target/mac-footprint/now
python3 tools/mac-footprint.py report --out target/mac-footprint/now \
    --json target/mac-footprint/now.json
python3 tools/mac-footprint.py compare tools/mac-footprint-baseline.json \
    target/mac-footprint/now.json
```

`tools/mac-footprint-baseline.json` is the post-Phase-A reference: the
"after" rows below. It is the gate for Phase B backend migrations.
`compare` exits non-zero if `flash`, `data`, `bss`, `pool`, `stack` or
`mac_chain` grows for any image. The other columns are informational, because
they move whenever the inliner shifts code between the MAC and the runtime.

Column meanings (the script's `--help` gives the full definitions):

- `flash`: file-backed allocated bytes.
- `pool`: the largest Embassy task pool or arena static, which holds the MAC
  futures.
- `stack`: the static worst-case direct-call stack.
- `mac_chain`: the deepest direct-call chain that executes `zigbee_mac::`
  code.
- `mac_stack`: the MAC call tree measured from MAC roots alone.
- `mac_frame`: the largest single MAC frame.

All stack figures are derived from function prologues in the linked ELF.
They are static bounds, not runtime high-water marks.

Frames too large for an immediate are allocated through the literal pool on
Thumb-1 (Cortex-M0+: CC2340, PHY62x2) and TC32 (TLSR8258):

```text
ldr  rN, [pc, #..]   @ .word 0xffffd044
add  sp, rN
```

The tool originally counted these frames as 0 B. It now reads the literal
and adds the frame; a non-negative literal marks the frame dynamic. Thumb-2
(nRF52, EFR32) uses immediates, so its rows are unaffected.

The corrected rows in `tools/mac-footprint-baseline.json` were raised by the
under-count. The `stack` and `mac_chain` values in the `44d457c` table below
are the old, under-counted values. Corrected values (bytes):

| image | `stack` | `mac_chain` | `mac_stack` | `mac_frame` |
|---|---:|---:|---:|---:|
| cc2340-sensor-fallback | 24,072 | 23,576 | 2,456 | 1,024 |
| pb03f-zigbee | 24,256 | 22,944 | 2,152 | 728 |
| phy6222-sensor | 24,312 | 22,912 | 1,984 | 728 |
| phy6252-sensor | 24,312 | 22,912 | 1,984 | 728 |
| tlsr8258-router | 47,424 | 37,376 | 2,992 | 2,192 |
| tlsr8258-sensor | 30,632 | 30,096 | 2,968 | 2,192 |
| tlsr8258-sensor-retention | 31,864 | 31,328 | 2,968 | 2,192 |
| tlsr8258-sensor-retention-10s | 31,864 | 31,328 | 2,968 | 2,192 |

The corrected TLSR8258 bounds exceed the linked SVC stacks (16 KiB for the
default image, 8,448 B for the retained fresh root). The deepest paths are in
persistence, not the MAC:

- router: `app::run` (12,240 B frame) → `activate_network` →
  `ApsTableJournal::store` → `ApsTableJournal::current` (13,136 B frame);
- retained sensor: `cold_run` → `record_failed_rejoin` →
  `SecurityStateJournal::store` → `ensure_replay_cache`.

These are static direct-call bounds and include paths that may not nest at
run time. They still need review against runtime stack high-water
measurements on hardware. The CC2340 bound (24,072 B) fits its 29,244 B
stack region, and PHY62x2 fits its 54,384 B.

RISC-V (BL702, ESP32) had the same gap. A frame larger than an `addi`
immediate (2 KiB) is built in a register:

```text
lui  aN, 0x2
addi aN, aN, -0x780
sub  sp, sp, aN
```

The tool used to mark that `sub` dynamic and count 0 B. It now tracks
`lui`/`li`/`addi` constants in the prologue and adds them on
`sub sp, sp, reg` (or a negative constant on `add sp, sp, reg`). Any other
write to the register forgets the constant. A stack switch that loads `sp`
itself (`auipc sp, ..`, esp-hal's stack-guard trap) stays dynamic.
`tools/test_mac_footprint.py` covers these cases. On the same ELFs, only the
`stack` and `mac_chain` of the five RISC-V rows changed; `nrf52840-sensor`,
`phy6222-sensor` and `tlsr8258-sensor` measure identically with the old and
new tool:

| image | `stack` | `mac_chain` | newly counted frame |
|---|---:|---:|---|
| bl702-sensor | 20,752 → 26,832 (+6,080) | 19,104 → 25,184 (+6,080) | `__sensor_task` 256 → 6,336 B |
| esp32c6-sensor | 29,840 → 36,112 (+6,272) | 24,448 → 30,720 (+6,272) | `main` 256 → 6,528 B |
| esp32c6-sensor-light-sleep | 30,080 → 36,336 (+6,256) | 24,688 → 30,944 (+6,256) | `main` |
| esp32h2-sensor | 29,840 → 36,112 (+6,272) | 24,448 → 30,720 (+6,272) | `main` |
| esp32h2-sensor-light-sleep | 30,080 → 36,336 (+6,256) | 24,688 → 30,944 (+6,256) | `main` |

These are measurement corrections, not firmware changes. The baseline rows
were raised to the corrected values. Earlier RISC-V `stack` and `mac_chain`
figures in this chapter, including the ESP32-C6/H2 and `44d457c` tables, are
the old, under-counted values.

The `esp32h2-router` and `esp32c6-router` rows were refreshed when the
WS2812 status LED (`status-led`, esp-hal RMT on GPIO8) became part of the
router build. The comparison is the router at master `5fdc5e5` against the
router with the LED, both measured with the current tool:

| image | `flash` | `data` | `bss` | `stack` | `mac_chain` |
|---|---:|---:|---:|---:|---:|
| esp32h2-router | +3,370 | +96 | +24 | −16 | −16 |
| esp32c6-router | +3,836 | +96 | +32 | −16 | −16 |

The two row updates were the only changes. The ESP32 ED, sensor and
light-sleep rows were left as they were. The sensor and thermometer images
are byte-identical to `5fdc5e5`, and the ED builds without the LED by
default. Those rows had already drifted from the baseline at `5fdc5e5`, so
`compare` still reports them until they are refreshed separately.

Moving the WS2812 encoder to the `zigbee-ws2812` crate (zigbee-rs-drivers)
and making the colour byte order a compile-time board constant took 6 B
of `flash` and `text` off both router rows; `data`, `bss`, `stack` and
`mac_chain` did not change. The sensor, thermometer, light-sleep and ED
images stayed byte-identical. The rows were refreshed again.

The CC2340 image uses
the fallback (no SDK) mode, because SDK mode cannot be built locally. The
PHY62x2 images were measured from the tree at `44d457c`.

Baseline (`44d457c`, bytes):

| image | `flash` | `data` | `bss` | `pool` | `stack` | `mac_chain` | `mac_stack` | `mac_frame` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| bl702-sensor | 228,782 | 0 | 16,592 | 16,388 | 25,168 | 24,304 | 1,872 | 1,008 |
| cc2340-sensor-fallback | 223,000 | 8 | 7,612 | 5,328 | 6,724 | 6,620 | 2,456 | 1,024 |
| efr32mg1-sensor | 171,796 | 0 | 15,056 | 6,928 | 27,892 | 26,156 | 1,332 | 584 |
| efr32mg21-sensor | 208,832 | 0 | 18,888 | 11,040 | 25,524 | 23,612 | 1,732 | 1,072 |
| esp32c6-sensor | 392,892 | 3,592 | 53,476 | 0 | 30,288 | 25,456 | 1,920 | 576 |
| esp32c6-sensor-light-sleep | 403,972 | 3,784 | 53,476 | 0 | 30,544 | 25,744 | 1,952 | 576 |
| esp32h2-sensor | 377,574 | 3,296 | 53,420 | 0 | 30,288 | 25,120 | 1,376 | 576 |
| esp32h2-sensor-light-sleep | 388,246 | 3,544 | 53,420 | 0 | 30,544 | 25,376 | 1,408 | 576 |
| nrf52833-sensor | 234,736 | 88 | 37,376 | 32,772 | 30,036 | 29,988 | 1,100 | 752 |
| nrf52833-sensor-bme280 | 243,200 | 88 | 37,376 | 32,772 | 30,316 | 30,268 | 1,100 | 752 |
| nrf52833-sensor-sht31 | 238,872 | 88 | 37,376 | 32,772 | 30,036 | 29,988 | 1,100 | 752 |
| nrf52840-router | 236,780 | 88 | 19,116 | 18,056 | 28,428 | 26,628 | 4,276 | 4,056 |
| nrf52840-sensor | 234,736 | 88 | 37,376 | 32,772 | 30,036 | 29,988 | 1,100 | 752 |
| nrf52840-sensor-bme280 | 243,200 | 88 | 37,376 | 32,772 | 30,316 | 30,268 | 1,100 | 752 |
| nrf52840-sensor-sht31 | 238,860 | 88 | 37,376 | 32,772 | 30,036 | 29,988 | 1,100 | 752 |
| nrf52840-sensor-uf2-dk | 234,916 | 88 | 37,376 | 32,772 | 30,028 | 29,980 | 1,100 | 752 |
| nrf52840-sensor-uf2-mdk | 233,396 | 88 | 37,376 | 32,772 | 30,012 | 29,964 | 1,100 | 752 |
| nrf52840-sensor-uf2-pca10059 | 234,872 | 88 | 37,376 | 32,772 | 30,028 | 29,980 | 1,100 | 752 |
| nrf52840-sensor-uf2-promicro | 233,556 | 88 | 37,376 | 32,772 | 30,012 | 29,964 | 1,100 | 752 |
| pb03f-zigbee | 190,840 | 0 | 16,628 | 16,388 | 9,516 | 8,508 | 2,152 | 728 |
| phy6222-sensor | 133,464 | 0 | 16,572 | 16,388 | 9,300 | 8,300 | 1,984 | 728 |
| phy6252-sensor | 133,448 | 0 | 16,572 | 16,388 | 9,300 | 8,300 | 1,984 | 728 |
| tlsr8258-router | 270,794 | 2,428 | 19,684 | 0 | 6,488 | 6,488 | 2,992 | 1,464 |
| tlsr8258-sensor | 169,287 | 2,156 | 9,816 | 0 | 9,244 | 9,244 | 2,968 | 752 |
| tlsr8258-sensor-retention | 172,495 | 2,156 | 12,284 | 0 | 9,220 | 9,220 | 2,968 | 752 |
| tlsr8258-sensor-retention-10s | 172,499 | 2,156 | 12,284 | 0 | 9,220 | 9,220 | 2,968 | 752 |

After the nRF migration to `SoftMacCore<NrfRadioPhy>`, the deletion of the
legacy `NrfMac` and `Bl702Mac`, and the addition of the offload and parent
hooks, only these images changed. Every other image is byte-identical in
these metrics.

| image | Δ `flash` | Δ `data` | Δ `bss` | Δ `pool` | Δ `stack` | Δ `mac_chain` |
|---|---:|---:|---:|---:|---:|---:|
| bl702-sensor | -1,540 | 0 | 0 | 0 | -496 | -496 |
| nrf52833-sensor | -556 | 0 | 0 | 0 | -2,720 | -5,236 |
| nrf52833-sensor-bme280 | -636 | 0 | 0 | 0 | -2,720 | -5,236 |
| nrf52833-sensor-sht31 | -468 | 0 | 0 | 0 | -2,720 | -5,236 |
| nrf52840-router | -636 | 0 | -256 | -256 | -16 | -4,620 |
| nrf52840-sensor | -552 | 0 | 0 | 0 | -2,720 | -5,236 |
| nrf52840-sensor-bme280 | -576 | 0 | 0 | 0 | -2,704 | -5,220 |
| nrf52840-sensor-sht31 | -352 | 0 | 0 | 0 | -2,712 | -5,228 |
| nrf52840-sensor-uf2-dk | -668 | 0 | 0 | 0 | -2,720 | -5,236 |
| nrf52840-sensor-uf2-mdk | -624 | 0 | 0 | 0 | -2,704 | -5,220 |
| nrf52840-sensor-uf2-pca10059 | -672 | 0 | 0 | 0 | -2,720 | -5,236 |
| nrf52840-sensor-uf2-promicro | -724 | 0 | 0 | 0 | -2,704 | -5,220 |

The nRF sensor `mac_stack` rose by 884 B and `mac_code` by about 3.8 KB, while
`flash` and `mac_chain` fell. Two effects explain this:

- `mlme_poll` is no longer inlined into its runtime caller, so it now counts
  as a MAC root, even though the real MAC call chain shrank by 5.2 KB.
- The removed bytes were legacy `log::info!` format strings and their
  formatting code.

The nRF main-task future, measured with `-Z print-type-sizes`, shrank from
18,648 B to 18,632 B on the sensor and from 18,024 B to 17,768 B on the router.

### Core slimming before Phase B

Before the remaining backends were ported, `SoftMacCore` itself was slimmed
so that a port does not have to pay for the core's generality. The changes:

- The transmit path is selected by the `RadioPhy::Tx` marker type, so each
  future has the exact size of the one path that is compiled.
- One synchronous-classifying `listen` loop serves every receive window.
  No future holds a received frame across an await.
- The association, leave and start paths write PIB fields directly instead
  of going through the generic `MacPib::set`.
- By-value requests are captured once (`fn -> impl Future { async move }`),
  not twice as with `async fn`.
- Retained frames use a byte-indexed ring instead of `heapless::Deque`.
- The transmit and CSMA paths use the same `async move` form.
- `RadioPhy::receive` writes straight into the next retained-RX slot. No
  receive future carries its own 132-byte frame buffer.

Measured against `157d189`, both trees built in directories with
equal-length paths (bytes):

| image | Δ `flash` | Δ `data` | Δ `bss` | Δ `pool` | Δ `stack` | Δ `mac_chain` | Δ `mac_code` | Δ `mac_frame` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| bl702-sensor | -6,400 | 0 | 0 | 0 | -3,920 | -4,704 | -4,308 | -416 |
| nrf52833-sensor | -7,068 | 0 | 0 | 0 | -64 | -1,764 | -4,270 | -384 |
| nrf52833-sensor-bme280 | -7,288 | 0 | 0 | 0 | -56 | -1,756 | -4,270 | -384 |
| nrf52833-sensor-sht31 | -7,032 | 0 | 0 | 0 | -64 | -1,764 | -4,270 | -384 |
| nrf52840-router | -7,680 | 0 | -216 | -216 | -64 | -2,560 | -4,704 | -744 |
| nrf52840-sensor | -7,072 | 0 | 0 | 0 | -64 | -1,764 | -4,270 | -384 |
| nrf52840-sensor-bme280 | -7,332 | 0 | 0 | 0 | -72 | -1,772 | -4,270 | -384 |
| nrf52840-sensor-sht31 | -7,132 | 0 | 0 | 0 | -72 | -1,772 | -4,270 | -384 |
| nrf52840-sensor-uf2-dk | -7,068 | 0 | 0 | 0 | -64 | -1,764 | -4,270 | -384 |
| nrf52840-sensor-uf2-mdk | -7,028 | 0 | 0 | 0 | -64 | -1,764 | -4,270 | -384 |
| nrf52840-sensor-uf2-pca10059 | -7,064 | 0 | 0 | 0 | -64 | -1,764 | -4,270 | -384 |
| nrf52840-sensor-uf2-promicro | -7,024 | 0 | 0 | 0 | -64 | -1,764 | -4,270 | -384 |

The images that do not use the core (CC2340, EFR32, ESP32, PHY62x2,
TLSR8258) have no source change in their backends. Built in the same
directory, PHY62x2 and TLSR8258 are byte-identical in every metric.

The others move by LTO codegen noise inside the shared `zigbee-mac` crate:

- `cc2340-sensor-fallback`: `flash` +52 and `mac_code` +28
  (`Cc2340Driver::transmit_frame` and the grouping of `Debug` impls).
- `efr32mg1-sensor`: `flash` +4 and `mac_chain` +40, but not the
  worst-case `stack`. In `nlme_network_discovery`, the instructions are
  identical; only the stack slots are packed differently.
- `efr32mg21-sensor`: `flash` +4.
- The four ESP32 images: `flash` -122.

The noise disappears when those backends move onto the core.

The nRF `stack` worst case is the main task's start-up chain
(`DeviceBuilder::assemble`). That chain runs no MAC code, so the nRF MAC
savings show up in `mac_chain`. MAC future and struct sizes on nRF52840
(`-Z print-type-sizes`, bytes):

| future | `157d189` | slim |
|---|---:|---:|
| `mlme_scan` | 1,000 | 992 |
| `mcps_data` | 608 | 416 |
| `mlme_associate` | 592 | 344 |
| `mlme_disassociate` | 472 | 320 |
| `mlme_poll` / `mlme_poll_timeout` | 440 / 464 | 344 |
| `mcps_data_indication` | 352 | 272 |
| `SoftMacCore` struct (`RX` = 8) | 1,252 | 1,240 |

Each of these futures is 8 B larger than in the first slim measurement.
`mac_chain`, which includes the PHY receive future, still fell after
receive-into-slot: by 800 B on BL702, whose receive future no longer
holds a frame of its own, and by 524 B on the nRF router. On the backends
ported temporarily for measurement (EFR32MG1/MG21, TLSR8258 router),
`mac_chain` fell by a further 376–608 B. nRF sensor `flash` rose by about
100 B against the previous slim state; it is still about 7 KB below
`157d189`.

`tools/mac-footprint-baseline.json` rows for these images were lowered by
the measured deltas.

Path dependence: building the same source in a directory with a different
path changes `flash` by roughly 100–250 B (panic location strings). The
codegen noise from crate hashes adds a few tens of bytes, and up to about
200 B. Always measure the parent commit in the same directory, or one with
a path of equal length, before applying the zero-growth rule.

### Phase B: PHY62x2 (approved flash exception)

`zigbee-mac/src/phy6222` now runs on `SoftMacCore<Phy6222RadioPhy>`. Its own
scan, association, poll, CSMA-CA and retry code is gone; the driver and its
SRAM interrupt ACK remain. Deltas against `157d189`, measured in the same
tree:

| image | Δ `flash` | Δ `data` | Δ `bss` | Δ `pool` | Δ `stack` | Δ `mac_chain` |
|---|---:|---:|---:|---:|---:|---:|
| pb03f-zigbee | +6,388 | 0 | 0 | 0 | -4,372 | -4,348 |
| phy6222-sensor | +6,156 | 0 | 0 | 0 | -4,380 | -4,116 |
| phy6252-sensor | +6,176 | 0 | 0 | 0 | -4,380 | -4,116 |

The flash growth breaks the "no growth" gate. It was approved for PHY62x2
only, because the shared core's general paths (`collect_beacons`,
`MacPib::set`, association, `mlme_poll` with the two-pass short/extended
poll) replace the smaller, PHY-specific legacy MAC. In exchange, the static
stack bound falls by about 4.3 KB. `tools/mac-footprint-baseline.json`
carries the new PHY62x2 rows; every other row is unchanged. `pb03f-zigbee`
(196,320 B of XIP) no longer fit the 196,352 B slot with margin, so the
PB-03F slot grew by one 4 KiB sector, to `0x10100..0x40FFF` (200,448 B); the
reserved OTA staging area shrank to `0x41000..0x7DFFF` (244 KiB, still larger
than the slot). The EVK images use 138,624 B of their unchanged 187,104 B
XIP span.

### Phase B: TLSR8258 sensors

The three TLSR8258 sensor images moved to
`SoftMacCore<TelinkRadioPhy, EndDevice>` with full TX offload (now `type Tx = FullTx`): the HAL runs
CSMA-CA with the PIB parameters, the transmission and the Imm-Ack wait in one
radio operation, and the turnaround-critical ACK stays in the HAL
RX-completion path. The router stays on the legacy `TelinkRouterMac`
(`telink-legacy-router` feature), which the sensors no longer link. Measured
against `157d189`:

| image | `flash` | `data` | `bss` | `pool` | `stack` | `mac_chain` | `mac_stack` | `mac_frame` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| tlsr8258-router | 270,790 (-4) | 2,428 (0) | 19,684 (0) | 0 | 6,488 (0) | 6,488 (0) | 2,992 (0) | 1,464 (0) |
| tlsr8258-sensor | 167,671 (-1,616) | 2,156 (0) | 8,384 (-1,432) | 0 | 4,680 (-4,564) | 4,088 (-5,156) | 1,832 (-1,136) | 896 (+144) |
| tlsr8258-sensor-retention | 171,015 (-1,480) | 2,156 (0) | 10,852 (-1,432) | 0 | 4,656 (-4,564) | 4,064 (-5,156) | 1,832 (-1,136) | 896 (+144) |
| tlsr8258-sensor-retention-10s | 171,019 (-1,480) | 2,156 (0) | 10,852 (-1,432) | 0 | 4,656 (-4,564) | 4,064 (-5,156) | 1,832 (-1,136) | 896 (+144) |

The retained LOW32K SVC stack reservation is unchanged at 8,448 B; the static
worst-case stack under it fell by 4,564 B. The `.bss` saving is the legacy
MAC's data-indication, command-event and association queues, which the
end-device core does not need.

A full router port onto `SoftMacCore<TelinkRadioPhy, Parent<8, 8, 1>>` was
measured at 272,340 B (+1,546) and rejected by the gate. The added
`RadioPhy::set_rx_on_when_idle` hook is zero-cost elsewhere: `bl702-sensor`
is byte-identical, and `nrf52840-sensor` and `nrf52840-router` differ only
in 20 bytes of panic-location line numbers.

The `stack`, `mac_chain`, `mac_stack` and `mac_frame` columns of the two
Phase B sections above come from the tool before it counted literal-pool
stack frames (see "Core slimming before Phase B"). They are not comparable with
the corrected rows below or in `tools/mac-footprint-baseline.json`.

### PHY62x2 and TLSR8258 on the slimmed core

PHY62x2 (`type Tx = AckWaitTx`; the SRAM interrupt Imm-Ack path is
unchanged) and the TLSR8258 sensors (`type Tx = FullTx`) moved to the
slimmed `RadioPhy` API with in-place `receive`. The PHY62x2 composition
roots now build the MAC and the device in a non-inlined `build_device`
function. In `async main`, the `SoftMacCore` value, its `Result` and the
builder were temporaries in the Embassy main task's poll frame, which stays
live under the whole stack chain (2,512 B; 1,504 B with the helper).

Deltas against master `28b1803`, both measured with the corrected tool in
directories with equal-length paths:

| image | `flash` | `data` | `bss` | `pool` | `stack` | `mac_chain` | `mac_code` |
|---|---:|---:|---:|---:|---:|---:|---:|
| pb03f-zigbee | 194,244 (-3,136) | 0 (0) | 16,628 (0) | 16,388 (0) | 24,152 (-2,904) | 22,224 (-3,720) | 10,174 (-2,410) |
| phy6222-sensor | 136,688 (-2,940) | 0 (0) | 16,572 (0) | 16,388 (0) | 24,072 (-2,888) | 22,192 (-3,824) | 9,938 (-2,442) |
| phy6252-sensor | 136,776 (-2,852) | 0 (0) | 16,572 (0) | 16,388 (0) | 24,072 (-2,896) | 22,192 (-3,832) | 9,938 (-2,442) |
| tlsr8258-router | 270,790 (0) | 2,428 (0) | 19,684 (0) | 0 (0) | 47,424 (0) | 37,376 (0) | 18,016 (0) |
| tlsr8258-sensor | 161,355 (-6,316) | 2,156 (0) | 8,368 (-16) | 0 (0) | 30,360 (-3,696) | 29,424 (-4,184) | 9,560 (-3,136) |
| tlsr8258-sensor-retention | 164,579 (-6,436) | 2,156 (0) | 10,836 (-16) | 0 (0) | 29,768 (-3,696) | 28,824 (-4,192) | 9,528 (-3,128) |
| tlsr8258-sensor-retention-10s | 164,583 (-6,436) | 2,156 (0) | 10,836 (-16) | 0 (0) | 29,776 (-3,688) | 28,824 (-4,192) | 9,528 (-3,128) |

Against the legacy, hand-written MACs (`157d189` rows, corrected tool),
master's ports had grown `stack`/`mac_chain` by +2.6–2.8 KB/+3.0–3.1 KB
(PHY62x2) and +1.6–3.4 KB/+1.7–3.5 KB (TLSR8258 sensors). With the slimmed core
every one of these images is now below the legacy MAC on both:

| image | Δ `flash` | Δ `bss` | Δ `stack` | Δ `mac_chain` |
|---|---:|---:|---:|---:|
| pb03f-zigbee | +3,404 | 0 | -104 | -720 |
| phy6222-sensor | +3,224 | 0 | -240 | -720 |
| phy6252-sensor | +3,328 | 0 | -240 | -720 |
| tlsr8258-sensor | -7,932 | -1,448 | -272 | -672 |
| tlsr8258-sensor-retention | -7,916 | -1,448 | -2,096 | -2,504 |
| tlsr8258-sensor-retention-10s | -7,916 | -1,448 | -2,088 | -2,504 |

The remaining PHY62x2 flash growth is about half of the approved
+6.2–6.5 KB exception. Occupied XIP spans: PHY6222 135,680 B, PHY6252
135,744 B (of 187,104 B), `pb03f-zigbee` 193,216 B (of 200,448 B). The
TLSR8258 raw binaries are 190,284 B (default), 193,404 B (LOW32K 250 ms) and
193,408 B (LOW32K 10 s); the retention image still links one
`tlsr8258_rt::block_on` monomorph. `tools/mac-footprint-baseline.json`
carries these PHY62x2/TLSR8258 rows. The new-API paths are build- and
layout-checked only; the PB-03F hardware evidence predates them.

### Phase B: TLSR8258 router on the parent role

The router moved from the hand-written `TelinkRouterMac` to
`SoftMacCore<TelinkRadioPhy, Parent<8, 8, 0>>`, eight retained data frames
like the old MAC's data-indication queue. The `telink-legacy-router` feature
and `zigbee-mac/src/telink/legacy.rs` (3,609 lines) were removed. The core's
pending-transaction table has capacity 0, because the HAL's ISR ACK path
already owns the Frame Pending source-match table.

The router and sensor composition roots now build the device in a
non-inlined `build_device` helper, as on PHY62x2. When the router's MAC was a
temporary of `run()`, eight retained frames cost 512 B more stack than four;
with the helper the MAC lives only in the device's static slot.
`install_aes_engine` is `#[inline(never)]` because the CI symbol gate checks
for it.

Deltas against master `5fc933a`, measured with the corrected tool in
directories with equal-length paths:

| image | `flash` | `data` | `bss` | `pool` | `stack` | `mac_chain` | `mac_code` | `mac_stack` | `mac_frame` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| tlsr8258-router | 265,288 (-5,502) | 2,428 (0) | 19,124 (-560) | 0 (0) | 45,712 (-1,712) | 35,008 (-2,368) | 15,924 (-2,092) | 1,720 (-1,272) | 768 (-1,424) |
| tlsr8258-sensor | 161,287 (-68) | 2,156 (0) | 8,368 (0) | 0 (0) | 29,656 (-704) | 28,720 (-704) | 9,560 (0) | 1,392 (0) | 480 (0) |
| tlsr8258-sensor-retention | 164,511 (-68) | 2,156 (0) | 10,836 (0) | 0 (0) | 28,240 (-1,528) | 27,304 (-1,520) | 9,528 (0) | 1,392 (0) | 480 (0) |
| tlsr8258-sensor-retention-10s | 164,515 (-68) | 2,156 (0) | 10,836 (0) | 0 (0) | 28,240 (-1,536) | 27,304 (-1,520) | 9,528 (0) | 1,392 (0) | 480 (0) |

Master's router row equals the `157d189` hand-written-MAC row, so the router
deltas are also its deltas against the legacy MAC. `tools/mac-footprint-baseline.json`
carries these rows. The shared-core router is build-, layout- and
symbol-checked only.

### Phase B: CC2340R5

`zigbee-mac/src/cc2340` now runs on `SoftMacCore<Cc2340RadioPhy, EndDevice>`
with `type Tx = AckWaitTx`. The PBE does one CCA, the transmission and the
Imm-Ack wait; the core keeps the CSMA-CA backoffs and the retries. The
bespoke `Cc2340Mac` is gone, including its scan, association, poll, CSMA-CA,
retry and retained-frame code. Received frames are decoded straight from the
RX FIFO registers into the core's retained-RX slot, with no intermediate
word buffer.

The composition root builds the PHY, the MAC and the device in a non-inlined
`build_device`. That cuts the SDK image's Embassy main-task poll frame from
4,768 B to 1,568 B. `Cc2340RadioPhy::initialize_radio` checks firmware
availability before the driver's runtime state. This keeps the fallback
image's unconditional `FirmwareUnavailable` visible to the optimizer, so
the unreachable 11.8 KB `DEVICE_STORAGE` is still dropped from that image.

Both images were measured with the corrected tool against master `5fc933a`,
in the same directory. SDK mode used the CI-pinned TI SDK commit
`68ca021`.

| image | `flash` | `data` | `bss` | `pool` | `stack` | `mac_chain` | `mac_code` |
|---|---:|---:|---:|---:|---:|---:|---:|
| cc2340-sensor-fallback | 221,224 (-1,924) | 8 (0) | 7,540 (-72) | 5,256 (-72) | 22,448 (-1,624) | 21,704 (-1,288) | 13,792 (+1,034) |
| cc2340-sensor-sdk | 241,256 (-1,692) | 8 (0) | 19,380 (-120) | 5,256 (-72) | 22,592 (-4,832) | 21,848 (-4,504) | 16,816 (+1,318) |

Notes on the table:

- **SDK `pool`:** on master, the tool reported the main task's
  `DEVICE_STORAGE` (11,888 B) as the SDK image's pool. Here the delta
  compares the Embassy main-task pool with itself. `DEVICE_STORAGE` itself
  fell to 11,824 B.
- **`mac_code`:** this grows because the generic core paths replace the
  smaller CC2340-specific MAC. Total flash still falls.
- **SDK raw binary:** 241,256 B of the 516,096 B application slot.
- **Validation:** the port is build-, layout- and host-tested only.
  No CC2340 hardware run has been done with it.

### Phase B: ESP32-C6/H2

`zigbee-mac/src/esp` now runs on `SoftMacCore<EspRadioPhy, EndDevice>`
(`EspSoftMac`) with `type Tx = AckWaitTx`. esp-radio 0.17 transmits raw
frames and auto-ACKs received ones, but has no usable CCA or retry engine,
so the core does the CSMA-CA backoffs and retries, and the PHY waits for the
Imm-Ack. The bespoke `EspMac` (`esp/driver.rs`) is gone, including its scan,
association, poll, CSMA-CA, retry code and its copies of `frames.rs` helpers.
The 10 dBm default uses `RadioPhy::DEFAULT_TX_POWER_DBM`. Light sleep goes
through `SoftMacCore::sleep`/`wake`.

The stack fix is in the composition roots. A non-inlined `build_mac` builds
the PHY and the MAC. A non-inlined `build_device` builds the device straight
into its `StaticCell` with `DeviceBuilder::build_into(DEVICE.uninit())`.
`build_into` matters most: `DEVICE.init(builder.build())` kept a
13,960 B device temporary next to the 3,600 B builder in one 23 KB frame.

The first port also grew `.data` by 48–184 B. On ESP the linker places
`.Lswitch.table` jump tables, used by `Debug` formatting, in `.data`, so
every new `{:?}` or `expect` on `MacError` costs about 64 B of RAM. The
port avoids them: `let Ok(..) else { panic!(..) }`, a payload-free
`WakeError::RadioWake`, and a veto log that does not format the error (the
PHY already logs the reason).

All four images were measured against master `acd6aa8`, built from an
equal-length path:

| image | `flash` | `data` | `bss` | `pool` | `stack` | `mac_chain` | `mac_code` |
|---|---:|---:|---:|---:|---:|---:|---:|
| esp32c6-sensor | 390,516 (-2,408) | 3,512 (-80) | 53,124 (-352) | 0 (0) | 29,840 (-448) | 24,448 (-1,008) | 12,612 (+1,558) |
| esp32c6-sensor-light-sleep | 401,036 (-2,972) | 3,712 (-72) | 53,124 (-352) | 0 (0) | 30,080 (-464) | 24,688 (-1,056) | 12,470 (+1,564) |
| esp32h2-sensor | 374,970 (-2,618) | 3,216 (-80) | 53,068 (-352) | 0 (0) | 29,840 (-448) | 24,448 (-672) | 12,610 (+1,556) |
| esp32h2-sensor-light-sleep | 385,204 (-3,056) | 3,472 (-72) | 53,068 (-352) | 0 (0) | 30,080 (-464) | 24,688 (-688) | 12,468 (+1,562) |

Notes on the table:

- **True stack:** the `stack` and `mac_chain` columns were measured before
  the RISC-V fix described above. Counting the `lui`/`addi`/`sub sp, sp, aN`
  frames gives a worst-path `stack` of 60,448 / 60,432 / 60,448 / 60,416 B on master
  and 36,112 / 36,336 / 36,112 / 36,336 B here (about -24 KB). It also gives a
  `mac_chain` of 50,976 / 51,248 / 50,640 / 50,864 B on master and
  30,720 / 30,944 / 30,720 / 30,944 B here.
- **`mac_stack`/`mac_frame`:** these diagnostic columns grow by about
  5.2 KB. That is `EspRadioPhy::into_soft_mac`'s init-only frame. It runs
  once, below `build_mac`, and is not on the worst path. On master the same
  work was inlined into `main` and not attributed to `zigbee_mac`.
- **`mac_code`:** this grows because the generic core paths replace the
  smaller ESP-specific MAC. Total flash still falls.
- **Validation:** the port is build-, layout-, symbol- and host-tested only.
  No ESP hardware run has been done with it.

### Core: poll listen bounded by the caller's timeout

`SoftMacCore::poll_within` now checks the deadline after each Data Request
and listens for the poll response for at most
`POLL_RESPONSE_WAIT_US.min(remaining)`. Before, it listened for the full
window and discarded a late result afterwards. A late frame is no longer
consumed and dropped; it stays queued (or with the radio) for the next
receive. The pass flag was folded into `short_source == has_short_source`,
which pays for the extra comparison. Every on-core image was rebuilt from
the same path at `8ca6514` (sources identical to `d8bf8bc`) and with the
change, and both were reported with the `d8bf8bc` tool:

| image | `flash` | `data` | `bss` | `pool` | `stack` | `mac_chain` |
|---|---:|---:|---:|---:|---:|---:|
| bl702-sensor | -28 | 0 | 0 | 0 | 0 | 0 |
| cc2340-sensor-fallback | -4 | 0 | 0 | 0 | 0 | 0 |
| esp32c6/h2-sensor (4 images) | -56 | 0 | 0 | 0 | 0 | 0 |
| nrf52833/840 (12 images) | -28 | 0 | 0 | 0 | 0 | 0 |
| pb03f-zigbee, phy6222-sensor, phy6252-sensor | 0 | 0 | 0 | 0 | 0 | 0 |
| tlsr8258-router | -36 | 0 | 0 | 0 | 0 | 0 |
| tlsr8258-sensor (3 images) | -92 | 0 | 0 | 0 | 0 | 0 |

`mac_stack` falls by 96–136 B on bl702, cc2340, the nRF sensors and the
TLSR8258 sensors (smaller `poll_within` frame). The worst-path `stack` is
unchanged.

### Phase B: EFR32MG1 (approved flash exception)

`zigbee-mac/src/efr32` now runs on the shared core:
`Efr32Mac` is a plain alias of
`SoftMacCore<Efr32RadioPhy, EndDevice, 1>`, with `type Tx = AckWaitTx`. The
driver's FRC IRQ still sends the Imm-Ack in software, so the PHY reports
`hardware_auto_ack`. `POLL_RESPONSE_WAIT_US` is 1.5 s and
`POLL_EXTENDED_FALLBACK` is on, which keeps the EmberZNet two-pass poll.
`receive` writes into the core's retained-RX slot in place. One retained-RX
slot matches the legacy single association-frame buffer.

The legacy backend's own scan, association, poll, CSMA-CA, retry, PIB and
address-filter code and its copies of `frames.rs` helpers are deleted
(`efr32/mod.rs` +302/−1,488, `driver.rs` +101/−160). The example
builds the device in a non-inlined `build_device` outside the async `main`.

`efr32mg1-sensor` against master `8ca6514` (MG1 sources identical to
`d8bf8bc`), built from the same path and reported with the `d8bf8bc` tool,
including the core poll change above:

| metric | master | `SoftMacCore` | delta |
|---|---:|---:|---:|
| `flash` | 171,800 | 174,084 | +2,284 |
| `data` | 0 | 0 | 0 |
| `bss` | 15,056 | 14,736 | −320 |
| `pool` | 6,928 | 2,800 | −4,128 |
| `stack` | 27,892 | 27,564 | −328 |
| `mac_chain` | 26,196 | 26,044 | −152 |
| `mac_code` | 6,759 | 9,559 | +2,800 |
| `mac_stack` | 1,332 | 688 | −644 |
| linked stack (`check-layout.sh`) | 16,400 | 16,720 | +320 |

The user approved the `flash` growth in exchange for the lower `stack`,
`bss`, `pool` and `mac_chain`. It comes from the generic core, which is
larger than the hand-written MG1 paths: `listen` (about 2.3 KB),
`AckWaitTx` transmit (about 0.9 KB), `poll_within` (about 0.7 KB) and PIB
get/set (about 0.8 KB). The image still ends at `0x2E804`, well below the
native NVM3 region at `0x3A000`. The stack gate margin grows from 16 B to
336 B.

Behaviour changes:

- `mlme_poll_timeout` is no longer timer-cancelled. The core cuts the
  response window at the deadline. A late indirect frame that the FRC IRQ
  has already acknowledged stays in the driver's RX buffer for the next
  `receive` instead of being dropped. The Data Request transmit is not
  cancelled (see the porting guide's known gaps).
- An RX CRC error restarts the receiver.
- `macDSN`/`macBSN` start at 0, as before. Non-ACK frames heard during the
  1.5 ms Imm-Ack wait are still dropped.
- The diagnostic `Efr32Mac::cca_snapshot`/`scan_diagnostics` accessors, the
  driver's CCA sample ring and the backend's `log` lines (the IEEE at
  start-up and the fallback-EUI-64 warning) are removed. The example's
  `AES_KAT_PASS ieee=` RTT line and
  `Efr32RadioPhy::software_ack_snapshot` remain.

Validation: build-, layout- (`check-layout.sh`, `verify-layout.py`),
symbol- and host-tested only. No EFR32 hardware run has been done with it.

### Composition roots: in-place device on BL702 and nRF52

The nRF52 examples (`nrf52840-sensor`, `nrf52833-sensor`,
`nrf52840-sensor-uf2`, `nrf52840-router`) and `bl702-sensor` now assemble the
device in a non-inlined generic `build_device` with
`DeviceBuilder::build_into(slot)`. The worst nRF path ran from the Embassy
main-task poll through `DeviceBuilder::assemble::<EndDevice>`, a 24,064 B
frame that only existed because `build()` returns the device by value.

The slot is a `MaybeUninit` local of the task future, not a `StaticCell`. On
nRF the executor's task arena (`task-arena-size-32768`) is a fixed static, so
a `StaticCell` would add `.bss`. On BL702 the task pool is the future's size,
and the future already held the device. With the local slot, `bss` and
`pool` stay the same.

On the sensors, a non-inlined `build_profile` also builds the product
profile into a future-local slot, so its cluster tables are no longer
assembled in the task's poll frame. On BL702 that frame shrank from
6,336 B to 1,408 B. BL702 also gets a non-inlined `build_mac` (RF init,
TX power, AES self-test, `SoftMacCore::new`). The router's profile is small,
so `build_profile` saves no stack there and was left out.

Measured against master `d8bf8bc`, built from an equal-length path:

| image | `flash` | `data` | `bss` | `pool` | `stack` | `mac_chain` |
|---|---:|---:|---:|---:|---:|---:|
| bl702-sensor | 219,978 (-832) | 0 (0) | 16,590 (-2) | 16,388 (0) | 21,872 (-4,960) | 20,224 (-4,960) |
| nrf52840-router | 228,100 (-196) | 88 (0) | 18,644 (0) | 17,584 (0) | 18,984 (-9,364) | 18,104 (-1,344) |
| nrf52840-sensor | 226,700 (-400) | 88 (0) | 37,376 (0) | 32,772 (0) | 23,568 (-3,684) | 22,436 (-552) |
| nrf52840-sensor-bme280 | 234,964 (-308) | 88 (0) | 37,376 (0) | 32,772 (0) | 23,584 (-3,956) | 22,452 (-824) |
| nrf52840-sensor-sht31 | 230,912 (-452) | 88 (0) | 37,376 (0) | 32,772 (0) | 23,568 (-3,684) | 22,436 (-552) |
| nrf52833-sensor | 226,696 (-260) | 88 (0) | 37,376 (0) | 32,772 (0) | 23,568 (-3,684) | 22,436 (-552) |
| nrf52833-sensor-bme280 | 234,968 (-168) | 88 (0) | 37,376 (0) | 32,772 (0) | 23,584 (-3,956) | 22,452 (-824) |
| nrf52833-sensor-sht31 | 230,916 (-308) | 88 (0) | 37,376 (0) | 32,772 (0) | 23,568 (-3,684) | 22,436 (-552) |
| nrf52840-sensor-uf2-dk | 226,764 (-400) | 88 (0) | 37,376 (0) | 32,772 (0) | 23,560 (-3,684) | 22,428 (-552) |
| nrf52840-sensor-uf2-mdk | 225,260 (-460) | 88 (0) | 37,376 (0) | 32,772 (0) | 23,560 (-3,684) | 22,428 (-552) |
| nrf52840-sensor-uf2-pca10059 | 226,672 (-448) | 88 (0) | 37,376 (0) | 32,772 (0) | 23,560 (-3,684) | 22,428 (-552) |
| nrf52840-sensor-uf2-promicro | 225,372 (-412) | 88 (0) | 37,376 (0) | 32,772 (0) | 23,560 (-3,684) | 22,428 (-552) |

`mac_stack` and `mac_frame` are unchanged on every image. `mac_code` falls by
736 B on BL702, which no longer inlines PHY bring-up into the task, and is
unchanged on nRF. The baseline JSON keeps its originally recorded values with
these deltas applied. The change is build-, layout- and symbol-tested only;
no BL702 or nRF52 hardware run has been done with it.

### Phase B: EFR32 Series 2 (approved flash exception)

`zigbee-mac/src/efr32s2` was replaced. The old `Efr32s2Mac` carried
Series 1 register values and had never run. The new
`Efr32s2SoftMac = SoftMacCore<Efr32s2RadioPhy>` sits on the pure-Rust
`efr32s2-hal` radio (see the EFR32 platform guide). The MG21 example takes
time from the RTCC and sleeps in EM2 instead of SysTick idle. It now shares
its composition with the new `efr32mg22-sensor`.

All 26 master images were rebuilt from the same path at `273cd92` and on the
branch. Every image except `efr32mg21-sensor` is byte-identical in every
metric. `efr32mg22-sensor` is new.

| metric | `efr32mg21-sensor` master | Series 2 | delta | `efr32mg22-sensor` |
|---|---:|---:|---:|---:|
| `flash` | 208,960 | 229,088 | +20,128 | 231,052 |
| `text` | 177,052 | 187,052 | +10,000 | 187,864 |
| `bss` | 18,888 | 14,600 | −4,288 | 14,600 |
| `pool` | 11,040 | 2,744 | −8,296 | 2,744 |
| `mac_code` | 6,903 | 8,180 | +1,277 | 8,404 |
| `stack` | 25,524 | 20,652 | −4,872 | 20,652 |
| `mac_chain` | 23,612 | 19,084 | −4,528 | 19,076 |
| `mac_stack` | 1,732 | 712 | −1,020 | 712 |
| `mac_frame` | 1,072 | 384 | −688 | 384 |

The user accepted the MG21 flash growth. It splits about evenly:

- `.text` grows by 10.0 KB. Only 1.3 KB of that is MAC code. The rest is
  the CPU replacement for the sequencer (warm-up, analog switching, VCO
  calibration and its per-channel cache), the RTCC time driver, EM2 entry
  and the VCOM logger.
- `.rodata` grows by 10.1 KB. About 6.1 KB of that is anonymous constants
  (format strings and panic locations); the rest is not attributed further.

The scaffold had none of this code, because it never configured the radio.
The baseline JSON rows were moved by these deltas, and an `efr32mg22-sensor`
row was added.

Later commits captured the xG21 radio tables and added the VCO fix, the
per-chip RTCC compare flags and a per-product default TX power. The
`efr32s2` code is feature-gated, so no other image changes. Rebuilt in the
same worktree:

| metric | `efr32mg21-sensor` previous baseline row | now | delta | `efr32mg22-sensor` now (delta) |
|---|---:|---:|---:|---:|
| `flash` | 228,960 | 231,248 | +2,288 | 231,528 (+476) |
| `text` | 187,048 | 187,924 | +876 | 188,312 (+448) |
| `bss` | 14,600 | 14,600 | 0 | 14,600 (0) |
| `mac_code` | 8,180 | 8,370 | +190 | 8,488 (+84) |
| `stack` | 20,652 | 20,652 | 0 | 20,652 (0) |

Most of the MG21 growth is the xG21 PHY, analog and PA tables. The last
change alone (RTCC flags, default TX power, flash-capacity helper) costs
+304 B on MG21 and +316 B on MG22, measured from the same directory. RAM
and stack are unchanged. MG22 is hardware-tested. The xG21 radio is
lab-tested on the ZBT-1, but the BRD4181A MG21 image itself has not run.

### EFR32 Series 2 node roles

Each Series 2 board now builds a router, an always-on ED and a SED bin (see
the EFR32 platform guide). All images were rebuilt from one worktree path at
`b4cc0ac` and on the branch. Every non-Series-2 image is byte-identical in
every metric. The Series 2 images that already existed shrink:

| image | flash `b4cc0ac` | branch | delta | `bss`, `stack` |
|---|---:|---:|---:|---|
| `efr32mg21-sensor` | 231,160 | 230,984 | −176 | unchanged |
| `efr32mg22-sensor` | 231,576 | 231,400 | −176 | unchanged |
| `ha-connect-zbt1-ed` | 230,168 | 229,996 | −172 | unchanged |

The role tag in the security journal and the RX-overflow clear before CCA
first cost +60 to +68 B. `service_overflow` had been inlined into six
radio call sites; marking it `#[inline(never)]` saves about 240 B in every
Series 2 image, which more than pays for both.

New rows, measured on the same path:

| image | flash | text | bss | pool | mac_code | stack |
|---|---:|---:|---:|---:|---:|---:|
| `efr32mg21-ed` | 230,416 | 186,436 | 13,576 | 2,920 | 8,978 | 16,448 |
| `efr32mg21-router` | 349,604 | 290,640 | 30,472 | 4,520 | 13,204 | 30,944 |
| `efr32mg22-ed` | 230,496 | 186,616 | 13,576 | 2,920 | 9,060 | 16,448 |
| `ha-connect-zbt1-router` | 349,816 | 290,648 | 37,644 | 4,512 | 13,200 | 30,944 |
| `ha-connect-zbt1-sed` | 222,876 | 180,464 | 20,748 | 2,744 | 8,284 | 20,620 |

The router images are about 119 KB larger than the ED images. That is the
NWK routing, neighbour and child tables, the parent MAC and the APS
fragment and duplicate state. An MG22 router does not fit: 30,472 B of
`.bss` plus the 14 KiB stack floor exceeds the 32 KiB of SRAM, so the
linker rejects it and CI asserts the failure. The baseline JSON rows were
moved by the same-path deltas.

### EFR32 Series 2: interrupt Imm-Ack on routers

The routers enable the HAL `isr-ack` feature and use `Parent<8, 8, 0>`.
Same-path deltas against `4f842fd`:

| image | flash | text | bss | mac_code | stack |
|---|---:|---:|---:|---:|---:|
| `efr32mg21-router` | +2,008 | +1,592 | +1,032 | −1,258 | +0 |
| `ha-connect-zbt1-router` | +1,824 | +1,452 | +1,028 | −1,258 | +0 |
| MG21/MG22/ZBT-1 ED, SED and sensor images | −4 | +0 | +0 | +0 | +0 |
| every non-Series-2 image | +0 | +0 | +0 | +0 | +0 |

The interrupt handler and the FP table cost flash, and the core's software
ACK and pending queue (`PENDING = 0`) are no longer linked, so `mac_code`
shrinks. In `.bss`, the 1 KiB hardware RX buffer, the 1 KiB software RX
queue and the FP table replace the 512-byte buffer, and the core's pending
frame queue is gone (`PENDING = 0`). The net growth is about 1 KiB. The
leaf images keep their `.text` unchanged (the `radio_op!` macro compiles to
the old radio code without `isr-ack`) and lose 4 B of `.rodata`. Builds must
use the same checkout path for these numbers, because the panic strings
embed absolute paths.

## Measurement commands

Raw binary:

```bash
OBJCOPY=$(find "$(rustc --print sysroot)" -name llvm-objcopy -print -quit)
"$OBJCOPY" -O binary path/to/firmware path/to/firmware.bin
stat -f '%z' path/to/firmware.bin   # macOS
```

Machine-readable artifact measurement, from the repository root:

```bash
./tools/firmware-size-report.sh sensor path/to/firmware.bin path/to/firmware.size.json
```

The three arguments are image name, binary, and output JSON. The report
contains measurements without regression-budget, remaining-budget, or
exceeded-budget fields; it does not enforce an artificial growth threshold.

Static sections:

```bash
SIZE=$(find "$(rustc --print sysroot)" -name llvm-size -print -quit)
"$SIZE" path/to/firmware
```

Use the platform packager instead of raw `objcopy` for ESP, BL702, PHY62x2,
and UF2 deployment formats. Exact commands and physical checks are in
[`BUILD.md`](https://github.com/faronov/zigbee-rs/blob/master/BUILD.md)
and `.github/workflows/ci.yml`.
