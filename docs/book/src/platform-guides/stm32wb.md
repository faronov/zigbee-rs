**English** | [Русский](stm32wb.ru.md)

# STM32WB (STM32WB5MM-DK, P-NUCLEO-WB55)

Three STM32WB55 boards run zigbee-rs as a **Zigbee router**:

- the STM32WB5MM-DK;
- the Nucleo-WB55 (MB1355C);
- the USB dongle (MB1293C).

The Nucleo-WB55 and the USB dongle are the two boards of the
P-NUCLEO-WB55 kit.

CPU1 (Cortex-M4) runs the whole pure-Rust Zigbee stack: NWK, APS, ZDO,
BDB, ZCL and the runtime. CPU2 (Cortex-M0+) owns the radio and runs ST's
IEEE 802.15.4 MAC coprocessor firmware. No ST Zigbee stack is involved.
CPU1 issues MLME/MCPS primitives over the IPCC mailbox.

## Layering

```text
apps/router (Basic + Identify, range extender, endpoint 1)
        ↓
apps/stm32wb-router             shared CPU1 bring-up: IPCC/MAC start,
                                memory-manager task, router composition,
                                event loop, VCP or USB CDC log, LED task
        ↓
products/<board>-router         identity, button map; the DK adds LCD
                                pages and sensor → ZCL mapping
products/stm32wb-router         shared kit: linker layout, NV journals,
                                SFSA guard, router policy, gesture
                                classifier, button actions, LED palette
        ↓
boards/stm32wb5mm-dk            pins and fitted parts: B1/B2, USART1 VCP,
                                RGB LED, OLED, TSC key, I2C3 sensors, PDM mic
boards/nucleo-wb55              SW1-SW3, LED1-LED3, USART1 VCP
boards/wb55-usb-dongle          SW1, LED1-LED3, USB FS
        ↓
stm32wb-hal                     clocks, HSEM-guarded flash, identity,
                                IPCC MAC transport (embassy-stm32-wpan)
        ↓
zigbee-mac::stm32wb::Stm32wbMac (MLME/MCPS mapping, ParentMacDriver)
```

`examples/<board>-router` is the composition root. It holds the platform
startup, the interrupt bindings and the board's own tasks. The DK adds
one small task per peripheral group (`ui`, `sensing`, `sound`). Generic
part drivers come from
[`zigbee-rs-drivers`](https://github.com/faronov/zigbee-rs-drivers),
pinned by revision.

Green Power Proxy Basic is on by default on all three boards (feature
`green-power`). `--no-default-features` builds the router without it.

## STM32WB5MM-DK peripherals

Every peripheral is a Cargo feature of the example. The default build
enables all of them; `--no-default-features` is the plain router.

| Feature | Part (UM2825) | Use |
|---|---|---|
| `rgb-led` | LD4, TLC59731 RGB LED (needs JP5 ON, JP4 OFF) | lifecycle colour |
| `lcd` | SSD1315 128×64 OLED, SPI1 | three text pages |
| `touch` (implies `lcd`) | TSC key (group 6, shield group 4) | page navigation |
| `sensors` | STTS22H, ISM330DHCX, VL53L0X on I2C3 | ZCL endpoints 1–3 |
| `mic` | MP23DB01HP PDM microphone, SAI1 + DMA | ZCL endpoint 4 |

The IR LED and the QSPI flash are fitted but not used.

### Inputs

| Input | Gesture | Action |
|---|---|---|
| B1 | short press | factory-new: start commissioning; joined: open this router for joining for 180 s (local NWK permit only, no Mgmt_Permit_Joining broadcast) |
| B1 | hold 3 s | journal-aware factory reset |
| B2 | short press | identify endpoint 1 for 10 s |
| B2 | hold 3 s | close this router for joining |
| touch key | tap | next LCD page |
| touch key | hold | first LCD page |

### LED colours

These are the colours of **LD4**, the RGB LED. UM2825 puts it behind the
IR-LED selector: JP5 must be ON and JP4 OFF. PH1 (`GPIO_SELECT2`) gates its
data line during a write. The firmware follows ST's BSP
(`stm32wb5mm_dk.c`) for both select polarity and colour order (OUT0/1/2 =
red/green/blue).

The other LEDs are not driven by the firmware:

- **LD3** is the ST-LINK COM indicator. It glows steady red once the host
  has initialised the ST-LINK, so it is normal while the board sits on
  USB.
- **LD1** (red) flags a USB power fault.
- **LD2** (green) shows 5 V.

After the 30 s green, an idle joined router keeps LD4 off.

| State | Colour |
|---|---|
| booting | dim white |
| searching | orange blink |
| joined | green, off after 30 s |
| permit-join open | slow blue blink |
| identify | fast magenta blink |
| error | red |

### LCD pages

- **Network:** role and NWK address, PAN ID and channel, extended PAN ID,
  parent and its LQI, neighbour/child/route counts, permit-join countdown.
- **Traffic:** MAC TX ok/no-ACK/CCA/other failures, indirect frames
  delivered/handed to CPU2, RX drops, NWK frame counter, uptime.
- **Sensors:** temperature, distance, inclination and motion, sound level.

### ZCL mapping

| EP | Device type | Cluster | Source |
|---|---|---|---|
| 1 | Range Extender 0x0008 | Temperature Measurement 0x0402 | STTS22H |
| 1 | | Occupancy Sensing 0x0406, sensor type physical contact | ISM330DHCX motion (not a PIR); the hold is `PIROccupiedToUnoccupiedDelay` 0x0010 |
| 2 | Simple Sensor 0x000C | Analog Input 0x000C, mm (BACnet units 30), 0–2000 | VL53L0X; no target = 2000 with Reliability OVER_RANGE |
| 3 | Simple Sensor 0x000C | Analog Input, degrees from vertical (units 90), 0–180 | ISM330DHCX gravity |
| 4 | Simple Sensor 0x000C | Analog Input, dB (units 199), 0–130 | MP23DB01HP; uncalibrated, unweighted, nominal −41 dBFS sensitivity |

A missing or failing sensor reports Reliability NO_SENSOR with the FAULT
status flag; temperature reports the invalid value 0x8000.

The motion hold, `PIROccupiedToUnoccupiedDelay` (0x0010), is read-write and
defaults to 60 s:

- `product::motion` keeps a written value in the settings journal, bound to
  the network's extended PAN ID.
- After a reset in the same network, the router restores that value.
- A factory reset, or joining another network, returns it to 60 s.

The other PIR and ultrasonic delay and threshold attributes (0x0011,
0x0012, 0x0020, 0x0021) are not declared.

ZHA creates the temperature entity on its own. The quirk changes three
things on endpoint 1:

- it replaces ZHA's unnamed occupancy entity with a **Motion** binary
  sensor (device class motion: Detected/Clear);
- it keeps "Occupied to unoccupied delay", which is the hold;
- it drops "Unoccupied to occupied delay", which is not implemented.

ZHA creates Analog Input entities only for some manufacturers, so
endpoints 2–4 also need the quirk in
`products/stm32wb5mm-dk-router/integrations/zha_quirk_stm32wb5mm_dk.py`
(through `custom_quirks_path`). Copy the file into the custom-quirks
directory and reload the ZHA config entry; Home Assistant does not need a
restart. The quirk has been deployed this way on a live ZHA installation,
where it applied to the DK and its distance, inclination and sound-level
entities updated, including in-range ToF readings.
`integrations/z2m_stm32wb5mm_dk.mjs` is the matching Zigbee2MQTT external
converter. It has been checked against current zigbee-herdsman-converters
with simulated devices only and has not run in a live Zigbee2MQTT.

## P-NUCLEO-WB55 kit

Both boards carry a 1 MiB STM32WB55 (RG on the Nucleo, CG on the dongle).
Both use the same shared linker layout, NV journals and status palette as
the DK. Neither has sensors or a display: each image is a plain Range
Extender on endpoint 1 (Basic, Identify). Each also runs a Green Power
proxy by default.

| | Nucleo-WB55 (MB1355C) | USB dongle (MB1293C) |
|---|---|---|
| Example | `examples/nucleo-wb55-router` | `examples/wb55-dongle-router` |
| Model identifier | `Nucleo-WB55-Router` | `WB55-Dongle-Router` |
| LEDs (active high) | LED1 blue PB5, LED2 green PB0, LED3 red PB1 | LED1 blue PA4, LED2 green PB0, LED3 red PB1 |
| Buttons (active low) | SW1 PC4, SW2 PD0, SW3 PD1 | SW1 PA10 |
| Log | ST-LINK VCP: USART1 PB6, 115200 8N1 | USB CDC ACM on the dongle's own port (`usb-log`, default) |
| Programming | ST-LINK (CN15) | ROM USB DFU (SW2 on BOOT0, then replug) |

On the dongle, the log enumerates as `1209:0001`, the pid.codes test
VID/PID pair. The manufacturer string is "Zigbee-RS", the product string
is the model identifier, and the serial number is the EUI-64.

USB clock. The dongle's USB kernel clock (CLK48) is HSI48 trimmed by the
CRS from the USB SOF packets, ST's recommended USB clock on STM32WB
(`wb55_usb_dongle::rcc_config`). CLK48 is also the RNG kernel clock, which
CPU2's wireless firmware uses, and AN5289 assigns hardware semaphore 5 to
its configuration. Before CPU2 boots, the composition root calls
`stm32wb_hal::clk48::claim(Clk48Use::Usb)`, which takes semaphore 5 until reset
and refuses to continue unless HSI48 is ready, selected as CLK48 and
trimmed by the CRS from USB. The first image ran USB from PLLQ without the
semaphore and never enumerated: macOS reported "failed to address device"
on every attempt. With HSI48 + CRS and the claim, the port enumerates
(hardware, MB1293C, 2026-11-21). The Nucleo-WB55 and STM32WB5MM-DK log
through the ST-LINK VCP and do not use USB, but CPU1's RNG runs on CLK48
on every board: they claim it with `Clk48Use::Rng` (HSI48 ready and
selected; no CRS), so CPU2 cannot switch HSI48 off under CPU1's RNG.
`stm32wb_hal::mac::start` takes the claim as an argument, so no image can
boot CPU2 without it.

HSE crystal tuning. The 32 MHz HSE clocks the radio and, through the PLL,
the system clock. Its load capacitance is on-chip (`RCC_HSECR.HSETUNE`,
6 bits, reset value 0 = minimum capacitance), and ST stores the
per-board value found at production in the OTP area: the newest 8-byte
record with id 0 at `0x1FFF_7000..0x1FFF_7400` is `OTP_ID0_t
{ bd_address[6], hse_tuning, id }` (STM32CubeWB `otp.c`, `OTP_Read`).
Like ST's `Config_HSE()`, every composition root calls
`stm32wb_hal::hse::apply_otp_tuning()` first thing in `main`, before
`embassy_stm32::init` starts HSE, and logs the result once the logger
runs (`[WB] HSE tuning 20 from OTP (was 0, reads 1/1)`). The register is
key-protected (`0xCAFE_CAFE` unlocks one write); the HAL polls both the
unlock and the read-back within a bound, because one Nucleo boot read the
old value back right after the write. A missing record leaves the reset
value (logged as a warning); an out-of-range newest record (> 63) or a
write that never reads back is reported and not retried with an older
record. The OTP search and the register sequence are host-tested against
models (`stm32wb-hal/src/hse.rs`).

How the effect was measured. The embassy time driver runs on TIM2 from
the PLL, i.e. from HSE, and the router's 15 s Link Status grid counts
whole seconds of that clock without accumulating loop latency. A linear
fit of the Link Status timestamps against the 15 s grid therefore
measures the HSE frequency against the capturing clock (residual jitter
about 6 ms, ±1.1 ppm over 30 minutes). The nRF sniffer gives no carrier
offset, so this timing method is the only one used; see the validation
status for the result.

The router log prints a network summary 10 s after start and then every
60 s: short address, PAN, channel, update id, active key sequence and the
NWK outgoing frame counter with its durable reservation limit.

| Button | Short press | Hold 3 s |
|---|---|---|
| SW1 (both) | factory-new: start commissioning; joined: open this router for joining for 180 s | journal-aware factory reset |
| SW2 (Nucleo) | identify endpoint 1 for 10 s | close this router for joining |
| SW3 (Nucleo) | restart, resuming from the journals | — |

The three discrete LEDs show the DK's status palette. Each LED whose
colour channel is non-zero is lit:

| State | LEDs |
|---|---|
| booting | all three (white) |
| searching | red + green blinking (amber) |
| joined | green, off after 30 s |
| permit-join open | slow blue blink |
| identify | fast red + blue blink (magenta) |
| error | red |

### Dongle coprocessor service without a probe

The dongle has no SWD connector. Its ROM USB DFU bootloader (ST AN3156)
can program flash, but it has no FUS command. The FUS upgrade and the
stack install therefore run through `tools/stm32wb-fus-shim`, a
flash-resident sequencer that HWLab's `stm32dfu` plugin programs at
`0x0800_0000`. On each normal boot it performs one FUS step, chosen from
what CPU2 reports, and logs it to the page at `0x080C_0000`. The LEDs
show the result, and the host reads the log back over DFU. See the tool's
README for the decision table and the host procedure.

The sequencer erases nothing. The DFU plugin stages the ST images below
SFSA and refuses every write at or above it. The plugin never sends a mass
erase. Once CPU2 runs the MAC, the router image replaces the sequencer at
`0x0800_0000`.

On hardware (MB1293C, factory FUS 0.5.3 with BLE 1.0.0) the sequence took
two runs:

1. FUS 0.5.3 → 1.2.0 (ST's "for FUS 0.5.3" image), delete BLE, SFSA 0xF4;
2. after the MAC was staged at `0x080E_1000`: install, start MAC 1.24.0,
   SFSA 0xE1.

The router image then joined ZHA as `WB55-Dongle-Router`, a mains-powered
Router.

## Coprocessor prerequisites

CPU2 must run the following firmware:

| Component | Version | Source |
|---|---|---|
| FUS | 1.2.0 | STM32CubeWB `Projects/STM32WB_Copro_Wireless_Binaries/STM32WB5x/stm32wb5x_FUS_fw.bin` |
| Wireless stack | 802.15.4 MAC 1.24.0 | `stm32wb5x_Mac_802_15_4_fw.bin` |

ST binaries are never committed to this repository. Install them with
HWLab's STM32WB FUS operations:

1. read the versions;
2. upgrade the FUS;
3. delete the stack;
4. install the stack;
5. start the stack.

For a 1 MiB part, use the install addresses from ST's release notes. With
only the FUS, or with a BLE or Thread stack on CPU2, MAC start-up fails
explicitly. `stm32wb_hal::mac::start` returns `WirelessStackNotRunning`
when the mailbox never becomes ready, and `MacInit` when MAC
initialisation times out.

After installation the secure-flash start is **SFSA = 0xE1**, so CPU2 owns
everything from `0x080E_1000` upwards. A different stack or FUS version
moves SFSA. The product asserts the boundary it was built for:
`layout::EXPECTED_SECURE_START`, plus the assertions in `link/memory.x`.

## Memory layout (1 MiB STM32WB55VG/RG/CG)

| Region | Range | Owner |
|---|---|---|
| Application | `0x0800_0000..0x080C_F000` (828 KiB) | product linker script |
| Green Power Proxy Table journal | `0x080C_F000..0x080D_3000` | product |
| Settings journal (motion hold) | `0x080D_3000..0x080D_5000` | product |
| Child-table journal | `0x080D_5000..0x080D_9000` | product |
| APS-table journal | `0x080D_9000..0x080D_D000` | product |
| Security journal (frame counters) | `0x080D_D000..0x080E_1000` | product |
| CPU2 secure area | `0x080E_1000..` | FUS / MAC stack (untouchable) |
| SRAM1 (CPU1) | `0x2000_0000..0x2003_0000` | application |
| SRAM2a/2b shared | `0x2003_0000..` | IPCC mailbox (`TL_REF_TABLE` at `0x2003_0000`) |

Each router journal uses two 4 KiB logical sectors. The settings journal
(`zigbee-runtime::settings_journal`) is a CRC-checked single-record log
with a commit marker and a generation counter, on two 2 KiB logical
sectors. STM32WB flash programs 64-bit
double-words exactly once between erases, so the HAL's
word-per-double-word adapter (`stm32wb-hal::word_flash`) stores each
logical sector on two physical pages. The adapter preserves the journal's
crash-safe reservation semantics. Every erase and program step follows AN5289 and RM0434 §3.3.12
(`stm32wb-hal::flash`, `stm32wb-hal::hsem`):

1. take HSEM 2 for the flash controller;
2. take HSEM 7, which CPU2 holds during timing-critical radio windows,
   around the single step;
3. let embassy-stm32 wait out `PESD`, `CFGBSY` and `BSY`.

Writes at or above SFSA are refused twice: by embassy-stm32, and by the
HAL's `FlashWindow` bound.

## MAC capability findings

| Router need | ST MAC 1.24.0 | Evidence |
|---|---|---|
| Router start (`PANCoordinator = FALSE`, BO = SO = 15) | supported | on air: ZHA lists the node as Router; Link Status every ~15 s |
| Address filtering (short + extended address, PAN ID) | PIB | on air: joined with the factory EUI-64 |
| Data, ACK, CSMA, retries | supported | on air: ACK ~2 ms after TX; 1 + 3 retries on no-ACK |
| Relay of broadcasts, route discovery (RREQ/RREP) | NWK-layer | on air |
| Beacon on Beacon Request | autonomous (CPU2); payload from `macBeaconPayload` | **not yet observed on air** |
| Association indication/response | MLME-ASSOCIATE.indication / .response | **not yet observed on air** |
| Indirect queue, Frame Pending, data poll | `TxOptions = indirect`; MLME-POLL.indication | **not yet observed on air** |
| TX power | `phyTransmitPower` (−20..+6 dBm) | programmed; level not measured |
| MAC-layer security | not used (Zigbee secures at NWK/APS) | — |
| PAN-coordinator start | not offered | — |
| CCA threshold | not exposed (only `phyCCAMode`); CSMA backoff PIBs left at the ST defaults | — |

A child whose polls CPU2 reports (MLME-POLL.indication) is kept alive by them,
not by the frames sent to it: before, every frame for a child that had left
kept it in the table. For a child without such a report since the start,
nothing changes. The router logs the number of reports (`[WB] polls`).

The module documentation of `zigbee-mac::stm32wb` lists the semantic
deviations. Three of them matter most:

- Beacons are autonomous, so permit-join changes reach the beacon payload
  within `BEACON_REFRESH_US`.
- `mcps_indirect_data` completes when the frame is handed to CPU2, not when
  it is delivered over the air.
- LQI is not reported for MAC commands.

## Hardware crypto

Zigbee NWK/APS CCM\*, AES-MMO (install codes, Trust Center key
derivation) and every other forward AES-128 block run on CPU1's **AES1**
engine (`stm32wb-hal/src/aes.rs`). No STM32WB image links software AES; CI
fails a router image that contains `SoftwareAes128`/`aes::soft` or lacks
`stm32wb_hal::aes`.

Engine and ownership:

- **AES1** (`0x5006_0000`, AHB2, `RCC_AHB2ENR.AES1EN`) is the CPU1
  application engine (RM0434 memory map and AES chapter). CPU2 only writes
  it on an explicit CPU1 request through the FUS customer key storage
  commands (`SHCI_C2_FUS_LoadUsrKey`/`UnloadUsrKey`), which zigbee-rs never
  issues. ST's semaphore table (`hw_conf.h`: RNG, PKA, FLASH, RCC, stop
  mode, CLK48, flash blocking, NVM SRAM) has no AES entry, so no HSEM is
  taken.
- **AES2** (`0x5800_1800`, AHB3) belongs to CPU2's wireless firmware and is
  never touched by CPU1.
- MAC-level security on CPU2 is unused: every MLME/MCPS request carries
  `SecurityLevel::Unsecure`.
- `embassy-stm32` has no AES1 singleton on STM32WB (its metadata has no
  register block) and its generic AES driver polls without a bound, so the
  HAL owns a small register driver and an `Aes1` token. `mac::start` takes
  the `AesEngine`; the MAC transport owns it from then on and its
  `forward_cipher` returns `HardwareAes128` with no software fall-back.

Register sequence (ECB encrypt): `CR = ERRC|CCFC` (EN = 0), configuration
(`MODE = 00`, `CHMOD = 000`, `KEYSIZE = 0`, `DATATYPE = 10` byte swap),
`KEYR3..KEYR0` as big-endian key words (`KEYR3` = key bytes 0..3, as in
ST's HAL), `EN = 1`, four `DINR` writes of the little-endian word view,
a bounded poll of `SR.CCF` that fails on `RDERR`/`WRERR`, four `DOUTR`
reads, `CCFC`, `EN = 0`. Output is published only after a clean
completion. The byte swap is what makes the Cortex-M little-endian word
view reach the core in standard AES byte order; the host model shows that
the other `DATATYPE` values do not.

Start-up: `mac::start` runs a two-key FIPS-197 self-test before CPU2 is
booted and returns `StartError::AesSelfTest` on failure, so the router
halts before any frame is secured. A customer key left loaded in AES1 by
the FUS (secure mode) makes CPU1 key writes ineffective and fails this
test. If the AES1 clock is ever found gated, the engine is re-enabled and
re-validated before the next block. The routers run the thread executor
(WFI sleep, no Stop mode), so no wake-up restore path exists.

Lab check: `cargo build --release --features lab-aes-kat` in
`examples/nucleo-wb55-router` runs the full `zigbee_crypto::kat` suite
(FIPS-197/SP 800-38A blocks, IEEE 802.15.4 Annex C CCM\*, Zigbee CCM\*,
install-code AES-MMO) on AES1 instead of the self-test. Never ship it.

Validation level:

- host-tested: the register sequence against an RM0434-faithful model
  that passes `kat::run_all`, plus timeout, zero budget, `RDERR`/`WRERR`,
  clock loss, dead engine, ignored key writes and no-partial-output
  cases;
- lab-tested on hardware (Nucleo-WB55, MAC 1.24.0): the full KAT suite
  passes on AES1;
- production path proven on hardware (Nucleo-WB55): see the validation
  status below. The STM32WB5MM-DK and USB dongle images build with the
  same backend but were not run on hardware with it.

## Coprocessor ABI: vendored embassy-stm32-wpan

`embassy-stm32-wpan` at Embassy rev `7419ec0` mis-describes two MAC
structures in its ABI. The first hardware run therefore wedged the IPCC
mailbox: the 185-byte scan confirm did not match embassy's 173-byte struct,
the parse failed, and the event was never acknowledged. This repository
vendors the crate in `vendor/embassy-stm32-wpan` and records every change in
`LOCAL-PATCHES.md`:

- `PanDescriptor` and `MacAddress` are `repr(C)` with ST's padding.
- `StartRequest` gains `coord_realign_key_id_mode`: 35 bytes, as in ST's
  header, instead of 34.
- A MAC event that fails to parse is still acknowledged, so the mailbox
  cannot wedge.

`stm32wb-hal/src/st_abi.rs` pins about 210 sizes and field offsets. The
values are generated with `arm-none-eabi-gcc` from ST's
`mac_802_15_4/core/inc` headers (stm32-mw-wpan `1a66948e`) and checked as
compile-time assertions. Any upstream change that breaks the ABI therefore
fails the build.

## Build and flash

```sh
cd examples/stm32wb5mm-dk-router
cargo build --release
arm-none-eabi-objcopy -O binary \
    target/thumbv7em-none-eabihf/release/stm32wb5mm-dk-router wb-router.bin
```

Flash through HWLab's STM32WB flash driver over the on-board ST-LINK (CN11).
The driver backs up `0x0800_0000..SFSA`, programs, and verifies by
read-back. The VCP is USART1 (PB6/PB7) at 115200 baud.

Product identity is `Zigbee-RS` / `STM32WB5MM-DK-Router`. The IEEE address
is the factory EUI-64 from the OTP/UID.

The Nucleo-WB55 builds and flashes the same way from
`examples/nucleo-wb55-router`, over its ST-LINK on CN15. Its VCP is also
USART1 (PB6) at 115200 baud.

The dongle image comes from `examples/wb55-dongle-router`. To load it:

1. Set SW2 to BOOT0 and press RESET (or replug). It enumerates as ROM DFU
   (`0483:df11`).
2. Program `0x0800_0000` with HWLab's `stm32dfu` plugin, which backs up
   `0x0800_0000..SFSA`, erases only the pages it writes, and verifies.
3. Set SW2 back and press RESET. The router starts and its log appears on
   the dongle's own USB CDC port.

## Validation status

The stack runs on one DK, joined to the lab ZHA network.
Hardware runs observed:

- active scan;
- association;
- NWK key delivery;
- TCLK exchange (Confirm-Key SUCCESS);
- router start;
- the ZHA interview, with the node reported as a mains-powered Router
  (LQI 184);
- Link Status;
- broadcast relay;
- RREP;
- reset/resume from the NV journals without a rescan.

Host tests cover:

- the MLME/MCPS mapping in `zigbee-mac` (scripted transport);
- the HAL flash adapter and identity;
- the product layout and storage.

CI builds and clippy-checks the HAL, the board, the peripheral lab, and
the example in its default, plain and single-peripheral configurations.
The CI job also checks that the image contains the router symbols
(`tools/check-role-symbols.sh parent`) and the AES1 backend, and that it
links no software AES.

AES1 hardware crypto on the Nucleo-WB55 (FUS 1.2.0, MAC 1.24.0, the lab
ZHA network):

- the `lab-aes-kat` image passed the full `zigbee_crypto::kat` suite on
  AES1 at start-up and resumed the existing network;
- the production image (no software AES linked) passed the start-up
  self-test, resumed from the journals and answered ZHA attribute reads;
- after a ZHA remove (Mgmt_Leave) it rejoined after the 300 s
  recommission delay: NWK key, Request-Key, TC link key, Verify-Key and
  Confirm-Key SUCCESS, and ZHA interviewed it again (Basic, Identify on
  EP1). The first attempt's Request-Key went unanswered for 15 s; the
  stack reported `TrustCenterLinkKeyExchangeFailure` and the automatic
  retry succeeded. The cause is not AES1 (see "Unanswered Request-Key
  after an abandoned association" below);
- after a system reset it resumed at the same address without a rescan
  and kept answering ZCL reads.

The STM32WB5MM-DK and USB dongle images build with the same AES1 backend
but have not been run on hardware with it.

HSE tuning on the Nucleo-WB55 (2026-11-21):

- the OTP holds one id-0 record (the board's BD address,
  `hse_tuning` 20); `RCC_HSECR` read 0x30 (HSETUNE 0) under the old image
  and after a reset, and 0x1430 (HSETUNE 20) after the new image booted;
- the image logged `HSE tuning 20 from OTP (was 0, reads 1/1)` on four
  boots, resumed at its address without a rescan and kept answering ZHA reads.
  An earlier build that checked only one read-back logged a rejection on
  one boot although a debugger then read HSETUNE 20; the HAL now polls;
- Link Status timing over two 30-minute captures, against the host clock:
  untuned −21.1 ± 1.2 ppm, tuned −1.5 ± 1.1 ppm (negative = the board's
  15 s is short, i.e. its HSE runs fast), so the tuning lowered the HSE
  frequency by 19.6 ppm. Against the sniffer's own crystal the values are
  −15.5 and +4.4 ppm (same 19.9 ppm shift). An untouched router in the
  same captures (the USB dongle, untuned) stayed at −35.4 and −35.8 ppm,
  so the references were stable. The absolute value depends on the host
  clock's accuracy, which was not checked; the shift does not.

The USB dongle runs untuned firmware (it measured about 35 ppm fast); its
OTP has not been read (no SWD; reading it needs a DFU session). The
STM32WB5MM-DK image applies the same code but has not been run with it.

Peripheral image (all features), on the same DK:

- each part passed its own diagnostic in `tools/stm32wb5mm-dk-lab` first;
- all three I2C sensors probed;
- after a ZHA remove (Mgmt_Leave), the node cleared its credentials and
  security journal, rejoined as a new address and was interviewed with
  all four endpoints;
- ZHA shows the temperature (20.0 °C) and occupancy entities, and the
  node sends reports for 0x0402, 0x0406 and the three Analog Inputs;
- with the quirk, ZHA shows Motion, Distance, Inclination and Sound level.

A write of 20 s to "Occupied to unoccupied delay" in ZHA reached the device
(`motion hold 20 s stored`). After a reset the device restored 20 s
(`motion hold 20 s restored`), and a ZCL read returned 20. The image
upgrade that added the settings region resumed the network from the
unchanged router journals.

The user confirmed on the board:

- all three LCD pages;
- touch-key page navigation.

The user reported a steady red LED. That was LD3, the ST-LINK COM
indicator, not LD4.

Still to be confirmed by an observer:

- the LD4 colour sequence (with JP5 ON and JP4 OFF);
- B1 and B2 actions on the peripheral image.

The sound level is uncalibrated.

Channel-access failures:

- On the lab ZHA network's channel, which overlaps several Wi-Fi channels, a live router with 23
  neighbours counted 53 channel-access failures in about 11 000 confirmed
  transmissions (≈0.5 %).
- The count did not grow during a 3-minute passive watch.
- This rate is expected with CSMA-CA in a busy band, not a configuration
  fault.
- NWK broadcast relays already use `nwkcMaxBroadcastJitter`.

Open hardware gates:

- beacon response to a third-party Beacon Request;
- association of a child;
- indirect delivery to a sleepy child.

None of these has been observed on air yet.

A 30-minute run with an nRF52840 sniffer on the same channel ended with these
counters:

- 442 MAC transmissions confirmed, 0 no-ACK, 8 channel-access failures;
- 18 neighbours;
- no IPCC fault and no reset.

The air capture shows 265 frames sent by the router.

During the run, one scan by another device drew beacons from six
routers (at about 603, 609 and 615 s). This node sent none, because it
fell in the transmit stall described below. The gate therefore stays
open; it is not a confirmed failure.

Also open:

- the cause of self-recovering transmit stalls. Two have been observed:
  about 135 s, and about 45 s in the 30-minute run. During a stall:
  - CPU2 reports `CHANNEL_ACCESS_FAILURE` for every transmission;
  - the sniffer sees nothing from the node;
  - reception continues normally;
  - an energy-detect scan taken during the stall read 14/255, so the
    channel looked quiet, which makes external interference unlikely.

  No mitigation has been added; the CSMA streak is counted in
  `Stm32wbMacStats`;
- OTA;
- runs longer than 30 minutes.

### Unanswered Request-Key after an abandoned association

On the ZHA network (EmberZNet Trust Center through bellows), a fresh join
of the Nucleo-WB55 sometimes fails the unique-TCLK exchange: all three
Request-Keys (5 s apart, BDB `bdbcTCLinkKeyExchangeTimeout`) go
unanswered, the stack reports `TrustCenterLinkKeyExchangeFailure`, leaves
and recommissions, and the next join normally succeeds. In 14 fresh joins
that reached the exchange (7 with the AES1 image, 7 with a software-AES
build of the same router) it failed 4 times, 1 with AES1 and 3 with
software AES, so AES1 is not the cause. The sniffer decrypted every
Request-Key with a valid MIC and saw the coordinator's neighbour relay
each one towards the coordinator. The Transport-Key that should answer it
never reached the last hop to the node. The node handles a received
Transport-Key in 8-35 ms with both AES backends.

Every failed exchange followed an abandoned association on the same join
attempt:

1. The node sends an Association Request to a TLSR8258 zigbee-rs router.
   The router ACKs it and then ACKs the node's Data Request (Frame
   Pending set) about 40-80 µs later than any other router on the
   network. CPU2's MAC 1.24.0 does not accept these late ACKs. It
   retransmits the Data Request three times and reports `NO_ACK`.
2. The node gives up and associates with the next candidate. About 15 ms
   later the TLSR router sends its Association Response anyway, keeps the
   node as a child under a second short address, and sends Update-Device
   to the Trust Center. The Trust Center sends the NWK key to that ghost
   address.
3. The Trust Center's route requests then show where it maps the node's
   EUI-64. In the failed runs the node's real address appears without the
   EUI-64 and the ghost address appears with it. In the successful runs
   the real address appears with the EUI-64. The unique-TCLK
   Transport-Key is addressed by EUI-64, so it follows the stale ghost
   mapping and is lost.

All 7 ghost-free joins had their first Request-Key answered within
67-290 ms. Of the 7 joins that left a ghost:

- 4 failed;
- 1 lost only its first Request-Key;
- 2 succeeded, because the Trust Center had already moved the EUI-64 to
  the real address.

Our retry policy stays as it is. BDB v3.0.1 already defines 3 attempts
with 5 s timeouts. More Request-Keys do not help while the Trust Center
holds the stale mapping, and the recommission after the failure already
recovers. The fix belongs at the source:

- the TLSR8258 software-ACK path should send the Data Request ACK at
  aTurnaroundTime even when it has to look up Frame Pending, for example
  by deciding Frame Pending before the frame ends;
- possibly, a joiner should retry the same parent once after an ambiguous
  association `NO_ACK`, so that the parent reuses the child entry instead
  of leaving a ghost.

The TLSR8258 ACK fix and removal of provisional children announced at
another address have since been integrated and checked with the WB55:
all 14 associations stayed with the intended parent, and every join ended
with Confirm-Key SUCCESS. See
[the follow-up measurements](./telink.md#imm-ack-turnaround-and-a-joiner-that-gives-up-2026-11-21).
The same-parent retry proposal has not been implemented. The follow-up
also distinguishes a remaining Request-Key failure after deliberate NV
erasure and short-address reuse from the original late-ACK problem.
