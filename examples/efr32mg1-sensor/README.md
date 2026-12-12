**English** | [Русский](README.ru.md)

# EFR32MG1P TRÅDFRI environmental SED

Pure-Rust production composition for the connected
EFR32MG1P132F256IM32.

## Architecture

```text
environmental OTA profile
        ↓
products/efr32mg1-tradfri
        ↓
boards/efr32mg1-tradfri
        ↓
efr32mg1-hal + Efr32Mac
```

This example is the composition root.

The product selects `compact-single-endpoint` only after profile assertions
prove that the two application-endpoint/four-report capacity is sufficient.
This is a capacity choice, not a Zigbee behavior cut.

The shared app owns commissioning, fast/slow polling, reporting, Identify,
security checkpoints, and OTA-first event routing. The root owns startup and
constructs explicit EFR32 wake/status/sensor/battery/OTA/supervisor adapters.

The product policy uses:

```text
fast wait: Active
slow wait: Retention
```

Steady-state waits use RTCC/LFRCO and EM2; commissioning/interview/OTA windows
remain active.

## Fitted hardware

| function | wiring |
|---|---|
| LED / TIMER0 PWM | PA0, active high |
| button | PB13, active low |
| SHT3x I²C | PC10 SDA, PC11 SCL |
| battery | ADC0 AVDD |
| external flash | USART0 PD13/PD14/PD15, PB11 CS |

Direct SPI flash and Gecko Bootloader storage access consume alternative typed
owners of the same physical path.

## Layout

```text
0x00000000..0x00004000  resident Gecko bootloader
0x00004000..0x00037000  application
0x00037000..0x00039000  security journal
0x00039000..0x0003A000  Rust application NV
0x0003A000..0x00040000  preserved native NVM3
0x20000000..0x20007C00  usable SRAM (exactly 0x7C00 bytes)
```

## Build and verify

```bash
cd examples/efr32mg1-sensor
cargo +nightly-2026-03-23 build --release --locked
python3 tools/verify-layout.py \
  target/thumbv7em-none-eabi/release/efr32mg1-sensor
```

Recorded raw image: **162,396 B** against the former **167,936 B** regression
budget, which is no longer enforced. Physical Flash/RAM, partition, OTA, and
stack checks remain mandatory.
`.data` is **260 B**, `.bss` is **14,680 B**, static total is **14,940 B**,
and the linked available stack is **16,800 B**—**416 B** above the 16 KiB
gate. Never use a mass erase on this layout.

## OTA

```bash
tools/create-ota.sh 2
```

The product writer stages a GBL through Gecko Bootloader access. `SensorApp`
checkpoints security before activation. A real Zigbee download/install/reboot
has not yet completed on hardware. The current Zigbee OTA container is
**162,538 B** and assumes the resident Gecko bootloader.

## Role images

`efr32mg1-sensor` (default, sleepy) and `efr32mg1-ed`
(`--no-default-features --features ed --bin efr32mg1-ed`) build. The
`efr32mg1-router` probe is rejected at link time (55,832 B over the router
flash window, 13,712 B short of the 16 KiB stack floor). See the
[EFR32 guide](../../docs/book/src/platform-guides/efr32.md#node-roles).

## Validation

The recorded image/container are build/layout/package-tested. Earlier
TRÅDFRI images produced hardware evidence for:

- commissioning, hardware AES, and ZHA interview;
- SHT3x and battery reporting;
- Identify/button behavior;
- persistence and reset/resume;
- RTCC wake and EM2.

Remaining gate: real OTA version upgrade, reboot into the new image, and
retained commissioned state.
