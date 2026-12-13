[English](README.md) | **Русский**
<!-- source: README.md sha256:fbbd9170e631 -->

# Датчик на EFR32MG21 (BRD4181A + BRD4001A)

Композиция `no_std` общего датчика окружающей среды `SensorApp` на драйвере
радио Series 2 на чистом Rust (`efr32s2-hal`, feature `efr32mg21`) и общем
программном MAC (`Efr32s2RadioPhy` + `SoftMacCore`). Это та же композиция,
что и проверенный на железе `examples/efr32mg22-sensor`, но с выводами,
номерами IRQ и раскладкой линкера для MG21.

## Статус

**Собирается; на железе этот образ не запускался.** Радиотаблицы xG21
(`efr32s2-hal/src/radio/xg21.rs`) сняты с EFR32MG21A020 в Home Assistant
Connect ZBT-1. Там тот же драйвер подключается к ZHA, проходит интервью и
возобновляет работу из своего журнала (`examples/ha-connect-zbt1`).

Отличия BRD4181A, которые ещё не проверены:

- у её EFR32MG21A010 нет усилителя мощности на 20 дБм, поэтому снятые
  настройки TX для HP-PA могут не подойти;
- сон EM2 (пробуждение по RTCC CC1) на xG21 не запускался.

## Точная цель

| параметр | значение |
|---|---|
| MCU | EFR32MG21A010F1024IM32 (раскладка использует нижние 512 KiB) |
| HFXO | 38.4 MHz, CTUNE 133 (по умолчанию для BRD4181A) |
| LED0 | PB0, активный высокий уровень |
| BTN0 | PD2, активный низкий уровень |
| VCOM | USART0 TX PA5, enable PD4, 115200 8N1 |

PD2 не может разбудить чип из EM2 (в Series 2 асинхронные прерывания GPIO в
EM2 работают только на портах A и B), поэтому нажатие замечается при
следующем пробуждении по RTCC.

## Приложение

- `DeviceProfile<TemperatureHumidityBattery>`;
- температура кристалла (EMU_TEMP), синтетическая влажность, фиксированная
  батарея 3000 мВ;
- `NoOta`;
- короткое нажатие переключает подключение/выход из сети, удержание три
  секунды запрашивает надёжный сброс к заводским настройкам;
- спящее конечное устройство (SED): драйвер времени Embassy на RTCC (LFRCO,
  32,768 кГц), EM2 между опросами (`em2-debug` оставляет домен отладки
  включённым).

## Владение

```text
environmental non-OTA profile
        ↓
products/efr32mg21-sensor      identity, profile, persistence, linker map
        ↓
boards/efr32mg21-devkit        LED0/BTN0/VCOM pins, radio/RTCC tokens
        ↓
efr32s2-hal (efr32mg21) + zigbee-mac efr32s2 RadioPhy
```

## Раскладка

```text
0x00000000..0x00004000  Gecko bootloader
0x00004000..0x0007C000  application (61-IRQ xG21 vector table at 0x4000)
0x0007C000..0x00080000  security persistence (2 x 8 KiB)
0x20000000..0x20010000  SRAM
```

## Сборка

```bash
cd examples/efr32mg21-sensor
cargo +nightly-2026-03-23 build --release --locked
python3 tools/verify-layout.py \
  target/thumbv8m.main-none-eabihf/release/efr32mg21-sensor
```

Features: `em2-debug` (SWD остаётся доступным в EM2), `stack-paint`
(свободный стек заполняется `0xCCCCCCCC` для измерения максимального
заполнения).

Зафиксированный образ (`tools/mac-footprint.py report`): flash 229 084 Б,
text 187 048 Б, `.bss` 14 600 Б, пул задач Embassy 2 744 Б, статическая
граница стека 20 652 Б; слинкованный стек 50 424 Б.

## Валидация

Проверки компиляции, clippy, линкера и раскладки сохранения состояния
проходят. Открытые аппаратные рубежи: радиотаблицы xG21 (нужен эталонный
захват xG21), затем полный путь подключения, отчётов и EM2 на BRD4181A или
Home Assistant Connect ZBT-1.
