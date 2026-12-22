[English](README.md) | **Русский**
<!-- source: README.md sha256:0fc66d5d0786 -->

# Сетевой сопроцессор ZRHP на nRF52840

Комбинированная прошивка zigbee-rs «координатор + Trust Center + Green
Power», которая общается с хостом по ZRHP v1 (адаптеры Zigbee2MQTT/zigpy,
`zigbee-rs-hub`), для плат nRF52840. Это корень композиции; продукт
(`products/nrf52840-ncp`) владеет картами памяти, журналами NV,
транспортами хоста, мощностью передачи, сторожевым таймером и записью о
сбоях. См. руководство по платформе
`docs/book/src/platform-guides/nrf.md` (раздел «ZRHP network co-processor»).

| feature | плата | связь с хостом | образ |
|---|---|---|---|
| `dk` (по умолчанию) | nRF52840 DK (PCA10056) | J-Link VCOM, 1 000 000 baud, без управления потоком | `.hex` (J-Link) |
| `dk-usb` | nRF52840 DK | USB CDC-ACM на порту «nRF USB» | `.hex` (J-Link) |
| `gtw360` | шлюз Geniatech GTW360 (i.MX6ULL), усилитель AT2401C; **не проверено**: [руководство тестировщика](../../docs/book/src/platform-guides/gtw360.ru.md) | UART к i.MX6ULL, 115 200 baud, без управления потоком | `.hex` (ST-Link, OpenOCD) |
| `gtw360-mcuboot` | то же за MCUboot из devbis/nrf-ncp (2.9.2-20251110); **не проверено** | как у `gtw360` | `.bin` для MCUboot (UART шлюза, `mcumgr-client`) |
| `pca10059` | Nordic nRF52840 Dongle | USB CDC-ACM | DFU `.zip` (штатный открытый загрузчик); отладочный пробник: `-probe.hex` |
| `mdk-dongle` | Makerdiary nRF52840 MDK USB Dongle, загрузчик UF2 | USB CDC-ACM | `.uf2` |
| `mdk-dongle-open` | Makerdiary nRF52840 MDK USB Dongle, Open Bootloader (старые экземпляры) | USB CDC-ACM | DFU `.zip` (`nrfutil dfu usb-serial`); отладочный пробник: `-probe.hex` |
| `promicro` | ProMicro / SuperMini, совместимые с nice!nano | USB CDC-ACM | `.uf2` |

`fem-at2401c` добавляет поддержку модуля-расширения DK с фронтендом AT2401C
(на железе не проверено); `gtw360` всегда управляет своим. Оба дают
на антенне не больше +6 дБм. `fem-bench-power` поднимает модуль DK до +18 дБм:
для кабеля или эквивалента нагрузки, но не для антенны.

```bash
cargo +nightly-2026-03-23 build --release --locked
cargo +nightly-2026-03-23 build --release --locked --no-default-features \
  --features mdk-dongle --target-dir target/mdk-dongle
python3 tools/verify-layout.py --board mdk-dongle --usb \
  target/mdk-dongle/thumbv7em-none-eabihf/release/nrf52840-ncp
python3 ../../tools/ncp-release/nrf_release.py package --board mdk-dongle \
  --elf target/mdk-dongle/thumbv7em-none-eabihf/release/nrf52840-ncp \
  --stem zrhp-ncp-nrf52840-mdk-dongle --out out
```

**MDK-донгл: два загрузчика.** Подключите донгл, удерживая кнопку. Если
появился USB-накопитель с `INFO_UF2.TXT`, это загрузчик UF2 (`mdk-dongle`);
если последовательный порт «Open DFU Bootloader» (USB `1915:521F`, красный
светодиод плавно мигает) — это Open Bootloader (`mdk-dongle-open`). Карта
`mdk-dongle` поместила бы сетевые журналы поверх Open Bootloader по адресу
`0xE0000`; см. руководство по платформе, раздел «Which bootloader?».

**Платы с Open Bootloader и отладочный пробник.** Открытый загрузчик
запускает приложение, только если страница настроек (`0xFF000`) помечает его
действительным с помощью CRC-32; DFU записывает эту страницу, а пробник —
нет. При прошивке пробником записывайте упакованный `*-probe.hex`
(приложение + страница настроек), а не `.hex`.

**ProMicro: только S140 6.x.** Перед копированием `.uf2` проверьте
`INFO_UF2.TXT` на диске UF2: там должен быть указан S140 6.x. Образ
начинается с `0x26000` и не подходит для плат с S140 7.x (приложения с
`0x27000`).

**Светодиоды PCA10059** (наблюдалось на железе, 2026-12-10): LD2 красный —
нет сессии с хостом, синий — сессия есть, сети нет, зелёный — сеть поднята,
мигающий белый — подключение разрешено; LD1 вспыхивает на принятых или
переданных радиокадрах (с ограничением частоты). См. руководство по
платформе, раздел «Status LEDs (PCA10059)».

**Связь с хостом на DK.** J-Link OB VCOM портит USB-передачи хост → NCP
длиннее 64 байт, пока включён его режим накопителя (mass storage):
записывайте не больше 64 байт за передачу (`tools/zrhp-host --write-chunk 64`;
zigbee-rs-hub 0.5.0 или новее, `write_chunk`, автоматически только в Linux)
либо один раз отключите mass storage пробника: J-Link Commander,
`MSDDisable`, затем перезапустите питание DK (`MSDEnable` возвращает как
было).

Статус: образ `dk` проверен в лаборатории на PCA10056 (ZRHP, создание сети,
сканирования, сброс/возобновление, хаб на Linux, конечное устройство CC2530
подключилось, прошло интервью и проработало 2 ч в длительном тесте). Образ
`pca10059` проверен в лаборатории на PCA10059 (установлен через его Open DFU
bootloader; в роли USB-NCP хаба zigbee-rs-hub на ESP32-S31: создание сети,
возобновление после перезапусков и переподключения, подключение спящего
ESP32-C5, светодиоды статуса). Образ `promicro` проверен в лаборатории на
плате, совместимой с nice!nano, с S140 6.1.1 (2026-12-22: установка через
UF2, хаб на Linux, подключение спящего IKEA STYRBAR, возобновление после
перезапуска хаба и переподключения; подробности в руководстве по платформе).
Остальные USB-образы (`dk-usb`, MDK-донглы) проверены только сборкой и
раскладкой.
