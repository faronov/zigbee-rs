[English](README.md) | **Русский**
<!-- source: README.md sha256:7c37f74b76b3 -->

# IDF-радиолаборатория ESP32-S31 (esp-idf-radio на чипе)

Лабораторная прошивка, которая проверяет [`esp-idf-radio`](../../esp-idf-radio)
на ESP32-S31, прежде чем его начнёт использовать hosted-хаб. Это `std`-приложение
ESP-IDF v6.1.1 (цель `riscv32imafc-esp-espidf`), которое управляет
`esp_idf_radio::IdfRadioPhy` — реализацией `RadioPhy` из zigbee-mac поверх
драйвера 802.15.4 из ESP-IDF — через текстовый протокол
[`tools/nrf52840-radio-lab`](../nrf52840-radio-lab/README.ru.md) и
[`tools/esp32s31-radio-lab`](../esp32s31-radio-lab/README.ru.md)
(`radio-lab-protocol`). Скрипты на хосте и рабочий процесс радиолаборатории
nRF52840 работают без изменений.

Это измерительный инструмент: не поставляемый образ, без Zigbee-стека. Он
собирается только локально (см. [CI](#ci-почему-только-локально)); результаты на
железе — в разделе [Результаты](#результаты).

## Как это устроено

| Часть | Источник |
|---|---|
| Настройка ESP-IDF (esp-idf-svc 0.54.2 / esp-idf-sys 0.39.0, `nightly-2026-07-27`, `-Zbuild-std`, cfg picolibc, своя таблица разделов через `ESP_IDF_GLOB_*`, `ESP_IDF_INSTALL_CLANG=false`, восьмибитная (octal) PSRAM на 250 МГц) | zigbee-rs-hub `firmware/s31hub` (этап H0, загружается на плате) |
| sdkconfig для 802.15.4 | список в руководстве по платформе ESP32, «sdkconfig the application must set» (`CONFIG_IEEE802154_PENDING_TABLE_SIZE=64`, …) |
| Радио, AES, RNG, EUI-64 | `esp-idf-radio` (`IdfRadioPhy`, `IdfAesEngine`, `factory_eui64`) |
| Время | `time-driver` из `esp-idf-radio` (`embassy-time` поверх `esp_timer`). Собственный драйвер embassy-time из esp-idf-svc — фича не по умолчанию, она остаётся выключенной, поэтому линкуется ровно один драйвер |
| Исполнитель (executor) | `src/executor.rs`: `block_on` в потоке лаборатории, который паркуется, пока future не готов; пробуждение из задачи `esp_timer` снимает его с парковки |
| Консоль | вывод через stdout (VFS ESP-IDF по умолчанию); ввод опрашивается из RX FIFO USB-Serial-JTAG (`src/console.rs`). Драйвер USB-Serial-JTAG **никогда не устанавливается**: на S31 (ESP-IDF v6.1.1, ревизия v0.0) он вызывает шторм прерываний и цикл сбросов от сторожевого таймера прерываний (доказано на плате в хабе) |

Всё выполняет один поток (`radio-lab`, стек 16 КиБ): он читает байты консоли,
выполняет полную строку, а в остальное время слушает радио по 20 мс (выводя
кадры) или спит по 20 мс, пока спит радио.

## Сборка

Нужны `ldproxy` в `PATH`, libclang из espup (`~/.espup/esp-clang`; или
`LIBCLANG_PATH`) и ESP-IDF v6.1.1 в `.embuild` (около 3,5 ГБ). Чтобы не
скачивать ещё одну копию, а использовать существующую установку, сделайте
ссылку на неё:

```sh
cd tools/esp32s31-idf-radio-lab
ln -s <path to an existing>/.embuild .embuild   # e.g. zigbee-rs-hub's firmware/s31hub/.embuild
cargo build --release                             # rust-toolchain.toml: nightly-2026-07-27
./images.sh                                       # bootloader.bin, partition-table.bin, app image + flash command
```

`.embuild` игнорируется git. Без ссылки первая сборка установит туда
ESP-IDF v6.1.1. Не задавайте `LIBCLANG_PATH` путём без
`libclang.dylib`/`.so`: эта переменная перекрывает ссылку espup.

`images.sh` копирует собранные `bootloader.bin` и `partition-table.bin` (из
`partitions.csv`) в `target/images/` и создаёт образ приложения с помощью
esptool из ESP-IDF (5.7.0) с настройками флеш-памяти из сборки (DIO, 80 МГц,
16 МБ, ревизии v0.0..v0.99), как `tools/make-app-image.sh` в zigbee-rs-hub.

## Прошивка

Сначала сделайте бэкап (резервную копию) заводской флеш-памяти
(`esptool read-flash 0 0x1000000 backup.bin`). Затем, где `PY` — Python из
окружения ESP-IDF (`.embuild/espressif/python_env/idf6.1_py3.11_env/bin/python`):

```sh
$PY -m esptool --chip esp32s31 -p $PORT -b 921600 write-flash \
  0x2000  target/images/bootloader.bin \
  0x8000  target/images/partition-table.bin \
  0x10000 target/images/esp32s31-idf-radio-lab.bin
```

| Раздел | Смещение | Размер |
|---|---|---|
| bootloader | 0x2000 | (загрузчик второй ступени S31) |
| partition table | 0x8000 | |
| nvs (также калибровка PHY) | 0x9000 | 24 KiB |
| factory (приложение) | 0x10000 | 3 MiB |

Консоль — порт USB-Serial/JTAG платы (`303a:1001`). После загрузки
лаборатория выводит свою строку `version:`; радио стартует в спящем состоянии
(как сниффер Nordic), на канале 11 с мощностью 0 dBm.

## Команды и что каждая доказывает

Общий протокол (тот же синтаксис и те же строки вывода, что в других
радиолабораториях):

| Команда | Что она доказывает на IDF-бэкенде |
|---|---|
| `receive` | Приём всего подряд (promiscuous) через колбэк драйвера `rx_done`, кольцевой буфер на 32 кадра и `receive_handle_done`. Строки `received:`: PSDU с FCS, заново вычисленной лабораторией (драйвер отдаёт только кадры с правильной FCS и затирает её), `power:` — RSSI от драйвера (`frame_info.rssi`), `lqi:` — LQI на основе RSSI из zigbee-mac, `time:` — мкс с момента загрузки, когда лаборатория забрала кадр (не метка времени SFD). |
| `sleep` | `esp_ieee802154_sleep` через `RadioPhy::sleep` (запреты обойдены: rx-on-when-idle выключен, фильтр включён). |
| `channel [11..26]` | `set_channel`: следующие приём или передача идут на новом канале (PIB применяется в `esp_ieee802154_receive`). |
| `power [dBm]` | `set_tx_power` в пределах таблицы библиотеки PHY (`info` выводит диапазон; драйвер берёт наибольшее значение из таблицы, не превышающее запрошенное). |
| `transmit <hex> [cca] [ack] [repeat <n> <ms>]` | `try_transmit` / `try_transmit_acknowledged`: одна CCA + передача (`cca_busy` — из `TX_ERR_CCA_BUSY` драйвера, прерывания во время приёма или отправки ACK либо отказа механизма сосуществования). С `ack` — аппаратное ожидание ACK: `acked` (плюс `ack: frame_pending: 0/1` — бит Frame Pending из ACK) или `no_ack`. **Каждая передача включает CCA**: у IDF-бэкенда нет передачи без CCA; без `cca` лаборатория выводит `note:` и всё равно выполняет её. **`ack` вне режима `filter`** включает фильтр на время передачи (драйвер принимает ACK только при включённом фильтре). `time:` в `transmitted:` — момент получения результата, а не SFD. |
| `stats` | `rx` = выведенные кадры, `tx` = кадры, ушедшие в эфир, `overflow` = кадры, отброшенные кольцевым буфером (`radio_stats().rx_ring_full`); `crc_error` остаётся 0 (драйвер отбрасывает кадры с неверной FCS без подсчёта). |
| `version`, `help`, `shell echo on\|off`, `shell colors` | Как в других лабораториях. |

Расширения (как в `tools/esp32s31-radio-lab`, где они там есть):

| Команда | Что она доказывает |
|---|---|
| `filter <pan> <short>` (hex) / `filter off` | `set_address_filter`: запрограммированы PAN ID, короткий адрес и **заводской EUI-64** (в эфирном порядке байт), аппаратный автоматический ACK включён. Кадры с AR от партнёра на этот короткий адрес или EUI-64 подтверждаются S31. Выводит `filter: pan: .. short: .. extended: <EUI-64, display order>`. В режиме `filter` за каждым принятым Data Request следует `poll: seq: .. configured_frame_pending: 0/1`: Frame Pending, который драйвер **настроил** для автоматического ACK на этот кадр (`frame_info.pending`), то есть его намерение. ESP-IDF v6.1.1 отдаёт кадр так же и тогда, когда отказался от ACK (тайм-аут TX-ACK, прерывание механизмом сосуществования, остановка из-за ED или сна), поэтому строка не доказывает, что ACK ушёл в эфир или содержал этот бит; по этой причине `esp-idf-radio` сообщает об опросах как `PollAckReport::Unknown`. Бит в эфире доказывает только захват ACK. |
| `pending <pan> <short\|eui64> on\|off`, `pending clear` | Таблица источников Frame Pending для роли родителя (`set_ack_frame_pending`, `clear_ack_frame_pending`): взведённые источники получают FP = 1 в аппаратном ACK на свои Data Request (`AUTO_PENDING_ENABLE`), остальные — FP = 0. EUI-64 вводится старшим октетом вперёд. При заполненной таблице ответ — `error: pending: source table full`. |
| `ed [11..26\|all] [n]` | `energy_detect` (8 символов = 128 мкс на отсчёт, примерно через 1 мс): `ed: channel: .. samples: .. timeouts: .. min: .. mean: .. max: ..` в dBm, пересчитанные обратно из уровня IEEE 0..255 (шаг 0,4 дБ). `timeouts` — измерения без ED_DONE. |
| `info` | Ревизия и ядра чипа (`esp_chip_info`), заводской EUI-64, канал, мощность, режим, диапазон мощности передачи и счётчики `idf_radio:` (`rx_frames`, `rx_ring_full`, `rx_invalid`, `handle_done_failed`, `tx_started`, `tx_done`, `tx_failed`, `tx_timeouts`, `ed_timeouts`). |
| `aes` | `aes: kat:` — два KAT для AES-128 на втором `IdfAesEngine` (`esp_aes_crypt_ecb`, аппаратная блокировка берётся на каждый блок); `aes: blocks:` — 16 случайных пар ключ/блок через `IdfRadioPhy::forward_cipher` (его используют CCM*/MMO) в сравнении с программным AES; `aes_done: pass: .. fail: ..`. |
| `rng [n]` | `rng: health:` — стартовый тест RNG, выполненный в `IdfRadioPhy::new` при включённом RF; `rng: words:` — `n` слов (по умолчанию 4) через `fill_random` (`esp_fill_random` + тест на число повторов). После сбоя: `rng: refused`. |
| `eui64` | `factory_eui64()`: `esp_read_mac(ESP_MAC_IEEE802154)` в порядке отображения и в эфирном порядке, который использует стек. |
| `selftest` | Проверки, которым не нужно второе радио; завершаются строкой `selftest_done: pass: N fail: M`: диапазон мощности передачи и поддержка аппаратного автоматического ACK; `aes`; `rng`; `eui64`; проход ED по 11..26 (по 16 отсчётов, −100..+5 dBm); CCA + передача MAC beacon request на 11..26 (`sent`, повтор при `cca_busy`); аппаратное ожидание ACK на неиспользуемые PAN/адрес, заканчивающееся `no_ack`; ни одного сбоя `handle_done`, тайм-аута передачи или ED. |
| `cca`, `transmit_at`, `timed` | Явный ответ «не поддерживается»: IDF-бэкенд оценивает канал только в составе передачи и не умеет передавать по расписанию. |

## Проверки с двумя радио (с радиолабораторией nRF52840)

Это аппаратные этапы `esp-idf-radio` (руководство по платформе ESP32,
«Hardware gates»):

1. **Приём:** nRF `transmit <hex> repeat 100 10` → S31 `receive`: 100 строк
   `received:` с теми же PSDU и FCS; в `stats` rx = 100, overflow 0; в `info`
   `handle_done_failed: 0`.
2. **Передача:** S31 `transmit <hex> cca repeat 20 10` → nRF `receive`:
   20 кадров, FCS корректна.
3. **Аппаратный автоматический ACK и фильтр:** S31 `filter 1234 5678`; nRF
   `transmit <AR frame to 1234/5678> ack` → `acked`; на другой короткий адрес →
   `no_ack`; на EUI-64 S31 (`eui64`, расширенный адрес назначения) → `acked`.
4. **Ожидание ACK на S31:** S31 `transmit <AR frame> ack` на устройство,
   которое подтверждает кадры (радиолаборатория nRF этого не делает; как и для
   `tools/esp32s31-radio-lab`, это, например, MAC Data Request к соседнему
   координатору) → `acked` с `ack: frame_pending:` в том виде, как его выставило
   это устройство, а nRF захватывает оба кадра; в никуда → `no_ack`.
5. **Frame Pending:** S31 `filter 1234 0000`, `pending 1234 <child short> on`;
   nRF отправляет MAC Data Request (AR, сжатие PAN ID, источник — этот короткий
   адрес) на 1234/0000 через `transmit .. ack`: `acked`, и S31 выводит
   `poll: .. configured_frame_pending: 1`; после `pending .. off` следующий
   опрос выводит `configured_frame_pending: 0`. Это намерение драйвера; для
   бита FP в эфире нужен захват ACK (второй сниффер или вывод `received:` у
   nRF, если он выводит ACK).
6. **CCA:** nRF `transmit .. repeat 1000 5` на канале; S31
   `transmit .. cca repeat 20 10` сообщает о нескольких `cca_busy`.
7. **ED:** `ed 11..26` при известном источнике помех (передающий nRF).
8. **AES / RNG / EUI-64:** `aes`, `rng 16`, `eui64` (также входят в
   `selftest`).
9. **Стирание флеш-памяти и радио (H4):** эта лаборатория не проверяет (она
   не пишет во флеш-память).

## Результаты

| Этап | Результат (ESP32-S31 Function CoreBoard 1, 2026-12-10) |
|---|---|
| `selftest` | 38/38. Мощность передачи −24..21 dBm; KAT для AES и 16 случайных блоков совпадают с программным AES; тест работоспособности RNG; EUI-64 из eFuse; ED на 11..26 (по 16 отсчётов, без тайм-аутов); CCA + передача на 11..26 (`sent` с первой попытки); ожидание ACK в никуда заканчивается `no_ack` через 2,8 мс; 0 сбоев `handle_done`, тайм-аутов передачи или ED. |
| Передача | S31 `transmit` ×20 на канале 20: сниффер nRF52840 захватил 20/20 с корректной FCS. |
| Приём | nRF → S31 `receive`, 20 кадров с интервалом 50 мс в серии: 20/20 одноадресных и 20/20 широковещательных, в том числе после 20 с простоя; overflow 0, `crc_error` 0. |
| Фильтр и автоматический ACK | `filter 1234 5678`: кадры с AR на 0x5678 — 20/20 `acked` со стороны S31; на 0x5679 — 0/10 (`no_ack`). |
| Frame Pending | MAC Data Request от 0xABCD: без записи в таблице pending — 10/10 с настроенным FP = 0; с `pending 1234 abcd on` — 10/10 с настроенным FP = 1 (намерение драйвера для каждого кадра; тогда оно выводилось как `ack_frame_pending:`, теперь — `configured_frame_pending:`; запросы получили `acked`, но бит FP в эфире не захвачен: nRF был передатчиком). |
| Ожидание ACK на S31 | MAC Data Request к координатору соседней сети: 10/10 `acked`, `frame_pending: 0`; сниффер увидел 10 запросов и 10 ACK. |

Не охвачено: CCA при работающей глушилке, ED при известном источнике помех,
длительные прогоны, сосуществование с Wi-Fi и стирание флеш-памяти во время
приёма (H4; эта лаборатория не пишет во флеш-память).

## CI: почему только локально

Лаборатория собирается локально (в CI выполняется `cargo fmt --check`). Для
сборки в CI понадобился бы ESP-IDF v6.1.1 в кэше Actions этого репозитория:
около 1,0 ГБ даже без esp-clang и архивов загрузки, плюс около 0,35 ГБ дерева
сборки — столько кэширует zigbee-rs-hub для своего образа S31. В zigbee-rs нет
общего кэша ESP-IDF, поэтому каждый промах кэша означал бы загрузку и установку
3,5 ГБ, а такая запись вытесняла бы из кэша репозитория объёмом 10 ГБ задания
esp-hal и Cortex-M. Сам `esp-idf-radio` по-прежнему покрыт в CI (тесты на
хосте, проверка под цель S31 и проверка размещения в IRAM).

Измерено (2026-12-10, release, opt-level `s`, fat LTO): образ приложения
289 536 Б (раздел 3 МиБ), `bootloader.bin` 19 728 Б, `partition-table.bin`
3072 Б; `.iram0.text` 53 166 Б, `.dram0.data` 13 552 Б, `.dram0.bss`
11 112 Б. Колбэки радио линкуются по адресам 0x2F00_03xx–0x2F00_04xx
(`.iram0.text`), а их состояние — по 0x2F00_D8FC / 0x2F00_E934
(`.dram0.data`, внутренняя SRAM).
