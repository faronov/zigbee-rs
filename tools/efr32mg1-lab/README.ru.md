[English](README.md) | **Русский**
<!-- source: README.md sha256:7559753b135f -->

# Аппаратная лаборатория EFR32MG1P TRÅDFRI

Самостоятельная аппаратная диагностика с явными именами для подключённого
`EFR32MG1P132F256IM32`. Это не профили производственной прошивки, и в пакете
нет точек входа, выбираемых через фичи.

## Бинарники

| Бинарник | Назначение |
|---|---|
| `efr32mg1-diag-nv` | Запись и чтение ограниченного журнала прикладного NV |
| `efr32mg1-diag-em2` | Десять циклов RTCC/EM2 с контрольными значениями (canary) в сохраняемой SRAM |
| `efr32mg1-diag-crypto` | Проверка CRYPTO AES-128 по KAT и со сменой ключа до и после EM2 |
| `efr32mg1-diag-rtcc-time` | Таймер Embassy на RTCC плюс явные ожидания в EM2 |
| `efr32mg1-diag-radio-em2` | Сырая передача до и после повторных входов в EM2 |
| `efr32mg1-diag-sht` | Проба I2C/SHT3x и повторные измерения с проверкой CRC |
| `efr32mg1-diag-join` | Путь подключения, опроса, announce и дескрипторов без NV |
| `efr32mg1-diag-beacon` | Ограниченная проверка сырой передачи, затем активные сканирования |
| `efr32mg1-diag-spi` | Проба JEDEC-ID внешней флеш-памяти по USART0/SPI, только чтение |
| `efr32mg1-diag-pwm` | Плавное изменение яркости светодиода на PA0 через ШИМ TIMER0 CC0 |
| `efr32mg1-diag-ota-storage` | Проба резидентного загрузчика Gecko, хранилища и слотов, только чтение |
| `efr32mg1-diag-ota-write` | Разрушающая проверка стирания, записи и обратного чтения внешнего OTA-слота |
| `efr32mg1-diag-ota-install` | Однократная проверка размещения GBL, верификации и установки загрузчиком |

Собирайте из этого каталога, чтобы `.cargo/config.toml` задал целевую платформу
и скрипт линковщика, безопасный для загрузчика:

```bash
cargo build --release --bin efr32mg1-diag-nv
cargo build --release --bin efr32mg1-diag-em2
cargo build --release --bin efr32mg1-diag-crypto
cargo build --release --bin efr32mg1-diag-rtcc-time
cargo build --release --bin efr32mg1-diag-radio-em2
cargo build --release --bin efr32mg1-diag-sht
cargo build --release --bin efr32mg1-diag-join
cargo build --release --bin efr32mg1-diag-beacon
cargo build --release --bin efr32mg1-diag-spi
cargo build --release --bin efr32mg1-diag-pwm
cargo build --release --bin efr32mg1-diag-ota-storage
cargo build --release --bin efr32mg1-diag-ota-write
EFR32_GBL_PATH=/absolute/path/update.gbl \
  cargo build --release --bin efr32mg1-diag-ota-install
```

Проверяйте каждый ELF до создания HEX:

```bash
tools/verify-layout.py \
  target/thumbv7em-none-eabi/release/efr32mg1-diag-em2
tools/verify-layout.py \
  target/thumbv7em-none-eabi/release/efr32mg1-diag-crypto
tools/verify-layout.py \
  target/thumbv7em-none-eabi/release/efr32mg1-diag-ota-storage
```

## Безопасность памяти и флеш-памяти

```text
0x00000000..0x00003FFF  resident Gecko bootloader
0x00004000..0x00036FFF  selected diagnostic image
0x00037000..0x00038FFF  production security journal
0x00039000..0x00039FFF  Rust application NV
0x0003A000..0x0003FFFF  existing native NVM3
```

`efr32mg1-diag-nv` пишет только в `0x39000..0x39FFF`.
`diag-ota-write` намеренно стирает и программирует внешний OTA-слот 0 Gecko,
проверяет запись через границу смещения 256 и перед остановкой снова стирает
слот. Активацию он никогда не запрашивает. `diag-ota-install` — однократная
разрушающая проверка: он встраивает GBL, указанный в `EFR32_GBL_PATH`,
заменяет им внешний слот 0, проверяет его резидентным парсером и сразу
перезагружается в загрузчик для установки. Используйте его только с отдельно
проверенным GBL, содержащим только приложение и не выходящим за границу
внутреннего журнала. `diag-spi` отправляет только команду чтения JEDEC-ID.
`diag-ota-storage` вызывает только API загрузчика Gecko для обнаружения,
инициализации, получения информации, чтения слота и деинициализации; он не
стирает и не программирует хранилище, не меняет список загрузки и не
запрашивает установку. Ни одна команда в этом пакете не прошивает железо.
Никогда не используйте полное стирание (mass erase) с этой разметкой.

Бинарники компилируют общий исходный код таблицы векторов,
application-properties, журнала паник и сбоев и драйвера времени RTCC прямо в
каждый итоговый ELF. `diag-em2` исключает драйвер времени Embassy и сам владеет
минимальным обработчиком `RTCC`; все асинхронные диагностики включают
обработчик RTCC для Embassy. `diag-nv` не инициализирует ни то, ни другое.

Исторические сохраняемые записи этапов `sed-diag` и однократная проверка
`sed-migrate` выведены из оборота при разделении на продакшен и лабораторию.
Их прежние аппаратные результаты остаются в истории репозитория; это не
утверждение о точном образе текущей производственной прошивки, и это не
диагностики общего назначения.
