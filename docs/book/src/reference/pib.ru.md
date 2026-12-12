[English](pib.md) | **Русский**
<!-- source: pib.md sha256:cd0906bd68d6 -->

# Справочник атрибутов PIB

**PAN Information Base (PIB)** — интерфейс конфигурации уровня MAC, определённый в IEEE 802.15.4. Крейт `zigbee-mac` предоставляет атрибуты PIB через методы `mlme_get()` и `mlme_set()` трейта `MacDriver` (оба возвращают `Result<_, MacError>`). Типы находятся в `zigbee-mac/src/pib.rs`.

Бэкенды на основе общего `SoftMacCore` (nRF52, BL702, датчики и роутер на Telink, PHY6222, CC2340, ESP32-C6/H2 — поверх трейта `RadioPhy`) хранят состояние PIB в переносимой структуре `MacPib`; значения по умолчанию и правила проверки ниже относятся именно к `MacPib`. Бэкенды с собственной реализацией `MacDriver` (EFR32 и mock MAC) ведут своё состояние PIB, и значения по умолчанию у них могут отличаться.

```rust
use zigbee_mac::{PibAttribute, PibValue, MacDriver};

// Read current channel
let channel = mac.mlme_get(PibAttribute::PhyCurrentChannel).await?;

// Set short address after joining
mac.mlme_set(
    PibAttribute::MacShortAddress,
    PibValue::ShortAddress(ShortAddress(0x1234)),
).await?;
```

---

## Варианты PibAttribute

### Адресация (задаётся при подключении)

| Атрибут | ID | Тип PibValue | По умолчанию | Описание |
|-----------|----|---------------|---------|-------------|
| `MacShortAddress` | `0x53` | `ShortAddress` | `0xFFFF` (не назначен) | Собственный 16-битный короткий сетевой адрес. Назначается координатором при ассоциации. |
| `MacPanId` | `0x50` | `PanId` | `0xFFFF` (нет ассоциации) | Идентификатор PAN сети. Задаётся при подключении или при создании сети. |
| `MacExtendedAddress` | `0x6F` | `ExtendedAddress` | Передаётся в `MacPib::new` (бэкенд читает его из железа) | Собственный 64-битный адрес IEEE. В `MacPib` доступен для записи (обновляет фильтр адресов RX). |
| `MacCoordShortAddress` | `0x4B` | `ShortAddress` | `0xFFFF` | Короткий адрес родителя — координатора или роутера. Задаётся при ассоциации. |
| `MacCoordExtendedAddress` | `0x4A` | `ExtendedAddress` | `[0; 8]` | Расширенный адрес родителя — координатора или роутера. |

### Конфигурация сети

| Атрибут | ID | Тип PibValue | По умолчанию | Описание |
|-----------|----|---------------|---------|-------------|
| `MacAssociatedPanCoord` | `0x56` | `Bool` | `false` | `true`, если это устройство — координатор PAN. Задаётся при создании сети. |
| `MacRxOnWhenIdle` | `0x52` | `Bool` | `false` | Включён ли приёмник в простое. `true` для координаторов и роутеров, `false` для спящих конечных устройств (SED). Определяет, как к устройству обращаются при обнаружении сети. |
| `MacAssociationPermit` | `0x41` | `Bool` | `false` | Принимает ли устройство запросы ассоциации (подключение разрешено). Задаётся командами `permit_joining`. |

### Beacon (режим без beacon)

| Атрибут | ID | Тип PibValue | По умолчанию | Описание |
|-----------|----|---------------|---------|-------------|
| `MacBeaconOrder` | `0x47` | `U8` | `15` | Порядок beacon. Для Zigbee PRO **всегда 15** (режим без beacon). Значения > 15 отклоняются. |
| `MacSuperframeOrder` | `0x54` | `U8` | `15` | Порядок суперкадра. Для Zigbee PRO **всегда 15**. Значения > 15 отклоняются. |
| `MacBeaconPayload` | `0x45` | `Payload` | Пусто | Байты полезной нагрузки beacon. У координаторов и роутеров содержит данные NWK beacon. Не более 52 байт. |
| `MacBeaconPayloadLength` | `0x46` | `U8` | `0` | Длина полезной нагрузки beacon в байтах. Вычисляется из `MacBeaconPayload`; SET проходит, только если значение равно текущей длине. |

### Настройка TX/RX

| Атрибут | ID | Тип PibValue | По умолчанию | Описание |
|-----------|----|---------------|---------|-------------|
| `MacAutoRequest` | `0x42` | `Bool` | `true` | Автоматически отправлять data request после приёма beacon с установленным битом pending. Используется конечными устройствами, чтобы забрать буферизованные данные у родителя. |
| `MacMaxCsmaBackoffs` | `0x4E` | `U8` | `4` | Максимальное число попыток backoff CSMA-CA, после которого фиксируется отказ доступа к каналу. Диапазон: 0–5. |
| `MacMinBe` | `0x4F` | `U8` | `3` | Минимальная экспонента backoff для CSMA-CA (по умолчанию для 2,4 ГГц: 3). Должна быть ≤ `MacMaxBe` и ≤ 8. Чем меньше значение, тем агрессивнее доступ к каналу. |
| `MacMaxBe` | `0x57` | `U8` | `5` | Максимальная экспонента backoff для CSMA-CA. Диапазон: `MacMinBe`–8. |
| `MacMaxFrameRetries` | `0x59` | `U8` | `3` | Число повторных передач после отсутствия ACK. Диапазон: 0–7. |
| `MacMaxFrameTotalWaitTime` | `0x58` | `U32` | `0` | Максимальное время (в символах) ожидания кадра при косвенной передаче. Используется конечными устройствами, опрашивающими родителя. |
| `MacResponseWaitTime` | `0x5A` | `U8` | `32` | Максимальное время ожидания кадра-ответа (в единицах `aBaseSuperframeDuration`). Используется при ассоциации. |

### Порядковые номера

| Атрибут | ID | Тип PibValue | По умолчанию | Описание |
|-----------|----|---------------|---------|-------------|
| `MacDsn` | `0x4C` | `U8` | Начальное значение от бэкенда | Порядковый номер кадров данных и команд. Автоматически увеличивается при каждой передаче. |
| `MacBsn` | `0x49` | `U8` | Начальное значение от бэкенда | Порядковый номер beacon. Увеличивается при каждой передаче beacon. |

### Косвенная передача (координатор/роутер)

| Атрибут | ID | Тип PibValue | По умолчанию | Описание |
|-----------|----|---------------|---------|-------------|
| `MacTransactionPersistenceTime` | `0x55` | `U16` | `0x01F4` | Сколько (в единичных периодах) координатор хранит косвенные кадры для спящих дочерних устройств, прежде чем их отбросить. |

### Отладка / специальные

| Атрибут | ID | Тип PibValue | По умолчанию | Описание |
|-----------|----|---------------|---------|-------------|
| `MacPromiscuousMode` | `0x51` | `Bool` | `false` | При `true` радио принимает все кадры независимо от адресации. Используется для сниффинга и отладки. |

### Атрибуты PHY (через MAC GET/SET)

| Атрибут | ID | Тип PibValue | По умолчанию | Описание |
|-----------|----|---------------|---------|-------------|
| `PhyCurrentChannel` | `0x00` | `U8` | `11` | Текущий канал 2,4 ГГц (11–26; прочие значения отклоняются). Задаётся при создании сети или подключении. |
| `PhyChannelsSupported` | `0x01` | `U32` | `0x07FFF800` | Битовая маска поддерживаемых каналов (`ChannelMask::ALL_2_4GHZ`, биты 11–26). Только чтение: SET возвращает `PibError::ReadOnly`. |
| `PhyTransmitPower` | `0x02` | `I8` | `0` | Мощность передачи в дБм, применяется через `RadioPhy::set_tx_power`. Диапазон зависит от радиочасти. |
| `PhyCcaMode` | `0x03` | `U8` | `1` | Режим Clear Channel Assessment. Режим 1 — энергия выше порога. Фиксирован: принимается только `1`. |
| `PhyCurrentPage` | `0x04` | `U8` | `0` | Страница каналов. Для Zigbee 2,4 ГГц **всегда 0**; принимается только `0`. |

---

## Варианты PibValue

Перечисление `PibValue` — контейнер значений для всех операций PIB GET/SET:

| Вариант | Содержимое | Где используется |
|---------|---------------|---------|
| `Bool(bool)` | `bool` | `MacAssociatedPanCoord`, `MacRxOnWhenIdle`, `MacAssociationPermit`, `MacAutoRequest`, `MacPromiscuousMode` |
| `U8(u8)` | `u8` | `MacBeaconOrder`, `MacSuperframeOrder`, `MacBeaconPayloadLength`, `MacMaxCsmaBackoffs`, `MacMinBe`, `MacMaxBe`, `MacMaxFrameRetries`, `MacResponseWaitTime`, `MacDsn`, `MacBsn`, `PhyCurrentChannel`, `PhyCcaMode`, `PhyCurrentPage` |
| `U16(u16)` | `u16` | `MacTransactionPersistenceTime` |
| `U32(u32)` | `u32` | `MacMaxFrameTotalWaitTime`, `PhyChannelsSupported` |
| `I8(i8)` | `i8` | `PhyTransmitPower` |
| `ShortAddress(ShortAddress)` | `ShortAddress` (newtype над `u16`) | `MacShortAddress`, `MacCoordShortAddress` |
| `PanId(PanId)` | `PanId` (newtype над `u16`) | `MacPanId` |
| `ExtendedAddress(IeeeAddress)` | `[u8; 8]` | `MacExtendedAddress`, `MacCoordExtendedAddress` |
| `Payload(PibPayload)` | `PibPayload` (не более 52 байт) | `MacBeaconPayload` |

### PibPayload

Буфер полезной нагрузки beacon фиксированной ёмкости:

```rust
pub struct PibPayload {
    buf: [u8; 52],
    len: usize,
}

impl PibPayload {
    pub fn new() -> Self;                       // Empty payload
    pub fn from_slice(data: &[u8]) -> Option<Self>;  // None if > 52 bytes
    pub fn as_slice(&self) -> &[u8];            // Current content
}
```

### Вспомогательные методы доступа PibValue

Для каждого варианта есть метод доступа, возвращающий `Option`:

| Метод | Возвращает |
|--------|---------|
| `as_bool()` | `Option<bool>` |
| `as_u8()` | `Option<u8>` |
| `as_u16()` | `Option<u16>` |
| `as_u32()` | `Option<u32>` |
| `as_i8()` | `Option<i8>` |
| `as_short_address()` | `Option<ShortAddress>` |
| `as_pan_id()` | `Option<PanId>` |
| `as_extended_address()` | `Option<IeeeAddress>` |

---

## MacPib и проверка значений

```rust
impl MacPib {
    pub fn new(extended_address: IeeeAddress, dsn: u8, bsn: u8) -> Self;
    pub fn reset(&mut self, dsn: u8, bsn: u8);  // defaults, keeps the IEEE address
    pub fn get(&self, attr: PibAttribute) -> PibValue;
    pub fn set(&mut self, attr: PibAttribute, value: PibValue) -> Result<(), PibError>;
    pub fn next_dsn(&mut self) -> u8;            // returns current, then wraps +1
    pub fn next_bsn(&mut self) -> u8;
}
```

`set()` возвращает `PibError::ReadOnly` для `PhyChannelsSupported` и
`PibError::InvalidValue` при несовпадающем варианте `PibValue` или значении
вне диапазона. `SoftMacCore::set_pib()` проверяет значение на копии, применяет
аппаратные побочные эффекты через `RadioPhy` (канал, мощность TX, фильтр адресов,
RX-on-when-idle) и только после этого фиксирует изменения; оба варианта `PibError`
наружу выдаются как `MacError::InvalidParameter`.

---

## Константы и вспомогательные функции PHY

```rust
/// Base superframe duration in symbols (960)
pub const A_BASE_SUPERFRAME_DURATION: u32 = 960;

/// Symbol rate at 2.4 GHz in symbols/second
pub const SYMBOL_RATE_2_4GHZ: u32 = 62_500;

/// Calculate scan duration per channel in symbols
pub fn scan_duration_symbols(exponent: u8) -> u32;

/// Calculate scan duration per channel in microseconds
pub fn scan_duration_us(exponent: u8) -> u64;
```

| Длительность сканирования (экспонента) | Символы | Миллисекунды | Типичное применение |
|--------------------------|---------|--------------|-------------|
| 0 | 1 920 | 30,7 | Сверхбыстрое сканирование |
| 2 | 4 800 | 76,8 | Быстрое сканирование |
| 3 | 8 640 | 138 | Значение BDB по умолчанию (`scan_duration: 3`) |
| 4 | 16 320 | 261 | Обычное сканирование |
| 5 | 31 680 | 507 | Расширенное сканирование |
| 8 | 246 720 | 3 948 | Глубокое сканирование |

---

## Типовые сценарии

### Чтение текущего состояния сети

```rust
let short = mac.mlme_get(PibAttribute::MacShortAddress).await?
    .as_short_address().unwrap();
let pan = mac.mlme_get(PibAttribute::MacPanId).await?
    .as_pan_id().unwrap();
let channel = mac.mlme_get(PibAttribute::PhyCurrentChannel).await?
    .as_u8().unwrap();
```

### Настройка параметров передачи

```rust
// Fewer backoffs, more retries, lower min BE
mac.mlme_set(PibAttribute::MacMaxCsmaBackoffs, PibValue::U8(3)).await?;
mac.mlme_set(PibAttribute::MacMaxFrameRetries, PibValue::U8(5)).await?;
mac.mlme_set(PibAttribute::MacMinBe, PibValue::U8(2)).await?;
```

### Настройка спящего конечного устройства

```rust
// Disable RX during idle for battery saving
mac.mlme_set(PibAttribute::MacRxOnWhenIdle, PibValue::Bool(false)).await?;
// Enable auto data request after beacon
mac.mlme_set(PibAttribute::MacAutoRequest, PibValue::Bool(true)).await?;
```

### Регулировка мощности передачи

```rust
// Set to +4 dBm
mac.mlme_set(PibAttribute::PhyTransmitPower, PibValue::I8(4)).await?;
// Read back actual power (may be clamped by hardware)
let actual = mac.mlme_get(PibAttribute::PhyTransmitPower).await?;
```
