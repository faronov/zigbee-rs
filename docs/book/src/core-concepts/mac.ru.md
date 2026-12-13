[English](mac.md) | **Русский**
<!-- source: mac.md sha256:c3a3474bc319 -->

# Уровень MAC и бэкенды

Уровень MAC (Medium Access Control) — граница между платформенно-независимым
стеком Zigbee и аппаратно-зависимым радио 802.15.4. В zigbee-rs
**`MacDriver`** — базовая граница, достаточная для конечного устройства.
Бэкенды, которые действительно реализуют родительские примитивы,
дополнительно несут запечатанную (sealed) возможность **`ParentMacDriver`**.

```text
┌──────────────────────────────────────────┐
│  Zigbee Stack (NWK / APS / ZCL / BDB)    │  platform-independent
└───────────────┬──────────────────────────┘
                │ MacDriver trait
┌───────────────┴──────────────────────────┐
│  MAC backends: esp / nrf / bl702 / …      │  platform-specific
└──────────────────────────────────────────┘
```

Каждая аппаратная платформа предоставляет `MacDriver`; верхние уровни стека
никогда не обращаются к радио напрямую. Для сборки родителя или роутера
дополнительно нужен запечатанный маркер `ParentMacDriver` — стек не полагается
на методы по умолчанию, которые лишь изображают успех.

## Трейт `MacDriver`

`MacDriver` — асинхронный трейт с минимальным полным набором примитивов
MLME/MCPS, необходимых для работы Zigbee PRO R22. Все методы асинхронные,
чтобы поддерживать радио на прерываниях с Embassy или другими асинхронными
исполнителями.

```rust,ignore
pub trait MacDriver {
    // Scanning
    async fn mlme_scan(&mut self, req: MlmeScanRequest)
        -> Result<MlmeScanConfirm, MacError>;

    // Association
    async fn mlme_associate(&mut self, req: MlmeAssociateRequest)
        -> Result<MlmeAssociateConfirm, MacError>;
    async fn mlme_associate_response(&mut self, rsp: MlmeAssociateResponse)
        -> Result<(), MacError>;
    async fn mlme_disassociate(&mut self, req: MlmeDisassociateRequest)
        -> Result<(), MacError>;

    // Management (reset is synchronous)
    fn mlme_reset(&mut self, set_default_pib: bool)
        -> Result<(), MacError>;
    async fn mlme_start(&mut self, req: MlmeStartRequest)
        -> Result<(), MacError>;

    // PIB access
    async fn mlme_get(&self, attr: PibAttribute)
        -> Result<PibValue, MacError>;
    async fn mlme_set(&mut self, attr: PibAttribute, value: PibValue)
        -> Result<(), MacError>;

    // Polling (sleepy devices)
    async fn mlme_poll(&mut self)
        -> Result<Option<MacFrame>, MacError>;

    // Data service
    async fn mcps_data(&mut self, req: McpsDataRequest<'_>)
        -> Result<McpsDataConfirm, MacError>;
    async fn mcps_data_indication(&mut self)
        -> Result<McpsDataIndication, MacError>;

    // Capability query
    fn capabilities(&self) -> MacCapabilities;

    // Provided methods with defaults: mlme_poll_timeout,
    // mlme_poll_joined and mcps_data_indication_timeout (bounded waits),
    // plus the parent-only
    // primitives listed under "Parent capability boundary" below.
}
```

### Справочник методов

#### Сканирование

| Метод | Описание |
|--------|-------------|
| `mlme_scan(req)` | Выполняет сканирование ED, Active, Passive или Orphan. Сканирует каналы из `req.channel_mask` в течение `req.scan_duration`. Возвращает найденные дескрипторы PAN или измерения энергии. |

#### Ассоциация

| Метод | Описание |
|--------|-------------|
| `mlme_associate(req)` | Запрашивает ассоциацию с координатором на канале `req.channel`. При успехе возвращает назначенный короткий адрес. |
| `mlme_associate_response(rsp)` | Только для координатора/роутера. Отвечает на запрос ассоциации назначенным адресом или отказом. |
| `mlme_disassociate(req)` | Отправляет уведомление о диссоциации, чтобы покинуть PAN. |

#### Управление

| Метод | Описание |
|--------|-------------|
| `mlme_reset(set_default_pib)` | Сбрасывает MAC в исходное состояние. При `true` все атрибуты PIB сбрасываются к значениям по умолчанию. |
| `mlme_start(req)` | Запускает PAN (координатор) или начинает передачу beacon (роутер). Конечные устройства его не используют. |

#### Доступ к PIB

| Метод | Описание |
|--------|-------------|
| `mlme_get(attr)` | Читает атрибут MAC PIB (например, короткий адрес, PAN ID, канал). |
| `mlme_set(attr, value)` | Записывает атрибут MAC PIB. |

#### Опрос

| Метод | Описание |
|--------|-------------|
| `mlme_poll()` | Отправляет координатору MAC Data Request и возвращает ожидающий косвенный (indirect) кадр, если он есть. Спящие конечные устройства используют его, чтобы забрать данные из очереди. |
| `mlme_poll_joined()` | Штатный опрос конечного устройства, уже подключённого к сети (`ZigbeeNode::poll`). По умолчанию вызывает `mlme_poll`; `SoftMacCore` никогда не добавляет здесь резервный опрос с расширенным адресом источника, потому что родитель хранит кадры подключённого дочернего устройства по его короткому адресу. При подключении и rejoin резервный опрос сохраняется (`mlme_poll`/`mlme_poll_timeout`). |

#### Служба данных

| Метод | Описание |
|--------|-------------|
| `mcps_data(req)` | Передаёт кадр MAC на `req.dst_address` с заданными опциями (ACK, безопасность, косвенная передача). |
| `mcps_data_indication()` | Блокируется до приёма входящего кадра MAC от радио. Вызывающая сторона сама фильтрует по типу кадра и адресации. |

#### Запрос возможностей

| Метод | Описание |
|--------|-------------|
| `capabilities()` | Возвращает структуру `MacCapabilities`, описывающую, что поддерживает этот бэкенд. |

### `MacCapabilities`

```rust,ignore
pub struct MacCapabilities {
    /// Can act as PAN coordinator
    pub coordinator: bool,
    /// Can act as router (relay frames)
    pub router: bool,
    /// Autonomous MAC-level hardware security offload (not mere silicon AES)
    pub hardware_security: bool,
    /// Maximum frame payload size (typically 102 bytes)
    pub max_payload: u16,
    /// Minimum supported TX power
    pub tx_power_min: TxPower,
    /// Maximum supported TX power
    pub tx_power_max: TxPower,
}
```

## Доступные бэкенды

zigbee-rs поставляется с бэкендами MAC для широкого набора радио 802.15.4.
Каждый бэкенд включается feature-флагом Cargo:

| Бэкенд | Feature-флаг | Тип MAC | Текущий уровень проверки |
|---|---|---|---|
| ESP32-C6/H2/C5 | `esp32c6`, `esp32h2`, `esp32c5` (+ `esp-parent`, `pan-coordinator`) | `EspSoftMac` = `SoftMacCore<EspRadioPhy>`; роутер и NCP — `EspRouterMac` = `SoftMacCore<EspRadioPhy, Parent<..>>` | Конечное устройство, роутер и координатор ZRHP NCP; спящее конечное устройство, постоянно включённое конечное устройство и роутер на C6, роутер на C5 и NCP на H2/C6 проверены в лаборатории на железе; см. руководство по платформе ESP32 |
| ESP32-S31 | `esp32s31` | `EspSoftMac` / `EspRouterMac` (тот же бэкенд, линейка esp-hal 1.2 / esp-radio 1.0.0-beta.1) | постоянно включённое конечное устройство, роутер и ZRHP NCP проверены в лаборатории на железе; примитивы MAC проверены утилитой `tools/esp32s31-radio-lab`; спящий датчик, потомки роутера и OTA не проверены |
| Приложение ESP-IDF (любой чип ESP-IDF с 802.15.4; хостовый хаб на ESP32-S31) | платформенный крейт `esp-idf-radio` (zigbee-mac `esp-shared`) | `IdfSoftMac` / `IdfParentMac` = `SoftMacCore<IdfRadioPhy, …>` поверх C-драйвера ESP-IDF v6.1.1 | радиопримитивы проверены в лаборатории на ESP32-S31 (`tools/esp32s31-idf-radio-lab`); стек Zigbee на нём ещё не запускался; см. руководство по платформе ESP32 |
| nRF52840/52833 | `nrf52840`, `nrf52833` | `NrfSoftMac` = `SoftMacCore<NrfRadioPhy>` (датчик); `NrfIsrSoftMac` и `NrfRouterMac` поверх `NrfIsrRadioPhy` с feature `nrf-isr-phy` (постоянно включённое конечное устройство, роутер, NCP с `pan-coordinator`) | Конечное устройство, роутер и координатор ZRHP NCP; роутер на nRF52833 проверен на железе с ZHA; NCP на nRF52840 проверен в лаборатории на DK и PCA10059; см. руководство по платформе nRF |
| BL702 | `bl702` (+ `hardware-aes-bl702`) | `Bl702SoftMac` = `SoftMacCore<Bl702RadioPhy>` | Конечное устройство; ввод в сеть, сброс/возобновление, сон Idle и OTA для XT-ZB1 проверены на железе на одной плате (устаревший `Bl702Mac` на lmac154 удалён) |
| CC2340R5 | `cc2340` | `Cc2340SoftMac` = `SoftMacCore<Cc2340RadioPhy>` | Конечное устройство; на `SoftMacCore` (устаревший `Cc2340Mac` удалён) одна плата подключилась к ZHA, прошла interview, отправляла отчёты и возобновила работу после сброса (2026-11-22, прогон `LAES`). Измерения запуска радио, фильтрации кадров PBE и аппаратного auto-ACK получены до перехода. Энтропия: шум радио-АЦП → тесты работоспособности → CBC-MAC → AES-128 CTR_DRBG на `LAES` (проверено в лаборатории на одной плате); при сбое начальной инициализации отказывает в закрытую сторону (fail closed). |
| Датчики TLSR8258 | `tlsr8258` (+ `hardware-aes`) | `TelinkMac` = `SoftMacCore<TelinkRadioPhy>` | Конечное устройство; `telink` — псевдоним для совместимости |
| Роутер TLSR8258 | `tlsr8258` (+ `hardware-aes`) | `TelinkRouterMac` = `SoftMacCore<TelinkRadioPhy, Parent<8, 8, 0>>` | Роутер; подключение к ZHA, interview и возобновление после сброса проверены на железе на общем ядре; ни один потомок через него ещё не подключался (см. руководство по платформе Telink) |
| PHY6222/PHY6252 | `phy6222` (+ `phy6222-diag`) | `Phy6222SoftMac` = `SoftMacCore<Phy6222RadioPhy>` | Конечное устройство; на PB-03F-Kit (PHY6252) проверены на железе подключение, interview, отчёты, возобновление и тайминг ACK с ISR в SRAM; образы для EVK — только сборка и раскладка памяти |
| EFR32MG1 | `efr32` (+ `hardware-aes-efr32mg1`) | `Efr32Mac` = `SoftMacCore<Efr32RadioPhy, EndDevice, 1>` | Конечное устройство; после перехода на `SoftMacCore` проверены сборка, раскладка памяти и хостовые тесты (устаревший рукописный MLME удалён); более ранние подтверждения для TRÅDFRI получены до перехода, реальная установка OTA не проверена |
| EFR32MG22/MG21/MG24 | `efr32mg22`, `efr32mg21`, `efr32mg24` (PA и кварц выбирает плата) | `Efr32s2SoftMac` = `SoftMacCore<Efr32s2RadioPhy>`; роутер и NCP — `Efr32s2RouterMac` | Конечное устройство, роутер и координатор ZRHP NCP; на MG22 (BRD4183A) проверены на железе подключение к ZHA, interview, отчёты, возобновление и опрос в EM2; MG21 на ZBT-1 подключается к ZHA как постоянно включённое конечное устройство (проверено в лаборатории); роутер на MG24 (BRD4187A, EK2703A) и NCP (BRD4187A) проверены в лаборатории; BRD4181A — только сборка |
| CC26x2/CC13x2 | `cc26x2` | `Cc26x2SoftMac`; роутер и NCP — `Cc26x2RouterMac` = `SoftMacCore<Cc26x2RadioPhy, Parent<..>>` | Роутер на ZBDongle-P (CC2652P) подключился к ZHA и прошёл interview; NCP на CC2652P7 — только сборка; см. руководство по платформе CC26x2 |
| STM32WB55 | `stm32wb` | `Stm32wbMac` (MAC 802.15.4 от ST на CPU2 через IPCC, не `SoftMacCore`) | Роутер (`ParentMacDriver`, `coordinator: false`); подключение к ZHA и interview в роли роутера проверены на железе; см. руководство по платформе STM32WB |
| Mock | `mock` | `MockMac` | только хостовый `ParentMacDriver`; тесты роутера/координатора/Trust Center |

Все реальные бэкенды реализуют примитивы конечного устройства. Запечатанный
`ParentMacDriver` реализуют общая родительская роль `SoftMacCore`
(`SoftMacCore<P, Parent<..>>`, MAC роутера в образах роутеров на программном
MAC), `Stm32wbMac` для STM32WB и `MockMac`. Они сообщают `router: true`;
родительская роль сообщает `coordinator: true` только с feature
`pan-coordinator` крейта `zigbee-mac`, который включают образы ZRHP NCP
(`Stm32wbMac` всегда сообщает `false`). MAC конечного устройства использует
`MacCapabilities::non_parent`.

### Общий программный MAC: `SoftMacCore`

Большинство бэкендов больше не реализуют `MacDriver` вручную.
`SoftMacCore<P, R = EndDevice, RX>` (`zigbee-mac/src/soft_mac.rs`) один раз
реализует сканирование, ассоциацию, опрос, CSMA-CA, повторы, ожидание ACK и
отложенный приём поверх тонкого чип-специфичного `RadioPhy`
(`zigbee-mac/src/phy.rs`) и `PlatformServices`
(`zigbee-mac/src/platform.rs`: монотонное время, задержка, энтропия).
Необязательное поведение выбирается на этапе компиляции:

- типом-маркером `RadioPhy::Tx` — `SoftwareTx` (программные CSMA-CA и
  ожидание ACK), `AckWaitTx` (ISR/радио ждёт Imm-Ack; PHY62x2) или `FullTx`
  (HAL выполняет CSMA-CA, повторы и ожидание ACK; TLSR8258);
- параметром роли `R` — `EndDevice` нулевого размера или
  `Parent<EVENTS, ASSOC, PENDING>` (`zigbee-mac/src/soft_mac/parent.rs`) с
  ответами на beacon, orphan и ассоциацию и косвенной доставкой через
  frame-pending;
- глубиной сохраняемого приёма `RX`.

Все реальные бэкенды теперь работают на `SoftMacCore`. Контракт `RadioPhy` и
статус портов описаны в разделе
[Портирование программного MAC](../advanced/soft-mac-porting.ru.md), а размер
MAC в каждом образе, измеренный `tools/mac-footprint.py`, — в разделе
[Размер прошивки](../advanced/firmware-size.ru.md#базовая-линия-размера-после-унификации-mac).

### Выбор бэкенда

Включите в `Cargo.toml` ровно один бэкенд:

```toml
[dependencies]
zigbee-mac = { path = "../zigbee-mac", features = ["esp32c6"] }
```

Протокол и общее приложение остаются платформенно-независимыми, но порт —
это не только смена feature. Корень композиции должен также выбрать:

- запуск чипа и конкретный `MacDriver`;
- крейт ресурсов платы;
- идентификацию, профиль, политику, хранилище, скрипт компоновщика и OTA
  продукта;
- узкие адаптеры пробуждения, статуса, датчиков, супервизора и диагностики.

Используйте [руководства по платформам](../platform-guides/nrf.ru.md), чтобы
выбирать только среди путей, уровень проверки которых отвечает требованиям
продукта. Бэкенд, который только компилируется, не является рекомендацией для
рабочего продукта.

## Бэкенд Mock

Feature `mock` предоставляет `MockMac` — полностью рабочую реализацию MAC в
памяти для тестирования:

```rust,ignore
use zigbee_mac::mock::MockMac;

// Create with a specific IEEE address
let mac = MockMac::new([0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77]);

let device = ZigbeeDevice::builder(mac)
    .device_type(DeviceType::EndDevice)
    .build();
```

`MockMac` имитирует ответы на сканирование, ассоциацию и передачу данных. Это
полезно для интеграционных тестов и конвейеров CI, где нет радиооборудования.

## Как написать свой `MacDriver`

Для нового радио 802.15.4 лучше реализовать `RadioPhy` и переиспользовать
`SoftMacCore` (см. [Портирование программного MAC](../advanced/soft-mac-porting.ru.md));
рукописный `MacDriver` нужен, только если ядро радио само выполняет MAC.
Каркас трейта:

```rust,ignore
use zigbee_mac::*;

pub struct MyRadioMac {
    // Your radio peripheral handle, state, buffers, etc.
}

impl MacDriver for MyRadioMac {
    async fn mlme_scan(&mut self, req: MlmeScanRequest) -> Result<MlmeScanConfirm, MacError> {
        // 1. Configure radio for the requested scan type
        // 2. For each channel in req.channel_mask:
        //    - Set radio to channel
        //    - Send beacon request (active scan) or listen (passive/ED)
        //    - Collect responses for scan_duration
        // 3. Return collected PAN descriptors or ED values
        todo!()
    }

    async fn mlme_associate(&mut self, req: MlmeAssociateRequest) -> Result<MlmeAssociateConfirm, MacError> {
        // 1. Set radio to req.channel
        // 2. Send Association Request command frame to req.coord_address
        // 3. Wait for Association Response (with timeout)
        // 4. Return assigned short address
        todo!()
    }

    async fn mlme_associate_response(&mut self, rsp: MlmeAssociateResponse) -> Result<(), MacError> {
        // PARENT-ONLY. Leave this returning `Err(MacError::Unsupported)` unless
        // you are also implementing the other parent primitives and
        // `ParentMacDriver` — see "Parent capability boundary" below.
        Err(MacError::Unsupported)
    }

    async fn mlme_disassociate(&mut self, req: MlmeDisassociateRequest) -> Result<(), MacError> {
        // Send Disassociation Notification frame
        todo!()
    }

    fn mlme_reset(&mut self, set_default_pib: bool) -> Result<(), MacError> {
        // Reset radio hardware, optionally reset PIB to defaults
        todo!()
    }

    async fn mlme_start(&mut self, req: MlmeStartRequest) -> Result<(), MacError> {
        // PARENT-ONLY. Starting a PAN asserts that this device will answer
        // Beacon Requests, admit children and deliver indirect transactions.
        // Until your backend implements `ParentMacDriver`, delegate to the
        // shared helper so the request shape is still validated and the
        // missing capability is reported explicitly instead of being
        // swallowed by an `Ok(())` that only retunes the radio.
        start_requires_parent_capability(&req)
    }

    async fn mlme_get(&self, attr: PibAttribute) -> Result<PibValue, MacError> {
        // Read PIB attribute from your stored state or hardware registers
        todo!()
    }

    async fn mlme_set(&mut self, attr: PibAttribute, value: PibValue) -> Result<(), MacError> {
        // Write PIB attribute to your stored state and configure hardware
        todo!()
    }

    async fn mlme_poll(&mut self) -> Result<Option<MacFrame>, MacError> {
        // Send Data Request to coordinator, wait for response
        todo!()
    }

    async fn mcps_data(&mut self, req: McpsDataRequest<'_>) -> Result<McpsDataConfirm, MacError> {
        // Build 802.15.4 frame from req, transmit via radio with CSMA-CA
        // If req.tx_options.ack_tx, wait for ACK
        todo!()
    }

    async fn mcps_data_indication(&mut self) -> Result<McpsDataIndication, MacError> {
        // Wait for incoming frame from radio (interrupt-driven)
        // Parse 802.15.4 header, return payload + addressing
        todo!()
    }

    fn capabilities(&self) -> MacCapabilities {
        // A new backend starts life without parent capability: the
        // `MacDriver` parent primitives above are still `Unsupported`
        // defaults, so it can neither relay for a network nor admit
        // children. `non_parent()` forces `coordinator: false` and
        // `router: false`, which makes the dishonest claim unrepresentable.
        //
        // Do NOT hand-write `MacCapabilities { router: true, .. }` to "enable"
        // a router: the runtime arms parent servicing from these flags and
        // `zigbee-bdb` gates network formation on `coordinator`, so an
        // untruthful flag arms parent mode over primitives that can only
        // fail. Router construction is separately blocked by the sealed
        // `ParentMacDriver` bound described below.
        MacCapabilities::non_parent(102, TxPower(-20), TxPower(8))
    }
}
```

> **Совет:** для примитивов конечного устройства (тайминг сканирования,
> повторы CSMA-CA, ожидание ACK, обработка опроса) изучите общий
> `SoftMacCore` (`zigbee-mac/src/soft_mac.rs`) и один из его бэкендов
> `RadioPhy`, например `zigbee-mac/src/efr32s2`. Для родительских
> примитивов — ответа на beacon, ответа на
> ассоциацию, orphan realignment и косвенной доставки через frame-pending —
> примерами в дереве служат общая родительская роль `SoftMacCore`
> (`zigbee-mac/src/soft_mac/parent.rs`, используется роутером TLSR8258 поверх
> `zigbee-mac/src/telink/radio_phy.rs`) и хостовый `MockMac`.

## Справочник примитивов MAC

Уровень MAC использует структурированные типы request/confirm/indication,
соответствующие сервисным примитивам IEEE 802.15.4.

### Примитивы сканирования

```rust,ignore
pub struct MlmeScanRequest {
    pub scan_type: ScanType,        // Ed, Active, Passive, Orphan
    pub channel_mask: ChannelMask,  // Which channels to scan
    pub scan_duration: u8,          // Duration exponent (0-14)
}

pub struct MlmeScanConfirm {
    pub scan_type: ScanType,
    pub pan_descriptors: PanDescriptorList,   // Up to 16 discovered PANs
    pub energy_list: EdList,                  // Up to 16 ED results
}
```

**Типы сканирования:**

| Тип | Описание |
|------|-------------|
| `ScanType::Ed` | Измерение энергии шума на каждом канале |
| `ScanType::Active` | Отправка запросов beacon и сбор ответов |
| `ScanType::Passive` | Прослушивание beacon без передачи |
| `ScanType::Orphan` | Поиск своего координатора после потери синхронизации |

**Длительность сканирования:** время на каждом канале равно
`aBaseSuperframeDuration × (2^n + 1)` символов (каждый по 16 мкс).
Типичные значения:

| Экспонента | Время на канал | Применение |
|----------|-----------------|----------|
| 3 | ~138 мс | Быстрое сканирование |
| 5 | ~507 мс | Обычное сканирование |
| 7 | ~1,98 с | Тщательное сканирование |

### Примитивы ассоциации

```rust,ignore
pub struct MlmeAssociateRequest {
    pub channel: u8,                    // Channel to associate on
    pub coord_address: MacAddress,      // Coordinator address
    pub capability_info: CapabilityInfo, // Our capabilities
}

pub struct CapabilityInfo {
    pub device_type_ffd: bool,     // Full Function Device
    pub mains_powered: bool,
    pub rx_on_when_idle: bool,     // false = sleepy
    pub security_capable: bool,
    pub allocate_address: bool,    // Request short address
}

pub struct MlmeAssociateConfirm {
    pub short_address: ShortAddress,   // Assigned address (or 0xFFFF on failure)
    pub status: AssociationStatus,     // Success, PanAtCapacity, PanAccessDenied
}
```

### Примитивы данных

```rust,ignore
pub struct McpsDataRequest<'a> {
    pub src_addr_mode: AddressMode,    // None, Short, Extended
    pub dst_address: MacAddress,
    pub payload: &'a [u8],            // Up to MAX_MAC_PAYLOAD (127) bytes
    pub msdu_handle: u8,               // Handle for TX confirmation
    pub tx_options: TxOptions,
}

pub struct TxOptions {
    pub ack_tx: bool,          // Request ACK from receiver
    pub frame_pending: bool,   // Set Frame Pending in the MAC header
    pub indirect: bool,        // Indirect TX (for sleepy children)
    pub security_enabled: bool, // MAC-level security
}

pub struct McpsDataIndication {
    pub src_address: MacAddress,
    pub dst_address: MacAddress,
    pub lqi: u8,                // Link Quality (0-255)
    pub payload: MacFrame,      // Received frame data
    pub security_use: bool,
}
```

### `MacFrame` — буфер кадра без выделения памяти

`MacFrame` — буфер фиксированного размера (127 байт), который хранит данные
принятого кадра без выделения памяти в куче:

```rust,ignore
pub struct MacFrame {
    buf: [u8; MAX_MAC_PAYLOAD],  // 127 bytes
    len: usize,
}

impl MacFrame {
    pub fn from_slice(data: &[u8]) -> Option<Self>;
    pub fn as_slice(&self) -> &[u8];
    pub fn len(&self) -> usize;
    pub fn is_empty(&self) -> bool;
}
```

## `MacError` — типы ошибок

Все методы `MacDriver` возвращают `Result<_, MacError>`:

```rust,ignore
pub enum MacError {
    NoBeacon,             // No beacon received during scan
    InvalidParameter,     // Invalid parameters supplied
    RadioError,           // Hardware radio failure
    ChannelAccessFailure, // CSMA-CA failed (channel busy)
    NoAck,                // No acknowledgement received
    FrameTooLong,         // Frame exceeds PHY maximum
    Unsupported,          // Operation not supported by backend
    SecurityError,        // MAC security processing failed
    TransactionOverflow,  // Indirect queue full
    TransactionExpired,   // Indirect frame expired before delivery
    ScanInProgress,       // Another scan is already running
    TrackingOff,          // Lost superframe tracking
    AssociationDenied,    // Coordinator denied association
    PanAtCapacity,        // PAN has no room for more devices
    NoData,               // No data frame within timeout (poll)
    Other,                // Unclassified error
}
```

## PibAttribute и PibValue — интерфейс настройки MAC

Уровень NWK настраивает MAC через операции get/set над PIB (PAN Information
Base). Это стандартный механизм настройки IEEE 802.15.4.

### Справочник PibAttribute

#### Адресация (задаётся при подключении)

| Атрибут | ID | Описание | По умолчанию |
|-----------|-----|-------------|---------|
| `MacShortAddress` | 0x53 | Собственный 16-битный адрес NWK | 0xFFFF (не назначен) |
| `MacPanId` | 0x50 | PAN ID нашей сети | 0xFFFF (не ассоциировано) |
| `MacExtendedAddress` | 0x6F | Собственный 64-битный адрес IEEE | Из оборудования |
| `MacCoordShortAddress` | 0x4B | Короткий адрес родителя | — |
| `MacCoordExtendedAddress` | 0x4A | Расширенный адрес родителя | — |

#### Настройка сети

| Атрибут | ID | Описание |
|-----------|-----|-------------|
| `MacAssociatedPanCoord` | 0x56 | Это координатор PAN? |
| `MacRxOnWhenIdle` | 0x52 | Приём в режиме простоя (false = спящее) |
| `MacAssociationPermit` | 0x41 | Принимаются ли запросы на подключение? |

#### Beacon (для режима без beacon в Zigbee PRO всегда 15/15)

| Атрибут | ID | Описание |
|-----------|-----|-------------|
| `MacBeaconOrder` | 0x47 | Интервал beacon (всегда 15) |
| `MacSuperframeOrder` | 0x54 | Длительность суперкадра (всегда 15) |
| `MacBeaconPayload` | 0x45 | Байты полезной нагрузки beacon |
| `MacBeaconPayloadLength` | 0x46 | Длина полезной нагрузки beacon |

#### Настройка TX/RX

| Атрибут | ID | Описание | По умолчанию |
|-----------|-----|-------------|---------|
| `MacMaxCsmaBackoffs` | 0x4E | Максимум повторов CSMA-CA | 4 |
| `MacMinBe` | 0x4F | Минимальная экспонента backoff | 3 |
| `MacMaxBe` | 0x57 | Максимальная экспонента backoff | 5 |
| `MacMaxFrameRetries` | 0x59 | Максимум повторов при отсутствии ACK | 3 |

Другие атрибуты: `MacAutoRequest` (0x42), `MacMaxFrameTotalWaitTime`
(0x58), `MacResponseWaitTime` (0x5A), `MacDsn` (0x4C), `MacBsn` (0x49),
`MacTransactionPersistenceTime` (0x55, для родителей) и `MacPromiscuousMode`
(0x51).

#### Атрибуты PHY (доступны через MAC GET/SET)

| Атрибут | ID | Описание |
|-----------|-----|-------------|
| `PhyCurrentChannel` | 0x00 | Рабочий канал (11–26) |
| `PhyChannelsSupported` | 0x01 | Битовая маска поддерживаемых каналов |
| `PhyTransmitPower` | 0x02 | Мощность передачи в дБм |
| `PhyCcaMode` | 0x03 | Режим Clear Channel Assessment |
| `PhyCurrentPage` | 0x04 | Страница каналов (для 2,4 ГГц всегда 0) |

### PibValue

`PibValue` — размеченное объединение (tagged union) для операций get/set над
PIB:

```rust,ignore
pub enum PibValue {
    Bool(bool),
    U8(u8),
    U16(u16),
    U32(u32),
    I8(i8),
    ShortAddress(ShortAddress),
    PanId(PanId),
    ExtendedAddress(IeeeAddress),
    Payload(PibPayload),           // Variable-length beacon payload (max 52 bytes)
}
```

Для безопасного приведения к конкретному типу есть удобные методы доступа
(`as_bool()`, `as_u8()`, `as_short_address()` и т. д.).

## Граница родительской возможности: `ParentMacDriver`

Не каждый бэкенд MAC может быть родителем. Чтобы принимать и обслуживать
дочерние устройства, нужны родительские операции 802.15.4: ответ на beacon по
запросу, индикация ассоциации → ответ с ACK Frame Pending, а также события
Data Request от дочерних устройств с косвенной доставкой (frame-pending).
Базовый трейт `MacDriver` оставляет эти примитивы (`mlme_beacon_response`,
`set_indirect_data_pending`, `mcps_indirect_data`, `mac_command_event`,
`mac_command_event_timeout`) с реализациями по умолчанию
`Unsupported`/`NoData`, поэтому бэкенду **конечного устройства** достаточно
реализовать только `MacDriver`.

Бэкенд, который действительно переопределяет эти примитивы, заявляет об этом,
реализуя трейт-маркер возможности. Этот трейт **запечатан**:

```rust,ignore
pub trait ParentMacDriver: MacDriver + sealed::SealedParent {}
```

`ParentMacDriver` реализуют только бэкенды, которые действительно могут быть
родителем (общая роль `SoftMacCore<P, Parent<..>>`, используемая образами
роутеров и NCP, `Stm32wbMac` для STM32WB и хостовый `MockMac`). Его супертрейт
`sealed::SealedParent` можно назвать только внутри `zigbee-mac`, поэтому
трейт могут реализовать **только проверенные бэкенды MAC внутри дерева
репозитория** — произвольный сторонний крейт не может подделать эту
возможность и разблокировать сборку роутера. Это *проверенное ревью заявление
о возможности*, а не доказательство, проверяемое компилятором: система типов
не может убедиться, что бэкенд действительно отвечает на Beacon Request и
доставляет косвенные данные, поэтому честность заявления обеспечивает именно
запечатывание. Для нового родительского бэкенда нужны
`impl sealed::SealedParent` внутри крейта и `impl ParentMacDriver` — именно в
этот момент родительское поведение проходит ревью.

Бэкенд, который лишь удовлетворяет реализациям `MacDriver` по умолчанию,
**не должен** реализовывать этот трейт. Это позволяет runtime ограничивать
сборку роутера настоящим родительским MAC, а не одним только feature
`router` в Cargo — см.
[Координатор и роутер](../advanced/coordinator-router.ru.md#роли-рантайма).

### Что родительский бэкенд должен реализовать на самом деле

У всех шести примитивов ниже есть реализации по умолчанию
`Unsupported`/`NoData`. Предварительное условие для `impl ParentMacDriver` —
переопределить **каждый** из них реальным поведением:

| примитив | требуемое родительское поведение |
|---|---|
| `mlme_associate_response` | Сохранить ответ как ограниченную косвенную транзакцию, взвести ACK Frame Pending для EUI-64 подключающегося устройства и передать ответ только после его Data Request с расширенным адресом. |
| `mlme_beacon_response` | Выдать beacon по запросу в ответ на Beacon Request. |
| `mlme_orphan_response` | Ответить на orphan notification кадром Coordinator Realignment; при `associated_member == false` ничего не передавать. |
| `set_indirect_data_pending` | Поддерживать **ограниченный** набор source-match для каждого дочернего устройства, который определяет бит Frame Pending в ACK на Data Request этого устройства. |
| `mcps_indirect_data` | Передать одну уже извлечённую из очереди косвенную транзакцию. |
| `mac_command_event` / `..._timeout` | Выдавать события Beacon Request, Association Request, Data Request и Orphan Notification, не теряя параллельно принятые кадры данных. |

Жёсткое аппаратное ограничение — `set_indirect_data_pending`: IEEE 802.15.4
требует, чтобы подтверждение ушло с антенны в пределах `aTurnaroundTime`
(192 мкс) после принятого кадра. Поэтому решение о Frame Pending должно
приниматься прямо на пути ACK — на практике в ISR или в аппаратной таблице
source-match. Никакой цикл опроса в это время не уложится. Именно поэтому,
а не из-за feature `router` в Cargo, большинство бэкендов в дереве
поддерживают только конечное устройство.

### Честное объявление возможностей

Пока этих примитивов нет, бэкенд сообщает свой дескриптор через
`MacCapabilities::non_parent(max_payload, tx_power_min, tx_power_max)`,
который принудительно задаёт `coordinator: false` и `router: false`, а на
MLME-START отвечает через `start_requires_parent_capability(&req)`. Оба
находятся в `zigbee-mac::primitives` и общие для всех неродительских
бэкендов, поэтому граница описана в одном месте.

Эти флаги несут реальную нагрузку, а не служат документацией: runtime
включает родительское обслуживание по `capabilities().router` /
`.coordinator`, а формирование сети в `zigbee-bdb` зависит от
`.coordinator`. Бэкенд, заявивший `router: true` и оставивший реализации по
умолчанию, включил бы родительский режим поверх примитивов, которые могут
вернуть только `Unsupported`.

Бэкенд с родительской возможностью вместо этого проверяет запрос через
`validate_router_start(&req)` — он принимает только форму Zigbee без beacon
(`beacon_order == superframe_order == 15`, `pan_coordinator == false`, канал
11..=26, PAN ID не широковещательный), — а затем применяет собственную
настройку радио. `MacCapabilities::coordinator` остаётся *отдельным*
заявлением, которое пока не делает ни один аппаратный бэкенд в дереве,
поэтому запуск в роли координатора PAN отклоняется с `Unsupported` на всех
платформах.
