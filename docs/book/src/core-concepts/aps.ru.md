[English](aps.md) | **Русский**
<!-- source: aps.md sha256:df8a64b13ba0 -->

# Уровень APS

**Подуровень поддержки приложений (Application Support Sub-layer, APS)** —
это мост между вашим приложением и сетевым уровнем Zigbee. Каждый раз, когда
вы отправляете команду ZCL, передаёте отчёт об атрибуте или получаете
сообщение от другого устройства, данные проходят через уровень APS. Его можно
представить как *почтовую службу* сети Zigbee: он работает с адресами,
отслеживает доставку, шифрует письма и собирает слишком большие посылки из
частей.

```text
┌──────────────────────────────────────┐
│  ZDO / ZCL / Application             │
└──────────────┬───────────────────────┘
               │ APSDE-DATA / APSME-*
┌──────────────┴───────────────────────┐
│  APS Layer (zigbee-aps)              │
│  ├── apsde:     data service         │
│  ├── apsme:     management entity    │
│  ├── aib:       APS information base │
│  ├── binding:   binding table        │
│  ├── group:     group table          │
│  ├── frames:    APS frame codec      │
│  ├── fragment:  reassembly (+ TX)    │
│  └── security:  APS encryption       │
└──────────────┬───────────────────────┘
               │ NLDE-DATA / NLME-*
┌──────────────┴───────────────────────┐
│  NWK Layer (zigbee-nwk)              │
└──────────────────────────────────────┘
```

Крейт `zigbee-aps` — это библиотека `#![no_std]`: как и весь остальной
zigbee-rs, он собирается для микроконтроллеров без операционной системы.

## Структура `ApsLayer`

Центральный тип — `ApsLayer<M: MacDriver>`. Он владеет уровнем NWK и всем
состоянием уровня APS: таблицей привязок, таблицей групп, материалом
безопасности, отбраковкой дубликатов, отслеживанием ACK и сборкой фрагментов.

```rust
use zigbee_aps::ApsLayer;
use zigbee_nwk::NwkLayer;

// Create the APS layer by wrapping an existing NWK layer.
let aps = ApsLayer::new(nwk_layer);
```

Напрямую `ApsLayer` создают редко: его оборачивают более высокоуровневые
`ZdoLayer` и `BdbLayer`. Но до него всегда можно добраться:

```rust
// From a BdbLayer, reach the APS layer
let aps: &ApsLayer<_> = bdb.zdo().aps();

// Or get a mutable reference
let aps_mut = bdb.zdo_mut().aps_mut();
```

### Основные методы доступа

| Метод | Возвращает | Назначение |
|---|---|---|
| `aps.nwk()` | `&NwkLayer<M>` | Чтение состояния NWK (NIB, таблица соседей, …) |
| `aps.nwk_mut()` | `&mut NwkLayer<M>` | Отправка кадров NWK, подключение/выход из сети |
| `aps.aib()` | `&Aib` | Чтение атрибутов APS Information Base |
| `aps.aib_mut()` | `&mut Aib` | Запись атрибутов AIB |
| `aps.binding_table()` | `&BindingTable` | Просмотр записей привязок |
| `aps.binding_table_mut()` | `&mut BindingTable` | Добавление/удаление привязок |
| `aps.group_table()` | `&GroupTable` | Просмотр членства в группах |
| `aps.group_table_mut()` | `&mut GroupTable` | Добавление/удаление групп |
| `aps.security()` | `&ApsSecurity` | Просмотр link key |
| `aps.security_mut()` | `&mut ApsSecurity` | Добавление/удаление link key |
| `aps.fragment_rx()` | `&FragmentReassembly` | Просмотр состояния сборки фрагментов |

## Режимы адресации

Отправляя данные через уровень APS, вы выбираете *режим адресации*: он
говорит уровню, как найти получателя. Перечисление `ApsAddressMode` описывает
четыре режима, определённые спецификацией Zigbee:

```rust
#[repr(u8)]
pub enum ApsAddressMode {
    /// Indirect — look up destinations in the binding table
    Indirect  = 0x00,
    /// Group — deliver to all members of a 16-bit group
    Group     = 0x01,
    /// Direct (short) — 16-bit NWK address + endpoint
    Short     = 0x02,
    /// Direct (extended) — 64-bit IEEE address + endpoint
    Extended  = 0x03,
}
```

А `ApsAddress` содержит само значение адреса:

```rust
pub enum ApsAddress {
    Short(ShortAddress),    // e.g. ShortAddress(0x1A2B)
    Extended(IeeeAddress),  // e.g. [0x00, 0x12, …, 0xFF]
    Group(u16),             // e.g. 0x0001
}
```

### Прямая адресация (unicast)

Самый распространённый режим. Вы указываете 16-битный короткий адрес
получателя (или 64-битный адрес IEEE) и номер endpoint. Сообщение доставляется
ровно одному устройству и одному endpoint.

```rust
use zigbee_aps::{ApsAddress, ApsAddressMode, ApsTxOptions};
use zigbee_aps::apsde::ApsdeDataRequest;
use zigbee_types::ShortAddress;

let payload = [0x01, 0x00]; // ZCL frame bytes

let req = ApsdeDataRequest {
    dst_addr_mode: ApsAddressMode::Short,
    dst_address: ApsAddress::Short(ShortAddress(0x1A2B)),
    dst_endpoint: 1,
    profile_id: 0x0104,        // Home Automation
    cluster_id: 0x0006,        // On/Off cluster
    src_endpoint: 1,
    payload: &payload,
    tx_options: ApsTxOptions {
        ack_request: true,     // request APS-level ACK
        ..ApsTxOptions::default()
    },
    radius: 0,                 // 0 = use default NWK radius
    alias_src_addr: None,
    alias_seq: None,
};

// Send — returns Ok(ApsdeDataConfirm) with the APS counter used
let confirm = aps.apsde_data_request(&req).await?;
```

### Косвенная адресация (через таблицу привязок)

При косвенной адресации получателя вы не указываете вовсе: куда пойдёт кадр,
решает **таблица привязок** (binding table).

```rust
let req = ApsdeDataRequest {
    dst_addr_mode: ApsAddressMode::Indirect,
    dst_address: ApsAddress::Short(ShortAddress(0x0000)), // ignored
    dst_endpoint: 0,  // ignored — determined by binding table
    profile_id: 0x0104,
    cluster_id: 0x0006,
    src_endpoint: 1,   // looked up in binding table
    payload: &payload,
    tx_options: ApsTxOptions::default(),
    radius: 0,
    alias_src_addr: None,
    alias_seq: None,
};
```

`apsde_data_request` лишь проверяет, что
`binding_table.find_by_source(our_ieee, src_endpoint, cluster_id)` находит хотя
бы одну запись (иначе — `ApsStatus::NoBoundDevice`), и затем отправляет один
кадр с *косвенным* режимом доставки координатору (`0x0000`); по отдельным
привязкам кадр не размножается. Отчёты об атрибутах в `zigbee-runtime` сами
разрешают привязки (`report_destinations` в `event_loop.rs`) и отправляют по
одному прямому unicast- или групповому кадру на каждую запись привязки. Если
привязок нет, отчёт уходит координатору.

### Групповая адресация (multicast)

Групповая адресация доставляет сообщение каждому устройству, которое
зарегистрировало данный групповой адрес в своей таблице групп. Так в Zigbee
работают «комнаты» и «сцены»: один кадр доходит до всех светильников в
гостиной.

```rust
let req = ApsdeDataRequest {
    dst_addr_mode: ApsAddressMode::Group,
    dst_address: ApsAddress::Group(0x0001), // group 1
    dst_endpoint: 0xFF,                     // broadcast endpoint
    // ...
    tx_options: ApsTxOptions::default(),    // no ACK for groups
    ..
};
```

### Широковещательная рассылка

Для broadcast нет отдельного варианта `ApsAddressMode`: используется
`ApsAddressMode::Short` с одним из стандартных широковещательных адресов NWK
(любой адрес `>= 0xFFF8` отправляется в режиме широковещательной доставки
APS):

| Адрес | Значение |
|---|---|
| `0xFFFF` | Все устройства |
| `0xFFFD` | Все устройства с rx-on-when-idle (роутеры + конечные устройства с сетевым питанием) |
| `0xFFFC` | Все роутеры (+ координатор) |

## Стандартные endpoint и профили

Уровень APS определяет несколько констант, которые будут встречаться часто:

```rust
pub const ZDO_ENDPOINT: u8      = 0x00;  // Zigbee Device Object
pub const MIN_APP_ENDPOINT: u8  = 0x01;  // First application endpoint
pub const MAX_APP_ENDPOINT: u8  = 0xF0;  // Last application endpoint
pub const BROADCAST_ENDPOINT: u8 = 0xFF; // Deliver to all endpoints

pub const PROFILE_ZDP: u16              = 0x0000; // Zigbee Device Profile
pub const PROFILE_HOME_AUTOMATION: u16  = 0x0104; // HA profile
pub const PROFILE_SMART_ENERGY: u16     = 0x0109; // SE profile
pub const PROFILE_ZLL: u16             = 0xC05E; // Zigbee Light Link
pub const PROFILE_WILDCARD: u16        = 0xFFFF; // matches any profile
```

Endpoint 0 всегда зарезервирован за ZDO (Zigbee Device Object, который
отвечает за обнаружение, привязки и управление). Кластеры вашего приложения
располагаются на endpoint 1–240.

## Параметры передачи (TX Options)

Битовое поле `ApsTxOptions` управляет поведением для каждого кадра:

```rust
pub struct ApsTxOptions {
    pub security_enabled: bool,       // APS link-key encryption
    pub use_nwk_key: bool,            // Use NWK key instead of link key
    pub ack_request: bool,            // Request an APS ACK
    pub fragmentation_permitted: bool, // Allow automatic fragmentation
    pub include_extended_nonce: bool,  // Include IEEE addr in security header
}
```

Если `ack_request` равно `true`, уровень APS регистрирует кадр во внутренней
таблице отслеживания ACK (8 одновременно ожидаемых ACK с feature `router`,
4 без неё) и выполняет до 3 повторных передач, если ACK не пришёл.

Запрос с `security_enabled` должен быть unicast: групповые и
широковещательные кадры отклоняются с `SecurityFail`. Полезная нагрузка больше
`APS_MAX_PAYLOAD` (80 байт) фрагментируется, только если установлен
`fragmentation_permitted`; без feature `fragmentation` такой запрос
завершается ошибкой `AsduTooLong`.

## Таблица привязок

Таблица привязок сопоставляет *(адрес источника, endpoint источника, кластер)*
одному или нескольким получателям. На ней держится **косвенная адресация**:
когда вы отправляете кадр с `ApsAddressMode::Indirect`, уровень APS ищет здесь
подходящие записи.

### Модель данных

```rust
/// A single binding table entry.
pub struct BindingEntry {
    pub src_addr: IeeeAddress,     // our IEEE address
    pub src_endpoint: u8,          // our endpoint (1-240)
    pub cluster_id: u16,           // e.g. 0x0006 (On/Off)
    pub dst_addr_mode: BindingDstMode,
    pub dst: BindingDst,           // where to send
}

/// Destination can be unicast or group.
pub enum BindingDst {
    Group(u16),
    Unicast { dst_addr: IeeeAddress, dst_endpoint: u8 },
}
```

Таблица вмещает до **`MAX_BINDING_ENTRIES` (32)** записей в
`heapless::Vec` фиксированной ёмкости — без выделения памяти в куче.

### Создание привязок

Есть два удобных конструктора:

```rust
use zigbee_aps::binding::BindingEntry;

// Unicast binding: our ep 1, On/Off cluster → remote device ep 1
let entry = BindingEntry::unicast(
    our_ieee,           // source IEEE address
    1,                  // source endpoint
    0x0006,             // On/Off cluster
    remote_ieee,        // destination IEEE address
    1,                  // destination endpoint
);

// Group binding: our ep 1, On/Off cluster → group 0x0001
let entry = BindingEntry::group(
    our_ieee,
    1,
    0x0006,
    0x0001,             // group address
);
```

### Управление привязками

Через `BindingTable`:

```rust
let table = aps.binding_table_mut();

// Add — returns Err(entry) if table full or duplicate
table.add(entry).ok();

// Remove — returns true if found
table.remove(&src_addr, src_endpoint, cluster_id, &dst);

// Query
for entry in table.find_by_source(&our_ieee, 1, 0x0006) {
    // each matching destination for indirect sends
}

// Iterate all entries
for entry in table.entries() {
    println!("{:?}", entry);
}

table.len();       // number of entries
table.is_full();   // true if 32 entries
table.clear();     // remove all
```

### APSME Bind / Unbind

Формальные примитивы управления Zigbee вызываются через методы `ApsLayer`:

```rust
use zigbee_aps::apsme::{ApsmeBindRequest, ApsmeBindConfirm};
use zigbee_aps::binding::BindingDstMode;

let req = ApsmeBindRequest {
    src_addr: our_ieee,
    src_endpoint: 1,
    cluster_id: 0x0006,
    dst_addr_mode: BindingDstMode::Extended,
    dst_addr: remote_ieee,
    dst_endpoint: 1,
    group_address: 0,
};

let confirm: ApsmeBindConfirm = aps.apsme_bind(&req);
assert_eq!(confirm.status, ApsStatus::Success);

// To unbind:
let confirm = aps.apsme_unbind(&req);
```

## Таблица групп

Таблица групп сопоставляет 16-битные групповые адреса локальным endpoint.
Когда приходит кадр, адресованный группе, уровень APS доставляет его каждому
endpoint, входящему в эту группу.

```rust
let gt = aps.group_table_mut();

// Add endpoint 1 to group 0x0001
assert!(gt.add_group(0x0001, 1));

// Add endpoint 2 to the same group
assert!(gt.add_group(0x0001, 2));

// Check membership
assert!(gt.is_member(0x0001, 1));  // true
assert!(!gt.is_member(0x0001, 3)); // false

// Remove endpoint 1 from the group
gt.remove_group(0x0001, 1);

// Remove endpoint 2 from ALL groups at once
gt.remove_all_groups(2);

// Inspect
for group in gt.groups() {
    println!("Group 0x{:04X}: endpoints {:?}",
        group.group_address,
        group.endpoint_list);
}
```

Ёмкость: до **`MAX_GROUPS`** групп (16 с feature `router`, 4 без неё), в
каждой — до **`MAX_ENDPOINTS_PER_GROUP` (8)** endpoint.

### Управление группами через APSME

Формальные примитивы управления:

```rust
use zigbee_aps::apsme::{ApsmeAddGroupRequest, ApsmeRemoveGroupRequest};

let confirm = aps.apsme_add_group(&ApsmeAddGroupRequest {
    group_address: 0x0001,
    endpoint: 1,
});
assert_eq!(confirm.status, ApsStatus::Success);

let confirm = aps.apsme_remove_group(&ApsmeRemoveGroupRequest {
    group_address: 0x0001,
    endpoint: 1,
});
```

## Фрагментация

Оконная фрагментация по R22 §2.2.8.4.5 (передача и сборка ASDU размером до
**`APS_MAX_FRAGMENTED_ASDU` = 256 байт**, не более
`APS_MAX_FRAGMENT_BLOCKS` = 16 блоков) включается в сборку только с
Cargo feature `fragmentation`, которую включает `router`. В образах конечных
устройств она выключена: тогда у `FragmentReassembly` нет слотов, слишком
большие отправки завершаются ошибкой `AsduTooLong`, а принятые фрагменты
отбрасываются (`DEFRAG_UNSUPPORTED`).

С этой feature контекст `FragmentReassembly` ведёт **4 одновременных сеанса
сборки** с `router` (1 без неё). Вызывать фрагментацию напрямую не нужно — она
работает незаметно:

1. **На стороне отправителя**: если `ApsTxOptions::fragmentation_permitted`
   равно `true`, а полезная нагрузка превышает `APS_MAX_PAYLOAD` (80 байт),
   уровень APS отправляет её пронумерованными блоками по одному: следующий идёт
   после подтверждения предыдущего, а блок без подтверждения повторяется через
   1,5 с, не более трёх раз. Это окно 1, как в профиле Home Automation и у
   устройств других производителей; окно у обеих сторон должно совпадать, но ни
   один кадр его не передаёт. Получатель с большим окном (у этого стека до NCP
   0.1.14 было 8) на одиночный блок не отвечает. Поэтому, если блок 0 и все его
   повторы остались без ответа, отправитель один раз меняет режим и отправляет
   всё сообщение целиком, а недостающее повторяет снова не более трёх раз.
   Засчитываются только блоки, названные в подтверждении. Транзакция
   заканчивается не позже чем через 6 с на блок: 24 с для 4 блоков самого
   длинного сообщения, 36 с для 6 блоков сообщения с защитой APS.

2. **На стороне получателя**: `FragmentReassembly` сохраняет каждый блок по его
   номеру для сеанса `(src_addr, aps_counter)`, отвечает оконным
   подтверждением R22 (номер блока + битовое поле ACK) для своего окна
   `apsMaxWindowSize` (1..=8, по умолчанию 1) и доставляет ASDU, как только
   получены все блоки. Другой первый блок (содержимое, число блоков или адресация)
   с тем же счётчиком начинает сборку заново: его отправитель перезапустился.

3. **Тайм-аут**: истечение срока отсчитывается по монотонным часам платформы
   из `aps.age_dup_table()`: транзакция, окно приёма которой не сдвигалось в
   течение `APS_FRAGMENT_RX_TIMEOUT_US` (`apscAckWaitDuration × (1 +
   apscMaxFrameRetries)` = 6 с), отбрасывается. Старый метод
   `fragment_rx_mut().age_entries()` ничего не делает и оставлен для
   совместимости.

```rust
// In your periodic tick handler:
aps.age_dup_table(); // also expires stale reassembly sessions
```

### API фрагментов (для опытных)

Если нужно изучить состояние сборки:

```rust
let frag = aps.fragment_rx_mut();

// Offer one block; the outcome carries the windowed ACK to send
match frag.insert_block(
    now_us,          // platform monotonic time
    window_size,     // apsMaxWindowSize
    src_addr,        // sender short addr
    src_ieee,        // Option<IeeeAddress>
    aps_counter,     // APS counter
    fragmentation,   // FRAG_FIRST / FRAG_SUBSEQUENT sub-field
    block_field,     // block count (first) or block number (subsequent)
    fingerprint,     // of the first block with its header, else 0
    &fragment_data,
) {
    FragmentOutcome::Complete { ack } => {
        let mut asdu = [0u8; APS_MAX_FRAGMENTED_ASDU];
        if let Some(len) = frag.take_reassembled(src_addr, src_ieee, aps_counter, &mut asdu) {
            process(&asdu[..len]);
            frag.finalize_delivered(); // free delivered sessions
        }
    }
    FragmentOutcome::Pending { ack, .. } => { /* send ack if Some */ }
    FragmentOutcome::Rejected => { /* drop without acknowledging */ }
}
```

## Безопасность APS

Безопасность APS обеспечивает **сквозное шифрование** между двумя конкретными
устройствами поверх общесетевого шифрования NWK. Сетевой ключ NWK есть у всех
устройств сети, а link key (ключ канала) APS знают только две общающиеся
стороны.

### Типы ключей

```rust
pub enum ApsKeyType {
    TrustCenterMasterKey    = 0x00, // pre-installed
    TrustCenterLinkKey      = 0x01, // shared with TC
    NetworkKey              = 0x02, // shared by all devices
    ApplicationLinkKey      = 0x03, // between two app devices
}
```

`0x04` — это **не** APS StandardKeyType для распределённого глобального
ключа. В эфире `0x04` обозначает link key Trust Center в командах
Transport-Key/Request-Key. Глобальный link key распределённой безопасности —
это отдельная предустановленная конфигурация, из которой выводится начальный
ключ Key-Transport; он никогда не добавляется в таблицу ключей APS как пятый
`ApsKeyType`.

**Общеизвестный link key Trust Center по умолчанию** — это ASCII-строка
`"ZigBeeAlliance09"` (её заранее загружает `ApsSecurity::new()`; заменить её
можно через `set_default_tc_link_key()`):

```rust
pub const DEFAULT_TC_LINK_KEY: [u8; 16] = [
    0x5A, 0x69, 0x67, 0x42, 0x65, 0x65, 0x41, 0x6C,
    0x6C, 0x69, 0x61, 0x6E, 0x63, 0x65, 0x30, 0x39,
];
```

Этот ключ предустановлен в каждом устройстве Zigbee 3.0. При подключении
Trust Center (центр доверия) шифрует им настоящий сетевой ключ, чтобы
безопасно передать его по радио.

Распределённые сети вместо него используют сертифицированный глобальный link
key конкретного продукта. В `zigbee-rs` намеренно нет значения по умолчанию
для production:

```rust,ignore
device.set_distributed_security_link_key(product::DISTRIBUTED_SECURITY_KEY);
```

Публичный тестовый ключ BDB `D0..DF` предназначен только для
сертификационных тестов; поставлять его как production-ключ нельзя.

### Таблица link key

Структура `ApsSecurity` хранит таблицу из не более чем
**`MAX_KEY_TABLE_ENTRIES`** link key (16, или 32 с feature `trust-center`):

```rust
pub struct ApsLinkKeyEntry {
    pub partner_address: IeeeAddress,
    pub key: AesKey,                        // [u8; 16]
    pub key_type: ApsKeyType,
    outgoing_frame_counter: u32,
    outgoing_frame_counter_limit: u32,      // durably reserved upper bound
    pub incoming_frame_counter: u32,
    pub incoming_frame_counter_valid: bool,
}
```

Каждая запись связывает IEEE-адрес партнёра со 128-битным ключом AES и
независимыми счётчиками кадров для защиты от повторов (replay). Исходящие
значения счётчика выдаются только ниже надёжно зарезервированной границы
`outgoing_frame_counter_limit`. Запись создаёт `ApsLinkKeyEntry::new`. У
NCP-координатора (`global-aps-counter`) вместо этого один общий исходящий
счётчик на все ключи.

#### Окна защиты от повторов принадлежат ключу, а не партнёру

R22 §4.4.1 привязывает состояние безопасности APS к *записи пары ключей* —
паре (адрес партнёра, тип ключа). Поэтому у партнёра, у которого есть и link
key Trust Center, и прикладной link key, **два** независимых пространства
счётчиков. `ApsKeyOrigin` называет такую запись (или один из двух
предустановленных глобальных ключей: у них нет записи и, следовательно, нет
счётчика на партнёра):

```rust
pub enum ApsKeyOrigin {
    KeyPair { partner: IeeeAddress, key_type: ApsKeyType },
    PreconfiguredGlobal,  // centralized well-known TC link key
    DistributedGlobal,    // distributed-security global link key
}
```

Входящий защищённый кадр не называет запись, которой он защищён: идентификатор
ключа лишь выбирает вариант вывода (data/key-transport/key-load) от *какого-то*
link key. Поэтому путь приёма перебирает записи-кандидаты для источника
(`ApsSecurity::key_pairs_for`, сначала ключ Trust Center), проверяет окно
защиты от повторов каждого кандидата *до* расшифровки им и фиксирует счётчик
в той записи, чей MIC действительно прошёл проверку
(`check_frame_counter_for` / `commit_frame_counter_for`).

### Примитивы управления ключами

```rust
// Distribute a key to another device (each primitive returns an ApsStatus)
aps.apsme_transport_key(&ApsmeTransportKeyRequest {
    dst_address: remote_ieee,
    key_type: ApsKeyType::ApplicationLinkKey,
    key: my_app_key,
    key_seq_number: 0, // used only for NetworkKey
    // Durable outgoing-counter reservation for a transported link key;
    // None for NetworkKey
    link_key_counter_reservation: Some(reservation),
}).await;

// Request a key from the Trust Center
aps.apsme_request_key(&ApsmeRequestKeyRequest {
    dst_address: tc_ieee,
    key_type: ApsKeyType::TrustCenterLinkKey,
    partner_address: None,
}).await;

// Switch all devices to a new network key
aps.apsme_switch_key(&ApsmeSwitchKeyRequest {
    dst_address: broadcast_ieee,
    key_seq_number: 1,
}).await;

// Verify a TC link key
aps.apsme_verify_key(&ApsmeVerifyKeyRequest {
    dst_address: tc_ieee,
    key_type: ApsKeyType::TrustCenterLinkKey,
}).await;
```

### Заголовок безопасности APS

Когда безопасность APS включена, перед полезной нагрузкой добавляется
вспомогательный заголовок:

```text
┌───────────────────────────────────────────────────────┐
│ Security Control (1 byte)                              │
│  ├── Security Level    (bits 0-2)                      │
│  ├── Key Identifier    (bits 3-4)                      │
│  └── Extended Nonce    (bit 5)                          │
├───────────────────────────────────────────────────────┤
│ Frame Counter (4 bytes LE)                              │
│ Source Address (8 bytes) — if Extended Nonce bit set    │
│ Key Sequence Number (1 byte) — if Key ID = Network Key │
└───────────────────────────────────────────────────────┘
```

Уровень безопасности по умолчанию — **ENC-MIC-32** (шифрование AES-CCM +
4-байтовый код целостности сообщения, MIC).

## APS Information Base (AIB)

Структура `Aib` содержит всю конфигурацию уровня APS — по аналогии с PIB
уровня MAC и NIB уровня NWK:

```rust
pub struct Aib {
    pub aps_designated_coordinator: bool,  // true if this is the TC
    pub aps_channel_mask: u32,             // 2.4 GHz channel bitmask
    pub aps_use_extended_pan_id: IeeeAddress,
    pub aps_use_insecure_join: bool,       // default: true
    pub aps_interframe_delay: u8,          // ms between frames (default: 10)
    pub aps_max_window_size: u8,           // fragmentation window (default: 1)
    pub aps_max_frame_retries: u8,         // fragment retries (default: 3)
    pub aps_duplicate_rejection_timeout: u16, // ms (default: 10000)
    pub aps_trust_center_address: IeeeAddress,
    pub aps_security_enabled: bool,        // default: true
    pub aps_outgoing_frame_counter: u32,
    // ... channel quality attributes
}
```

Атрибуты читаются и записываются через интерфейс APSME-GET / APSME-SET:

```rust
use zigbee_aps::aib::AibAttribute;

// Read
let is_tc = aps.apsme_get_bool(AibAttribute::ApsDesignatedCoordinator)?;
let window = aps.apsme_get_u8(AibAttribute::ApsMaxWindowSize)?;
let mask = aps.apsme_get_u32(AibAttribute::ApsChannelMaskList)?;

// Write
aps.apsme_set_bool(AibAttribute::ApsSecurityEnabled, true);
aps.apsme_set_u8(AibAttribute::ApsInterframeDelay, 20);
```

## `ApsStatus` — все варианты

Каждая операция APS возвращает код `ApsStatus`:

| Вариант | Значение | Смысл |
|---|---|---|
| `Success` | `0x00` | Запрос выполнен успешно |
| `AsduTooLong` | `0xA0` | Полезная нагрузка слишком велика, а фрагментация не поддерживается |
| `DefragDeferred` | `0xA1` | Принятый фрагмент не удалось собрать |
| `DefragUnsupported` | `0xA2` | Устройство не поддерживает фрагментацию |
| `IllegalRequest` | `0xA3` | Значение параметра вне допустимого диапазона |
| `InvalidBinding` | `0xA4` | Unbind не выполнен — запись не найдена |
| `InvalidParameter` | `0xA5` | Неизвестный идентификатор атрибута AIB |
| `NoAck` | `0xA6` | APS ACK не получен (после всех повторов) |
| `NoBoundDevice` | `0xA7` | Косвенная отправка, но подходящей записи привязки нет |
| `NoShortAddress` | `0xA8` | Групповая отправка, но подходящей записи группы нет |
| `TableFull` | `0xA9` | Таблица привязок или групп заполнена |
| `UnsecuredKey` | `0xAA` | Кадр защищён link key, но ключ не найден |
| `UnsupportedAttribute` | `0xAB` | Неизвестный атрибут AIB в GET/SET |
| `SecurityFail` | `0xAD` | Получен незащищённый кадр |
| `DecryptionError` | `0xAE` | Ошибка расшифровки или аутентификации кадра APS |
| `InsufficientSpace` | `0xAF` | Недостаточно буферов для операции |
| `NotFound` | `0xB0` | В таблице привязок нет подходящей записи |

## Отбраковка дубликатов

Уровень APS ведёт **таблицу отбраковки дубликатов** (16 записей с feature
`router`, 4 без неё). В ней запоминаются недавно увиденные пары
`(src_addr, aps_counter)`, CRC-32 заголовка APS и содержимого (у
фрагментированного сообщения — его первого блока) и монотонное время последней
копии. Это не даёт доставить один и тот же кадр дважды, когда отправитель не
получил подтверждение и повторяет его или когда работают повторные передачи на
уровне NWK. Другой кадр с тем же счётчиком доставляется. Собственный счётчик
после каждого перезапуска начинается с другого значения, чтобы получатели не
принимали новые кадры за повторы.

Записи истекают через `aib.aps_duplicate_rejection_timeout` (по умолчанию
10000 мс) после последней копии по монотонным часам платформы: это дольше паузы
между двумя копиями одного кадра, даже если промежуточные копии потеряны (4,5 с
у этого стека, до 9 с у других). На спящем устройстве записи живут 129,5 с: его
родитель может хранить кадр до 64 с, отправитель ждёт столько же и ещё 1,5 с,
прежде чем повторить его, а повтор ждёт следующего опроса. Срок не зависит от
того, как часто вы
вызываете `aps.age_dup_table()`; периодический вызов лишь раньше освобождает
слоты.

## Отслеживание ACK и повторные передачи

При отправке с `ack_request: true` уровень APS:

1. Регистрирует кадр в таблице ACK (8 слотов с `router`, 4 без неё) и
   помечает его монотонным временем передачи.
2. Запускает счётчик повторов (по умолчанию 3 повтора).
3. Повторно передаёт кадр, когда полный интервал `apscAckWaitDuration` прошёл
   без ACK, а затем ждёт ещё один полный интервал до следующего повтора (кадр,
   защищённый на уровне APS, защищается заново со свежим счётчиком кадров —
   см. ниже).
4. После исчерпания повторов сообщает `ApsStatus::NoAck`.

`apscAckWaitDuration` — константа R22, равная `0.05 × 2 × nwkcMaxDepth`
секунд; при `nwkcMaxDepth = 15` в этом стеке это 1,5 с, экспортируемые как
`zigbee_aps::APS_ACK_WAIT_DURATION_US`. Интервал измеряется по монотонным
микросекундным часам платформы, **а не** по тому, как часто приложение
вызывает `age_ack_table()`. Поэтому устройство, выполняющее обслуживание
каждые несколько миллисекунд, и устройство, выполняющее его раз в секунду,
ведут себя одинаково. Повторы по числу вызовов отправили бы все четыре копии
одного unicast-кадра в эфир за несколько десятков миллисекунд и сдались бы
задолго до того, как могло бы прийти хоть одно подтверждение.

```rust
// In your periodic tick handler:
let retransmissions = aps.age_ack_table();
for retransmission in retransmissions.iter() {
    // Each entry carries the destination of the original unicast: an APS
    // retry repeats that transmission, it never becomes a broadcast.
    aps.nwk_mut()
        .nlde_data_request(retransmission.dst_addr, radius, &retransmission.frame, true, false)
        .await;
}
```

### Защищённые повторы шифруются заново, а не воспроизводятся

Unicast-кадр, защищённый на уровне APS, отслеживается в **открытом** виде
(заголовок APS плюс незашифрованная полезная нагрузка) вместе с
`ApsKeyOrigin`, которым он был защищён. `age_ack_table()` заново шифрует
каждый повтор *следующим* значением счётчика кадров этой записи пары ключей.

Повторная отправка сохранённого шифротекста повторила бы nonce CCM*, что
запрещено R22 §4.4.1.1. Любой получатель с защитой APS от повторов — включая
этот стек — отбросит такой повтор, и защищённый unicast-кадр, первая копия
которого потерялась, так и не смог бы получить подтверждение. Заголовок APS
копируется без изменений, поэтому счётчик APS, по которому сопоставляются
подтверждение и отбраковка дубликатов у получателя (R22 §2.2.5.1.1.5),
одинаков на протяжении всей транзакции.

Если запись пары ключей удалена или её надёжно зарезервированный диапазон
исходящего счётчика исчерпан, повтор **отбрасывается**, а транзакция
освобождается: он никогда не отправляется с устаревшим счётчиком.

### Подтверждение принятых кадров

Приём устроен симметрично: любой unicast-кадр APS, пришедший с установленным
битом запроса подтверждения, ставит в очередь `PendingApsAck`, который среда
выполнения отправляет из `process_incoming` до диспетчеризации кадра. Это
касается **и кадров данных, и командных кадров APS** на любом пути — включая
команду `Tunnel`, которая завершается досрочно, чтобы переслать вложенный ключ
подключающемуся дочернему устройству, вместо того чтобы выдать data
indication. Слот ожидания один, и `send_pending_aps_ack()` забирает его,
поэтому подтверждение никогда не отправляется дважды и никогда не остаётся
висеть, чтобы потом уйти с чужим счётчиком APS вместе с посторонним кадром.

Для них используются разные форматы подтверждения (R22 §2.2.5.1.1.5):

| Подтверждаемый кадр | `ack_format` | Содержимое ACK                                      |
| ------------------- | ------------ | --------------------------------------------------- |
| Данные              | `0`          | frame control, endpoint, кластер, профиль, счётчик  |
| Команда             | `1`          | только frame control и счётчик APS                  |

Подтверждение команды, которое *формирует* этот стек, занимает в эфире ровно
два октета. Оно защищено на уровне сети, но никогда не защищается на уровне
APS, и формируется только после активации сетевого ключа: Transport-Key,
доставляющий этот первый ключ, подтвердить нельзя, и никакое устаревшее
подтверждение не остаётся в очереди для более позднего кадра.

Подтверждение означает *приём*, а не согласие:

- дубликат отбрасывается **после** того, как подтверждение для него
  сформировано заново (R22 §2.2.4.1.3): дубликат появляется только потому,
  что отправитель не получил первый ACK, и молчание гарантирует, что он
  продолжит повторять;
- команда, которая затем не проходит проверку безопасности, всё равно
  подтверждается;
- запрос, прикладной ответ на который потом не удаётся сформировать или
  передать, всё равно подтверждается.

Формирование подтверждений команд сохранено для координаторов, которые
устанавливают этот бит. Общий механизм подтверждений R22 определяет этот
формат, хотя R22 §4.4.10 обычно предписывает сбрасывать бит в командах APS;
более поздние редакции и реальные устройства используют подтверждаемые
unicast-команды.

### Приём защищённого подтверждения в формате команды

Партнёр может прислать само подтверждение команды защищённым на уровне APS.
Захват трафика ZiGate v3.23 со старым путём `Verify-Key`, ошибочно
защищённым на уровне APS, содержал frame control `0x32`:

```text
0x32  Ack frame type, unicast delivery, ack_format = 1, security = 1
0x9A  APS counter — echoes the Verify-Key it acknowledges
0x00  auxiliary security control: data key, OTA level 0, no extended nonce
….    4-octet auxiliary frame counter
….    4-octet MIC over a zero-length encrypted payload
```

Всего одиннадцать октетов. Правильный разбор целиком зависит от
`ack_format`: если прочитать кадр как подтверждение данных, вспомогательный
заголовок безопасности будет принят за поля endpoint/кластер/профиль, и
подтверждение так и не совпадёт с кадром, который его вызвал.

Правильный разбор по-прежнему нужен для общей надёжности APS, но
подтверждение — лишь свидетельство приёма кадра. Оно не несёт результата
проверки хеша Verify-Key и никогда не может завершить проверку link key Trust
Center.

R22, таблица 4-7 и §4.4.7.1.3, требуют, чтобы сам `Verify-Key` был **не
зашифрован на уровне APS**. Поэтому стек отправляет команду так:

```text
0x41  command, unicast, APS security = 0, acknowledgement requested
....  APS counter
0x0F  Verify-Key
0x04  Trust Center link-key type
....  local IEEE address and 16-byte keyed hash
```

Охватывающий кадр NWK остаётся защищённым. Вспомогательного заголовка
безопасности APS и MIC нет, а уникальный исходящий счётчик безопасности TCLK
не расходуется. Бит запроса подтверждения сохранён ради совместимости с уже
установленными устройствами, но BDB ждёт аутентифицированного успешного
`Confirm-Key`, прежде чем зафиксировать завершение commissioning.

## Собираем всё вместе

Вот полный пример взаимодействия с уровнем APS в типичном приложении Zigbee:

```rust
// 1. Set up security — the well-known TC link key is preloaded; override it
//    only if your product uses a different preconfigured key
aps.security_mut().set_default_tc_link_key(DEFAULT_TC_LINK_KEY);

// 2. Join a network (handled by BDB steering, but conceptually:)
//    ... network steering happens ...

// 3. Create a binding for attribute reports
let entry = BindingEntry::unicast(
    our_ieee, 1, 0x0402, // Temperature Measurement cluster
    coordinator_ieee, 1,
);
aps.binding_table_mut().add(entry).unwrap();

// 4. Send a temperature report via indirect addressing
//    (the runtime's reporting instead resolves each binding to a direct send)
let report_payload = build_zcl_report(temperature);
let req = ApsdeDataRequest {
    dst_addr_mode: ApsAddressMode::Indirect,
    dst_address: ApsAddress::Short(ShortAddress(0)),
    dst_endpoint: 0,
    profile_id: 0x0104,
    cluster_id: 0x0402,
    src_endpoint: 1,
    payload: &report_payload,
    tx_options: ApsTxOptions {
        ack_request: true,
        ..Default::default()
    },
    radius: 0,
    alias_src_addr: None,
    alias_seq: None,
};
aps.apsde_data_request(&req).await?;

// 5. Periodic maintenance (timing uses the monotonic clock, not call count)
aps.age_dup_table();
let retx = aps.age_ack_table();
```

## Итоги

Уровень APS — рабочая лошадка прикладного стека Zigbee:

- **Четыре режима адресации** позволяют отправлять unicast, multicast,
  косвенные и широковещательные сообщения.
- **Таблица привязок** обеспечивает косвенную адресацию и Finding & Binding.
- **Таблица групп** даёт multicast на уровне комнат.
- **Фрагментация** (feature `fragmentation`) прозрачно обрабатывает полезную
  нагрузку до 256 байт.
- **Безопасность APS** обеспечивает сквозное шифрование link key.
- **Отслеживание ACK** и **отбраковка дубликатов** гарантируют надёжную
  доставку.

В следующей главе мы рассмотрим [уровень ZDO](zdo.ru.md), который работает
поверх endpoint 0 уровня APS и обеспечивает обнаружение устройств и
управление сетью.
