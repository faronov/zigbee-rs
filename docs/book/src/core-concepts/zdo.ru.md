[English](zdo.md) | **Русский**
<!-- source: zdo.md sha256:6c0e38ee7159 -->

# Уровень ZDO (Zigbee Device Objects)

Уровень **Zigbee Device Object (ZDO)** — это одновременно «удостоверение
личности» и «телефонная книга» вашего устройства. Он отвечает на вопросы
вроде *«Кто находится по адресу NWK 0x1A2B?»*, *«Какие кластеры поддерживает
endpoint 3?»* и *«Создайте, пожалуйста, привязку между этими двумя
устройствами»*. Весь этот трафик идёт через **APS endpoint 0** по профилю
**Zigbee Device Profile (ZDP, profile ID 0x0000)**.

```text
┌─────────────────────────────────────────┐
│  Application / ZCL / BDB                │
└───────────────┬─────────────────────────┘
┌───────────────┴─────────────────────────┐
│  ZDO Layer (zigbee-zdo)                 │
│  ├── descriptors   — node/power/simple  │
│  ├── discovery     — addr/desc/EP/match │
│  ├── binding_mgmt  — bind/unbind        │
│  ├── network_mgmt  — mgmt LQI/RTG/…    │
│  ├── device_announce                    │
│  ├── parent_annce  — R22 child recon.   │
│  └── handler       — ZDP dispatcher     │
└───────────────┬─────────────────────────┘
                │  APS endpoint 0
┌───────────────┴─────────────────────────┐
│  APS Layer (zigbee-aps)                 │
└─────────────────────────────────────────┘
```

Крейт `zigbee-zdo` объявлен как `#![no_std]` и собирается для bare-metal
платформ.

## Структура `ZdoLayer`

`ZdoLayer<M: MacDriver>` владеет уровнем APS и всем локальным состоянием ZDO:
дескрипторами, реестром endpoint, кэшами адресов и таблицей ожидающих
запросов, по которой сопоставляются ответы на транзакции ZDP.

```rust
use zigbee_zdo::ZdoLayer;
use zigbee_aps::ApsLayer;

let zdo = ZdoLayer::new(aps_layer);
```

На практике доступ к нему идёт через `BdbLayer`:

```rust
let zdo: &ZdoLayer<_> = bdb.zdo();
let zdo_mut = bdb.zdo_mut();
```

### Основные методы доступа

| Метод | Возвращает | Назначение |
|---|---|---|
| `zdo.aps()` | `&ApsLayer<M>` | Чтение состояния APS / NWK |
| `zdo.aps_mut()` | `&mut ApsLayer<M>` | Отправка кадров, управление привязками |
| `zdo.nwk()` | `&NwkLayer<M>` | Быстрый доступ к уровню NWK |
| `zdo.nwk_mut()` | `&mut NwkLayer<M>` | Управление NWK |
| `zdo.node_descriptor()` | `&NodeDescriptor` | Node descriptor этого устройства |
| `zdo.power_descriptor()` | `&PowerDescriptor` | Power descriptor этого устройства |
| `zdo.get_local_descriptor(ep)` | `Option<&SimpleDescriptor>` | Simple descriptor для endpoint |

### Клиентские запросы управляются событиями

Исходящие запросы не блокируются в ожидании ответа. Метод `start_*`
отправляет запрос, регистрирует его в таблице ожидающих ответов и возвращает
его слот (а для большинства запросов — ещё и TSN). Опрашивайте
`take_response(slot)` из своего шага tick/poll — он возвращает тело ответа
*после* TSN, которое вы разбираете соответствующим `*Rsp::parse`. По
собственному таймауту вызывайте `cancel_pending(slot)`: сама таблица никогда
не снимает обычные запросы по истечении времени.

| Вспомогательный метод | Запрос |
|---|---|
| `start_node_desc_req(dst)` → `slot` | Node_Desc_req для `dst` |
| `start_ieee_addr_req(dst)` → `(slot, tsn)` | IEEE_addr_req (всегда `RequestType::Single`) |
| `start_active_ep_req(dst)` → `(slot, tsn)` | Active_EP_req |
| `start_simple_desc_req(dst, ep)` → `(slot, tsn)` | Simple_Desc_req |
| `start_match_desc_req(dst, profile, in, out)` → `(slot, tsn)` | Match_Desc_req |
| `start_bind_req(dst, &BindReq)` / `start_unbind_req(..)` → `(slot, tsn)` | Bind_req / Unbind_req |

Старые одноразовые `active_ep_req`, `simple_desc_req` и `match_desc_req`
устарели (deprecated): они отправляют запрос, освобождают слот и всегда
возвращают `Err(ZdpStatus::Timeout)`. `bind_req` / `unbind_req` принимают
`zigbee_aps::binding::BindingEntry` и работают по принципу «отправил и
забыл».

## Идентификаторы кластеров ZDP

У каждой команды ZDP есть идентификатор кластера запроса и идентификатор
кластера ответа. Идентификатор ответа всегда равен `request_id | 0x8000`:

| Служба | Запрос | Ответ |
|---|---|---|
| NWK_addr | `0x0000` | `0x8000` |
| IEEE_addr | `0x0001` | `0x8001` |
| Node_Desc | `0x0002` | `0x8002` |
| Power_Desc | `0x0003` | `0x8003` |
| Simple_Desc | `0x0004` | `0x8004` |
| Active_EP | `0x0005` | `0x8005` |
| Match_Desc | `0x0006` | `0x8006` |
| Device_annce | `0x0013` | — |
| Bind | `0x0021` | `0x8021` |
| Unbind | `0x0022` | `0x8022` |
| Mgmt_Lqi | `0x0031` | `0x8031` |
| Mgmt_Rtg | `0x0032` | `0x8032` |
| Mgmt_Bind | `0x0033` | `0x8033` |
| Mgmt_Leave | `0x0034` | `0x8034` |
| Mgmt_Permit_Joining | `0x0036` | `0x8036` |
| Mgmt_NWK_Update | `0x0038` | `0x8038` |
| Parent_annce | `0x001F` | `0x801F` |

**Измерение энергии (`Mgmt_NWK_Update_req`, длительность 0–5).** Устройство
выполняет запрошенное число измерений (`ScanCount`, не более 5) и на каждое
отправляет ответ с теми каналами, которые действительно измерило. За один раз
измеряется один канал. Перед следующим устройство проводит на своём канале не
меньше времени, чем длилось измерение, и выполняет остальную работу, поэтому
пять измерений всех каналов с длительностью 5 занимают около 80 с. Запросы
обслуживаются по одному. После запроса следует пауза в четыре раза длиннее
самого измерения, но не меньше 5 с, чтобы никто не мог держать устройство
глухим. Запрос во время измерения или паузы получает `TABLE_FULL`,
широковещательный отбрасывается. Измерение заканчивается без ответа, если
устройство покидает или теряет свою сеть.

**Кто может менять канал или менеджера (длительность 0xFE, 0xFF).** Только
менеджер сети (`nwkManagerAddr`), а в сети с Trust Center ещё и координатор.
Остальные получают `NOT_AUTHORIZED`. В сети с Trust Center менеджером может
стать только координатор; команда, которая называет другого, отбрасывается без
ответа. Команда смены канала называет ровно один канал. На широковещательные
команды ответа нет. На координаторе, который сам себе менеджер, по радио нельзя
изменить ни то, ни другое. На роутере проверка останавливает устройство, которое
отправило такую команду по ошибке, но не то, которое подделывает отправителя:
это может любое устройство с ключом сети.

**Сеть без Trust Center.** Её менеджер — обычно роутер, который создал сеть, с
собственным адресом, и ничто не сообщает подключившемуся устройству, какой
именно. Пока `nwkManagerAddr` равен `0x0000` (такого адреса там нет ни у кого),
это значит «неизвестен», и изменение принимается от любого устройства. Иначе
устройство отстало бы, когда сеть переходит на другой канал. Как только команда
назвала менеджера, устройство следует только ему. Перезапуск менеджер не
переживает.

**Новый менеджер сети (длительность 0xFF).** Маска каналов из команды
сохраняется вместе с менеджером (`apsChannelMask`) под тем же идентификатором
обновления. Маска без каналов 2,4 ГГц оставляет текущую. Стек только хранит
маску; перезапуск она не переживает.

## Политика обработки входящих запросов

`ZdoLayer::handle_indication` решает, что отправить в ответ, по режиму и
значению адреса назначения самой индикации, сравнивая его с коротким адресом
этого узла. Кадр считается unicast, только если он адресован индивидуально;
доставка группе и четыре широковещательных адреса NWK (`0xFFFF`, `0xFFFD`,
`0xFFFC`, `0xFFFB`) unicast не являются.

| Входящий кадр | Ответ |
|---|---|
| Поддерживаемый запрос, unicast | Обычный кластер ответа |
| Поддерживаемый широковещательный запрос обнаружения, совпадающий с этим узлом | Обычный кластер ответа |
| Широковещательный запрос обнаружения адреса, не совпавший с узлом | Без ответа |
| Широковещательный `Mgmt_Permit_Joining_req` | Запрос применяется, ответа нет |
| Неподдерживаемый кластер запроса, unicast | `cluster \| 0x8000` с `[TSN, NOT_SUPPORTED(0x84)]` |
| Неподдерживаемый кластер запроса, широковещательно или группе | Отбрасывается |
| Некорректный известный запрос, unicast | Отклоняется без отправки некорректного ответа |
| Некорректный известный запрос, широковещательно или группе | Отбрасывается |
| Кластер ответа (установлен бит 15) без ожидающего запроса | Отбрасывается — ответ никогда не отправляется |
| Широковещательный `Match_Desc_req` без совпадений | Без ответа |
| Unicast `Match_Desc_req` без совпадений | `NO_MATCH` |

Ответы «не поддерживается» или «нет совпадений» от каждого получателя
широковещательного запроса создают широковещательный шторм, поэтому в этих
случаях узел молчит; unicast-запрашивающий всегда получает статус для
неподдерживаемых кластеров запроса. На некорректные известные запросы узел не
отвечает телом только со статусом, потому что большинство определённых
кластеров ответа требуют дополнительных обязательных полей даже при ошибке.

## Stack Compliance Revision

Биты 9..=15 server mask в Node Descriptor содержат Stack Compliance Revision.
Этот стек объявляет **ревизию 22** (Zigbee Core R22) через
`zigbee_zdo::descriptors::STACK_COMPLIANCE_REVISION`; устройство, оставившее
это поле равным 0, сертифицированные координаторы считают устройством до R21.
`zigbee-runtime` задаёт его в обоих путях построителя (`build()` и
`build_into()`).

Биты служб заявляются только там, где стек действительно предоставляет
службу: координатор устанавливает Primary Trust Center (бит 0), потому что он
формирует централизованную сеть и передаёт сетевой ключ; роутеры и конечные
устройства никаких служб не заявляют. Биты Network Manager и кэшей
привязок/обнаружения остаются сброшенными.

```rust
use zigbee_zdo::descriptors::{NodeDescriptor, STACK_COMPLIANCE_REVISION};

let server_mask = NodeDescriptor::server_mask(
    NodeDescriptor::SERVER_PRIMARY_TRUST_CENTER,
    STACK_COMPLIANCE_REVISION,
); // 0x2C01
```

## Обнаружение устройств

Обнаружение устройств позволяет переводить один тип адреса сети Zigbee в
другой: 16-битный короткий адрес NWK (меняется при rejoin) и 64-битный
расширенный адрес IEEE (постоянный, записан на заводе).

### NWK_addr_req — найти короткий адрес

*«Я знаю IEEE-адрес этого устройства. Какой у него сейчас короткий адрес
NWK?»*

```rust
use zigbee_zdo::discovery::{NwkAddrReq, NwkAddrRsp, RequestType};

let req = NwkAddrReq {
    ieee_addr: target_ieee,
    request_type: RequestType::Single,
    start_index: 0,
};
let mut buf = [0u8; NwkAddrReq::MIN_SIZE];
let len = req.serialize(&mut buf)?;   // payload after the TSN

// ... later, parse the NWK_addr_rsp body (after the TSN):
let rsp = NwkAddrRsp::parse(body)?;
println!("Device is at NWK 0x{:04X}", rsp.nwk_addr.0);
```

У `ZdoLayer` нет клиентского вспомогательного метода для NWK_addr_req:
структуры `discovery` сериализуют запрос и разбирают ответ, а на входящие
кадры NWK_addr_req / IEEE_addr_req отвечает `handle_indication`
(широковещательный запрос без совпадения остаётся без ответа).

Ответ содержит статус, эхо IEEE-адреса и найденный адрес NWK. При
`RequestType::Extended` в нём также перечисляются ассоциированные
устройства (дочерние).

### IEEE_addr_req — найти IEEE-адрес

Обратная операция: *«Я вижу в сети адрес NWK 0x1A2B. Какой у него постоянный
IEEE-адрес?»*

```rust
use zigbee_zdo::discovery::IeeeAddrRsp;

let (slot, _tsn) = zdo.start_ieee_addr_req(ShortAddress(0x1A2B)).await?;

// ... later, from your poll step:
if let Some(body) = zdo.take_response(slot) {
    let rsp = IeeeAddrRsp::parse(&body)?;
    println!("IEEE address: {:02X?}", rsp.ieee_addr);
}
```

Тип ответа `IeeeAddrRsp` — псевдоним типа `NwkAddrRsp`: у обоих одинаковые
поля.

## Обнаружение служб

Обнаружение служб отвечает на вопрос: *«Что умеет это устройство?»*

### Node_Desc_req — какой это тип устройства?

Node Descriptor сообщает логический тип (координатор, роутер или конечное
устройство), частотный диапазон, возможности MAC, код производителя и размеры
буферов.

```rust
use zigbee_zdo::discovery::NodeDescRsp;

let slot = zdo.start_node_desc_req(ShortAddress(0x1A2B)).await?;

// ... later, from your poll step:
if let Some(body) = zdo.take_response(slot) {
    let rsp = NodeDescRsp::parse(&body)?;
    if let Some(desc) = rsp.node_descriptor {
        println!("Logical type: {:?}", desc.logical_type);
        println!("Manufacturer: 0x{:04X}", desc.manufacturer_code);
        println!("Max buffer: {} bytes", desc.max_buffer_size);
    }
}
```

Структура `NodeDescriptor` (13 байт в эфире):

```rust
pub struct NodeDescriptor {
    pub logical_type: LogicalType,         // Coordinator / Router / EndDevice
    pub complex_desc_available: bool,
    pub user_desc_available: bool,
    pub aps_flags: u8,
    pub frequency_band: u8,               // bit 3 = 2.4 GHz
    pub mac_capabilities: u8,
    pub manufacturer_code: u16,
    pub max_buffer_size: u8,
    pub max_incoming_transfer: u16,
    pub server_mask: u16,
    pub max_outgoing_transfer: u16,
    pub descriptor_capabilities: u8,
}
```

### Simple_Desc_req — какие кластеры на этом endpoint?

Simple Descriptor — самый важный дескриптор для совместимости приложений. Он
сообщает профиль, тип устройства и точный список входных (server) и выходных
(client) кластеров на endpoint.

```rust
use zigbee_zdo::discovery::SimpleDescRsp;

let (slot, _tsn) = zdo.start_simple_desc_req(ShortAddress(0x1A2B), 1).await?;

// ... later, from your poll step:
if let Some(body) = zdo.take_response(slot) {
    let rsp = SimpleDescRsp::parse(&body)?;
    if let Some(desc) = rsp.simple_descriptor {
        println!("Profile: 0x{:04X}", desc.profile_id);
        println!("Device ID: 0x{:04X}", desc.device_id);
        println!("Input clusters: {:04X?}", desc.input_clusters);
        println!("Output clusters: {:04X?}", desc.output_clusters);
    }
}
```

Структура `SimpleDescriptor`:

```rust
pub struct SimpleDescriptor {
    pub endpoint: u8,
    pub profile_id: u16,           // e.g. 0x0104 (HA)
    pub device_id: u16,            // e.g. 0x0302 (Temperature Sensor)
    pub device_version: u8,
    pub input_clusters: Vec<u16, MAX_CLUSTERS>,   // server clusters
    pub output_clusters: Vec<u16, MAX_CLUSTERS>,  // client clusters
}
```

В одном дескрипторе — до **`MAX_CLUSTERS` (16)** входных и 16 выходных
кластеров.

### Active_EP_req — какие endpoint активны?

Прежде чем запрашивать simple descriptor, нужно узнать, какие endpoint
существуют:

```rust
use zigbee_zdo::discovery::ActiveEpRsp;

let (slot, _tsn) = zdo.start_active_ep_req(ShortAddress(0x1A2B)).await?;

// ... later, from your poll step:
if let Some(body) = zdo.take_response(slot) {
    let rsp = ActiveEpRsp::parse(&body)?;
    for &ep in &rsp.active_ep_list {
        println!("Endpoint {} is active", ep);
        // Now query Simple_Desc for each endpoint
    }
}
```

### Match_Desc_req — найти совместимые endpoint

*«Кто на этом устройстве (или во всей сети) поддерживает кластер On/Off?»*

```rust
use zigbee_zdo::discovery::MatchDescRsp;

let (slot, _tsn) = zdo.start_match_desc_req(
    ShortAddress(0xFFFD), // broadcast
    0x0104,               // Home Automation
    &[0x0006],            // On/Off (server)
    &[],
).await?;

// ... later, from your poll step:
if let Some(body) = zdo.take_response(slot) {
    let rsp = MatchDescRsp::parse(&body)?;
    for &ep in &rsp.match_list {
        println!("Matching endpoint: {}", ep);
    }
}
```

Ожидающий слот хранит один ответ, поэтому широковещательный запрос
завершается первым совпавшим ответом. Списки кластеров, не помещающиеся в
один кадр ZDP (`ZDP_MAX_PAYLOAD` = 82 байта), отклоняются с
`InvRequestType`.

## Другие дескрипторы

### PowerDescriptor

Сообщает конфигурацию питания устройства (2 байта в эфире):

```rust
pub struct PowerDescriptor {
    pub current_power_mode: u8,         // 0 = on, synced with receiver
    pub available_power_sources: u8,    // bitmask (mains, battery, …)
    pub current_power_source: u8,       // which source is active
    pub current_power_level: u8,        // 0x0C = 100%
}
```

### ComplexDescriptor

Список сжатых XML-тегов, описывающих дополнительные возможности устройства
(на практике используется редко):

```rust
pub struct ComplexDescriptor {
    pub data: Vec<u8, 64>,  // raw bytes
}
```

### UserDescriptor

До 16 символов текста, задаваемого пользователем (например, понятное имя):

```rust
pub struct UserDescriptor {
    pub data: Vec<u8, 16>,  // ASCII text
}
```

## Управление привязками

ZDP предоставляет команды, которые по эфиру создают и удаляют привязки на
удалённых устройствах. Это не то же самое, что локальные `APSME-BIND` /
`APSME-UNBIND`: здесь вы просите *другое устройство* обновить *его* таблицу
привязок.

### Bind_req

```rust
use zigbee_zdo::binding_mgmt::{BindReq, BindRsp, BindTarget};

let req = BindReq {
    src_addr: sensor_ieee,       // source device (the one creating the binding)
    src_endpoint: 1,
    cluster_id: 0x0402,          // Temperature Measurement
    dst: BindTarget::Unicast {
        dst_addr: gateway_ieee,
        dst_endpoint: 1,
    },
};

// Send Bind_req to the sensor device
let (slot, _tsn) = zdo.start_bind_req(sensor_nwk_addr, &req).await?;

// ... later, from your poll step:
if let Some(body) = zdo.take_response(slot) {
    let rsp = BindRsp::parse(&body)?;
    assert_eq!(rsp.status, ZdpStatus::Success);
}
```

Перечисление `BindTarget` повторяет адресатов привязки APS:

```rust
pub enum BindTarget {
    Group(u16),
    Unicast { dst_addr: IeeeAddress, dst_endpoint: u8 },
}
```

### Unbind_req

По структуре полностью совпадает с Bind_req: `UnbindReq` — псевдоним типа
`BindReq`, а `UnbindRsp` — псевдоним типа `BindRsp`:

```rust
let (slot, _tsn) = zdo.start_unbind_req(sensor_nwk_addr, &req).await?;
```

## Управление сетью

Команды управления сетью позволяют запрашивать и контролировать топологию
mesh-сети Zigbee. Это основные инструменты диагностики и администрирования
сети.

На входящие запросы Mgmt_Lqi/Rtg/Bind/Leave/Permit_Joining/NWK_Update
отвечает `handle_indication`. Кроме `mgmt_permit_joining_req`, у `ZdoLayer`
нет для них клиентских вспомогательных методов: структуры `network_mgmt`
сериализуют запросы и разбирают тела ответов (после TSN), как в примерах
ниже.

### Mgmt_Lqi_req — таблица соседей

Запросите таблицу соседей устройства, чтобы построить карту топологии
mesh-сети. Каждая запись содержит адрес соседа, качество связи (LQI),
отношение и тип устройства.

```rust
use zigbee_zdo::network_mgmt::{MgmtLqiReq, MgmtLqiRsp, NeighborTableRecord};

let req = MgmtLqiReq { start_index: 0 };
let len = req.serialize(&mut buf)?;
// ... send it, then parse the Mgmt_Lqi_rsp body:
let rsp = MgmtLqiRsp::parse(body)?;

for neighbor in &rsp.neighbor_table_list {
    println!(
        "  0x{:04X} LQI={} type={} rel={}",
        neighbor.network_addr.0,
        neighbor.lqi,
        neighbor.device_type,     // 0=Coord, 1=Router, 2=ED, 3=unknown
        neighbor.relationship,    // 0=parent, 1=child, 2=sibling, 3=none, 4=prev child
    );
}
```

`NeighborTableRecord` (по 22 байта каждая):

```rust
pub struct NeighborTableRecord {
    pub extended_pan_id: [u8; 8],
    pub extended_addr: IeeeAddress,
    pub network_addr: ShortAddress,
    pub device_type: u8,        // 2-bit: 0=Coord, 1=Router, 2=EndDevice, 3=unknown
    pub rx_on_when_idle: u8,    // 2-bit: 0=off, 1=on, 2=unknown
    pub relationship: u8,       // 3-bit: 0=parent, 1=child, 2=sibling, 3=none, 4=prev child
    pub permit_joining: u8,     // 2-bit: 0=no, 1=yes, 2=unknown
    pub depth: u8,
    pub lqi: u8,
}
```

### Mgmt_Rtg_req — таблица маршрутизации

Запросите таблицу маршрутизации роутера, чтобы понять пути сообщений:

```rust
use zigbee_zdo::network_mgmt::{MgmtRtgReq, MgmtRtgRsp};

let req = MgmtRtgReq { start_index: 0 }; // alias of MgmtLqiReq
let rsp = MgmtRtgRsp::parse(body)?;

for route in &rsp.routing_table_list {
    println!(
        "  dst=0x{:04X} → next_hop=0x{:04X} status={}",
        route.dst_addr.0,
        route.next_hop.0,
        route.status,             // 3-bit route status
    );
}
```

### Mgmt_Bind_req — удалённая таблица привязок

Запросите таблицу привязок другого устройства:

```rust
use zigbee_zdo::network_mgmt::{MgmtBindReq, MgmtBindRsp};

let req = MgmtBindReq { start_index: 0 }; // alias of MgmtLqiReq
let rsp = MgmtBindRsp::parse(body)?;

for entry in &rsp.binding_table_list {
    println!(
        "  ep {} cluster 0x{:04X} → {:?}",
        entry.src_endpoint,
        entry.cluster_id,
        entry.dst,
    );
}
```

### Mgmt_Leave_req — попросить устройство покинуть сеть

Попросите устройство покинуть сеть (при желании — вместе с его дочерними
устройствами):

```rust
use zigbee_zdo::network_mgmt::MgmtLeaveReq;

let req = MgmtLeaveReq {
    device_address: device_ieee,
    remove_children: false,
    rejoin: false,
};
let len = req.serialize(&mut buf)?;
```

Для входящего запроса, адресованного самому устройству, `remove_children` не
делает leave неподдерживаемым. Устройство сначала отправляет
`Mgmt_Leave_rsp`, а затем выполняет защищённый выход на уровне NWK. Выход без
rejoin очищает состояние сети, привязок, групп и согласованных ключей APS, но
сохраняет постоянные нижние границы счётчиков кадров; при `rejoin: true`
сохраняются учётные данные, необходимые для защищённого rejoin.

### Mgmt_Permit_Joining_req — открыть или закрыть сеть

Управляйте тем, могут ли новые устройства подключаться через конкретный роутер
(или ко всей сети через широковещательный запрос):

```rust
// Open the whole network for 180 seconds
zdo.mgmt_permit_joining_req(
    ShortAddress(0xFFFC),  // broadcast to all routers
    180,                   // duration in seconds
    true,                  // TC significance
).await?;

// Close the network
zdo.mgmt_permit_joining_req(
    ShortAddress(0xFFFC),
    0,     // 0 = close
    true,
).await?;
```

## `ZdpStatus` — все варианты

Каждый ответ ZDP содержит код статуса:

| Вариант | Значение | Смысл |
|---|---|---|
| `Success` | `0x00` | Запрос успешно выполнен |
| `InvRequestType` | `0x80` | Некорректное поле типа запроса |
| `DeviceNotFound` | `0x81` | Нет устройства с запрошенным адресом |
| `InvalidEp` | `0x82` | Недопустимый endpoint (0 или > 240) |
| `NotActive` | `0x83` | Endpoint существует, но не активен |
| `NotSupported` | `0x84` | Запрос не поддерживается этим устройством |
| `Timeout` | `0x85` | Истекло время ожидания запроса |
| `NoMatch` | `0x86` | Подходящие дескрипторы не найдены |
| `NoEntry` | `0x88` | Подходящая запись не найдена (unbind, remove) |
| `NoDescriptor` | `0x89` | Запрошенный дескриптор не существует |
| `TableFull` | `0x8C` | Таблица привязок / соседей / маршрутизации заполнена (`0x87` зарезервировано) |
| `IllegalRequest` | `0xA3` | Удалённое изменение политики Trust Center запрещено |
| `TrustCenterPolicyNotSupported` | `0xAA` | Запрос с TC significance при активном режиме белого списка |

`ZdoStatus` — обратно совместимый псевдоним для `ZdpStatus`.

## `ZdoError`

Операции, которые завершились ошибкой локально (до выхода в сеть),
возвращают `ZdoError`:

```rust
pub enum ZdoError {
    BufferTooSmall,             // serialization buffer too small
    InvalidLength,              // frame shorter than expected
    InvalidData,                // reserved / malformed field
    ApsError(ApsStatus),        // APS layer error
    TableFull,                  // local table capacity exceeded
}
```

## Порядковые номера транзакций ZDP

Каждый обмен ZDP сопоставляется по **порядковому номеру транзакции
(Transaction Sequence Number, TSN)**. Уровень ZDO управляет ими
автоматически — отслеживать TSN самостоятельно не нужно. Внутри `ZdoLayer`
ведёт таблицу ожидающих ответов (до 4 одновременных запросов; пятый вызов
`start_*` завершается ошибкой `TableFull`), которая сопоставляет кластер и
TSN входящего ответа с незавершёнными запросами. Ответ на unicast-запрос
принимается только от того узла, которому запрос был отправлен.

```rust
// TSN is allocated and tracked internally
let tsn = zdo.next_seq(); // wrapping u8 counter, first value seeded from IEEE + clock
```

## Device Announce

Когда устройство подключается к сети (или выполняет rejoin), оно рассылает
широковещательный `Device_annce` (кластер `0x0013`), чтобы сообщить всем
роутерам о своём присутствии:

```rust
// Automatically called by BDB steering on join, but available manually:
zdo.device_annce(my_nwk_addr, my_ieee_addr).await?;
// or, using the cached local addresses and MAC capabilities:
zdo.send_device_annce().await?;
```

Это односторонняя широковещательная рассылка на `0xFFFD` — ответа нет.
Принятый `Device_annce` обновляет карту адресов NWK через проверку конфликта
адресов NWK.

## Полный пример: обнаружение нового устройства

Вот как узнать всё об устройстве, которое только что подключилось к вашей
сети:

```rust
// Each step starts a request and later takes its response from the
// pending table (see "Client Requests Are Event-Driven"); `wait_for` stands
// for your own poll loop around take_response() with a timeout.

// 1. We received a Device_annce — we know the NWK addr and IEEE addr
let device_nwk = ShortAddress(0x5E3F);
let device_ieee = [0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77];

// 2. Get the node descriptor — what type of device is it?
let slot = zdo.start_node_desc_req(device_nwk).await?;
let node_desc = NodeDescRsp::parse(&wait_for(&mut zdo, slot).await?)?;

if let Some(nd) = node_desc.node_descriptor {
    match nd.logical_type {
        LogicalType::EndDevice => println!("It's an end device"),
        LogicalType::Router => println!("It's a router"),
        LogicalType::Coordinator => println!("It's a coordinator"),
    }
}

// 3. Enumerate active endpoints
let (slot, _) = zdo.start_active_ep_req(device_nwk).await?;
let eps = ActiveEpRsp::parse(&wait_for(&mut zdo, slot).await?)?;

// 4. Get the simple descriptor for each endpoint
for &ep in &eps.active_ep_list {
    let (slot, _) = zdo.start_simple_desc_req(device_nwk, ep).await?;
    let sd = SimpleDescRsp::parse(&wait_for(&mut zdo, slot).await?)?;

    if let Some(desc) = sd.simple_descriptor {
        println!("Endpoint {}: profile=0x{:04X} device=0x{:04X}",
            ep, desc.profile_id, desc.device_id);
        println!("  Server clusters: {:04X?}", desc.input_clusters);
        println!("  Client clusters: {:04X?}", desc.output_clusters);
    }
}

// 5. Create a binding if we find a matching cluster
//    (BDB Finding & Binding does this automatically)
```

## Parent Announce (`Parent_annce` 0x001F / `Parent_annce_rsp` 0x801F)

`Parent_annce` — примитив ZDP из R22, с помощью которого перезагрузившийся
роутер или координатор согласует свою таблицу дочерних **конечных устройств**
с остальной сетью. Это команда **ZDP**, передаваемая через APS на endpoint 0
(а не команда уровня NWK), и она предназначена только для маршрутизирующих
устройств: конечное устройство отбрасывает её без дальнейшей обработки
(R22 §2.4.3.1.12). Поэтому весь путь приёма исключается из сборки без
`router`, а `send_parent_annce()` ничего не делает на устройстве, которое не
умеет маршрутизировать.

| Кластер | Полезная нагрузка | Адресат |
|---------|---------|-------------|
| `Parent_annce` 0x001F | `NumberOfChildren(1)`, затем столько же `IEEE(8)` | широковещательно на **0xFFFC** (все роутеры + координатор) |
| `Parent_annce_rsp` 0x801F | `Status(1)`, `NumberOfChildren(1)`, затем `IEEE(8)` | unicast обратно объявившему устройству |

### Формирование и `apsParentAnnounceTimer`

R22 §2.4.3.1.12 требует отправлять сообщение, когда устройство **перезагрузилось**
*и* **подключено к сети и аутентифицировано**. Поэтому
`ZigbeeDevice::restore_child_table` планирует его отправку, а
`ZigbeeDevice::announce_parent()` планирует её явно. Планирование запускает
`apsParentAnnounceTimer`:

```text
apsParentAnnounceTimer = apsParentAnnounceBaseTimer (10 s)
                       + random(0 ..= apsParentAnnounceJitterMax (10 s))
```

Список дочерних устройств строится, когда этот таймер **истекает**, а не в
момент планирования. Поэтому дочернее устройство, подключившееся (повторно)
за время задержки, попадает в объявление, а покинувшее сеть — нет. При
построении отмечается каждый сосед с Device Type ZigBee End Device (0x02) —
R22 прямо указывает, что Keepalive Received на этом этапе *не* учитывается, —
а дочерний роутер никогда не включается. Построенное сообщение с
`NumberOfChildren == 0` отбрасывается и никогда не отправляется.

Таблица, не помещающаяся в один кадр, разбивается: каждое
**дополнительное** сообщение перед отправкой взводит новый
`apsParentAnnounceTimer` со случайной задержкой, а keepalive, полученный от
дочернего устройства до отправки его сообщения, исключает это устройство из
сообщения.

Если **широковещательный** `Parent_annce` приходит, пока собственный таймер
устройства запущен, таймер пересчитывается и перезапускается. Это защита от
шторма и зацикливания: роутеры, перезагрузившиеся одновременно, разносят свои
рассылки во времени, а не отвечают друг другу сразу. Принимается только
нормативная широковещательная рассылка на `0xFFFC` с защитой NWK; unicast,
неверный адресат и незащищённые формы отбрасываются без изменения таблицы
дочерних устройств. Получение корректного объявления никогда не *запускает*
простаивающий таймер.

`ZigbeeDevice::announce_parent_now()` — обходной путь без случайной задержки
для лабораторных бинарников и детерминированных тестов; рабочая прошивка
использует запланированный путь.

### Согласование

- **Приём `Parent_annce`** — обрабатывается только сосед с Device Type ZigBee
  End Device (0x02). Если Keepalive Received равен TRUE, отношение
  родитель/потомок сохраняется без изменений, а дочернее устройство
  указывается в `Parent_annce_rsp`; если FALSE — запись удаляется. Дочерний
  роутер не защищается и не вытесняется.
- **Приём `Parent_annce_rsp`** — объявившее устройство удаляет запись соседа
  для каждого названного дочернего конечного устройства; остальные записи не
  трогает. В защищённой сети сопоставленный unicast-ответ также должен быть
  аутентифицирован на уровне NWK/APS.

В этом стеке Keepalive Received — это бит `keepalive_confirmed` у каждого
соседа. Его устанавливает любой keepalive (опрос MAC, End Device Timeout
Request, корректный защищённый трафик) или живое подключение; для дочернего
устройства, восстановленного из сохранённого состояния, он равен `false`,
пока от устройства снова не придёт трафик. Именно это условие делает
одновременные перезагрузки безопасными: ни один роутер не удалит дочернее
устройство, которое он действительно поддерживает, а неподтверждённая
восстановленная запись уступает тому родителю, который на самом деле
обслуживает это устройство.

## Orphan notification и coordinator realignment

R22 §3.6.1.4.3.2 описывает родительскую сторону процедуры orphan. Когда MAC
доставляет `MacCommandEvent::OrphanNotification`, роутер или координатор
сравнивает расширенный адрес «осиротевшего» устройства со своей таблицей
соседей:

- **аутентифицированное** совпадение `Child` даёт короткий адрес, который
  родитель уже хранит; он передаётся через `MacDriver::mlme_orphan_response`
  и отправляется как IEEE 802.15.4 Coordinator Realignment (§7.3.8, версия
  кадра 0 согласно R22 Annex D) с PAN ID, коротким адресом родителя, рабочим
  каналом и этим же адресом дочернего устройства;
- всё остальное — неизвестное устройство, предварительный
  `UnauthenticatedChild`, ещё не доказавший владение сетевым ключом, или
  дочернее устройство, которое не было восстановлено, потому что его
  сохранённая запись относилась к другой сети, — завершает процедуру
  **вообще без передачи**.

Поэтому таблицу дочерних устройств нужно восстановить до того, как роутер
начнёт отвечать: без неё вернувшееся дочернее устройство считается чужим и
должно заново пройти ассоциацию.

## Итоги

Уровень ZDO предоставляет основную инфраструктуру управления для любой сети
Zigbee:

- **Обнаружение устройств** (`NWK_addr_req`, `IEEE_addr_req`) переводит
  адреса одного типа в другой.
- **Обнаружение служб** (`Node_Desc`, `Simple_Desc`, `Active_EP`,
  `Match_Desc`) раскрывает возможности устройства.
- **Управление привязками** (`Bind_req`, `Unbind_req`) создаёт и удаляет
  привязки по эфиру.
- **Управление сетью** (`Mgmt_Lqi`, `Mgmt_Rtg`, `Mgmt_Bind`, `Mgmt_Leave`,
  `Mgmt_Permit_Joining`) отслеживает mesh-сеть и управляет ею.
- **Дескрипторы** (`NodeDescriptor`, `PowerDescriptor`, `SimpleDescriptor`,
  `ComplexDescriptor`, `UserDescriptor`) описывают идентификацию и
  возможности каждого устройства.

В следующей главе мы рассмотрим [ввод в сеть BDB](bdb.ru.md) —
стандартизованный процесс подключения устройств к сети и их взаимной
привязки.
