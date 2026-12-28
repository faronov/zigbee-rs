[English](bdb.md) | **Русский**
<!-- source: bdb.md sha256:ff6db1753975 -->

# Ввод в сеть по BDB

**Base Device Behavior (BDB)** — спецификация Zigbee 3.0, которая
стандартизирует, как устройства подключаются к сетям, создают сети и находят
друг друга. До BDB каждый производитель придумывал свой процесс ввода в сеть:
одни использовали последовательности нажатий кнопок, другие — фирменные
приложения. BDB определяет четыре универсальных метода, чтобы любое устройство
Zigbee 3.0 могло подключиться к любой сети Zigbee 3.0.

> Производственная база zigbee-rs — **BDB 3.0.1 (`16-02828-012`) с Zigbee PRO R22**.
> Touchlink остаётся экспериментальным, по умолчанию исключён из сборки и никогда
> не заявляется как доступный метод ввода в сеть, если не включены одновременно
> feature `zigbee-bdb/touchlink` и соответствующий бит возможностей приложения.

Feature `sleepy-end-device` описывает опрос родителя и энергопотребление конечного
устройства. Модель безопасности она **не** выбирает: она подразумевает `end-device`,
а та сохраняет централизованное подключение и обработку TCLK (`centralized-tclk`).
Для подключения с распределённой безопасностью нужна feature `distributed-security`.
Она включена по умолчанию (и подразумевается `router`), но `sleepy-end-device`
её не подразумевает.

```text
┌──────────────────────────────────────┐
│  Application                         │
└──────────────┬───────────────────────┘
               │ BDB commissioning API
┌──────────────┴───────────────────────┐
│  BDB Layer (zigbee-bdb)              │
│  ├── state_machine: top-level FSM    │
│  ├── steering:      join network     │
│  ├── formation:     create network   │
│  ├── finding_binding: EZ-Mode F&B    │
│  ├── tclk_exchange: unique TCLK      │
│  ├── trust_center:  TC policy        │
│  ├── security_persistence            │
│  ├── touchlink:     proximity comm.  │
│  └── attributes:    BDB attributes   │
└──────────────┬───────────────────────┘
               │ ZDP services / NLME-*
┌──────────────┴───────────────────────┐
│  ZDO Layer (zigbee-zdo)              │
└──────────────────────────────────────┘
```

## Четыре режима ввода в сеть

| Режим | Что делает | Кто использует |
|---|---|---|
| **Network Steering** | Подключение к существующей сети (или её открытие для других) | Конечные устройства, роутеры |
| **Network Formation** | Создание новой PAN с нуля | Координаторы |
| **Finding & Binding** | Инициатор автоматически создаёт привязки между совместимыми endpoint'ами | Любая роль, если продукт включает полную функциональность инициатора |
| **Touchlink** | Подключение по физической близости (Inter-PAN) | Светильники, пульты |

Каждый режим можно включить или выключить независимо через битовую маску:

```rust
use zigbee_bdb::CommissioningMode;

// Enable only steering (most common for end devices)
let mode = CommissioningMode::STEERING;

// Enable steering + finding & binding
let mode = CommissioningMode::STEERING.or(CommissioningMode::FINDING_BINDING);

// Request every compiled and device-supported method
let mode = CommissioningMode::ALL; // 0x0F; still gated by capabilities

// Check what's enabled
if mode.contains(CommissioningMode::FORMATION) {
    println!("Formation is enabled");
}
```

Четыре бита:

| Константа | Значение | Метод |
|---|---|---|
| `CommissioningMode::STEERING` | `0x01` | Network Steering |
| `CommissioningMode::FORMATION` | `0x02` | Network Formation |
| `CommissioningMode::FINDING_BINDING` | `0x04` | Finding & Binding |
| `CommissioningMode::TOUCHLINK` | `0x08` | Touchlink |
| `CommissioningMode::ALL` | `0x0F` | Все перечисленные |

## Структура `BdbLayer`

`BdbLayer<M: MacDriver>` — тип верхнего уровня в zigbee-rs. Он владеет уровнем
ZDO (который владеет APS, тот — NWK, а тот — MAC) и управляет конечным автоматом
ввода в сеть.

```rust
use zigbee_bdb::BdbLayer;
use zigbee_zdo::ZdoLayer;

let bdb = BdbLayer::new(zdo_layer);

// Access lower layers
let zdo = bdb.zdo();
let aps = bdb.zdo().aps();
let nwk = bdb.zdo().aps().nwk();

// Check state
println!("On network: {}", bdb.is_on_network());
println!("State: {:?}", bdb.state());
```

### Основные методы доступа

| Метод | Возвращает | Назначение |
|---|---|---|
| `bdb.zdo()` | `&ZdoLayer<M>` | Доступ к ZDO и нижележащим уровням |
| `bdb.zdo_mut()` | `&mut ZdoLayer<M>` | Изменяемый доступ к ZDO |
| `bdb.attributes()` | `&BdbAttributes` | Чтение атрибутов BDB |
| `bdb.attributes_mut()` | `&mut BdbAttributes` | Настройка поведения BDB |
| `bdb.state()` | `&BdbState` | Текущее состояние конечного автомата |
| `bdb.is_on_network()` | `bool` | Подключено ли устройство к сети |

## Конечный автомат

Ввод в сеть по BDB подчиняется строгому конечному автомату. Когда вы вызываете
`bdb.commission()`, он по порядку запускает каждый включённый метод и пропускает
те, что недоступны для данного типа устройства:

```text
                    ┌──────────┐
         ┌─────────►│   Idle   │◄────────────────┐
         │          └────┬─────┘                  │
         │               │ commission()           │
         │          ┌────▼──────────┐             │
         │          │ Initializing  │             │
         │          └────┬──────────┘             │
         │               │                        │
         │       ┌───────▼────────┐               │
         │  TL?  │   Touchlink    │──► fail ──┐   │
         │       └───────┬────────┘           │   │
         │               │ skip/done          │   │
         │       ┌───────▼────────┐           │   │
         │  NS?  │ NetworkSteering│──► fail ──┤   │
         │       └───────┬────────┘           │   │
         │               │ skip/done          │   │
         │       ┌───────▼────────┐           │   │
         │  NF?  │NetworkFormation│──► fail ──┤   │
         │       └───────┬────────┘           │   │
         │               │ skip/done          │   │
         │       ┌───────▼────────┐           │   │
         │  FB?  │FindingBinding  │──► fail ──┘   │
         │       └───────┬────────┘               │
         │               │                        │
         └───────────────┴────────────────────────┘
```

### `BdbState`

```rust
pub enum BdbState {
    Idle,              // No commissioning in progress
    Initializing,      // Running BDB initialization
    NetworkSteering,   // Scanning / joining a network
    NetworkFormation,  // Creating a new PAN
    FindingBinding,    // EZ-Mode automatic binding
    Touchlink,         // Proximity commissioning
}
```

### Возможности по типам устройств

Не каждое устройство может использовать каждый режим. Метод `initialize()`
автоматически задаёт маску возможностей:

| Тип устройства | Доступные режимы |
|---|---|
| **Координатор** | Steering + Formation (только если MAC сообщает о возможностях координатора); необязательно Finding & Binding / Touchlink |
| **Роутер** | Steering; необязательно Finding & Binding / Touchlink |
| **Конечное устройство** | Steering; необязательно Finding & Binding / Touchlink |

Запрошенный режим пересекается с маской возможностей, и получается
*эффективный* режим ввода в сеть. Поведение инициатора Finding & Binding нужно
явно включить в `node_commissioning_capability`. Для Touchlink дополнительно нужна
feature Cargo, выключенная по умолчанию. Неподдерживаемые биты удаляются; если
ни одного запрошенного метода не осталось, `commission()` возвращает `NotPermitted`,
а не сообщает об успехе.

## Инициализация

Перед любым вводом в сеть нужно один раз после включения питания вызвать `initialize()`:

```rust
// Initialize BDB — sets capabilities, syncs on-network state
bdb.initialize()?;
```

Этот вызов выполняет:
1. Сброс нижележащих уровней (`NLME-RESET`)
2. Определение типа устройства (координатор / роутер / конечное устройство)
3. Установку `node_commissioning_capability` в зависимости от типа устройства
4. Синхронизацию `node_is_on_a_network` с состоянием уровня NWK

## Network Steering

Network Steering — самый распространённый метод ввода в сеть. Его поведение
зависит от того, находится ли устройство уже в сети.

### Не в сети — подключение

Когда `node_is_on_a_network` равен `false`, steering выполняет полную
последовательность подключения:

```text
Pre-network (awaited inside `network_steering`)
1. Scan channel 15 first, then the rest of the primary set (11, 20, 25)
   └── NLME-NETWORK-DISCOVERY
2. Filter by extended PAN ID (`aps_use_extended_pan_id`, if non-zero)
3. Join a network with permit-joining enabled, trying routers before
   the coordinator (candidates in the NWK's LQI order)
   └── NLME-JOIN
4. Wait for Transport-Key from Trust Center (5 s)
   └── Passive RX, or poll parent via MAC Data Request
5. Reserve network security counters, broadcast Device_annce
   (up to 5 attempts, 8 s apart)
   └── returns: the network is up

Post-network (one bounded step per tick — `advance_tclk_exchange`)
6. Node_Desc_req to the Trust Center → stack compliance revision
   └── pre-R21 Trust Center: no unique key is required, done
7. APSME-REQUEST-KEY → Transport-Key installs the unique TC link key
8. APS Verify-Key → Confirm-Key proves possession
9. Re-broadcast Device_annce (now authenticated)
```

Если на основных каналах подключиться не удалось, сканируется вторичный набор
(все остальные каналы 2,4 ГГц). Настроенный метод CBKE в `tc_link_key_exchange_method`
отклоняется с `TrustCenterLinkKeyExchangeFailure`; реализован только APS Request-Key.

#### Обмен уникальным link key Trust Center (шаги 6–8)

Шаги 6–8 повторяют плагин `update-tc-link-key` из Silicon Labs GSDK, который
стек продвигает запланированными событиями *после* того, как сеть поднята. Повторы
считаются **отдельно для каждого типа сообщения** (GSDK `emberUpdateTcLinkKey(maxAttempts)`),
а не на всю процедуру:

| Сообщение         | Передач       | Окно ответа     |
| ----------------- | ------------- | --------------- |
| Node_Desc_req     | 3             | 5 с             |
| APS Request-Key   | 3             | 5 с             |
| APS Verify-Key    | 3             | 5 с             |

Каждое окно ответа равно `bdbcTCLinkKeyExchangeTimeout` (5 с). Первый запрос
отправляется через 300 мс после `Device_annce`, а на всё рукопожатие отведён
срок 47,8 с, устойчивый к переполнению счётчика времени. Один полный проход по всем
этапам занимает не более 15,3 с, поэтому медленный, но отвечающий Trust Center
никогда не обрывается. И истёкший срок, и исчерпанный лимит сообщений строго
приводят к неудаче обмена. Подтверждение APS — лишь обратная связь транспорта,
оно никогда не заменяет `Confirm-Key`.

Для синхронных ошибок передачи и отклонённых ответов Confirm-Key используется
отдельная **задержка перед повтором 250 мс**. Это повторяет темп запланированных
событий GSDK: 50-миллисекундный tick runtime не израсходует все три передачи
примерно за 200 мс, но и старая пятисекундная пауза на всю процедуру не возвращается.
Даже обе задержки между попытками для всех трёх типов сообщений плюс все окна ответа
всех попыток в сумме дают 46,8 с — в пределах строгого срока 47,8 с.

Поскольку лимиты независимы:

* потерянный `Node_Desc_rsp` вызывает повтор только `Node_Desc_req`;
* отсутствующий Transport-Key вызывает повтор только Request-Key;
* потерянный Confirm-Key вызывает повтор **Verify-Key**, а уникальный ключ,
  уже установленный Trust Center, сохраняется.

Уникальный ключ, который Trust Center прислал без запроса, никогда не стирается:
обмен резервирует его и сразу переходит к Verify-Key. Неподтверждённый уникальный
ключ отбрасывается только при отправке нового Request-Key на замену.

`Confirm-Key` — это *вердикт* Trust Center, и данный конечный автомат рассматривает
его как предикат безопасности: аутентифицированный отказ — жёсткая ошибка, после
которой устройство покидает сеть. Поэтому `Confirm-Key` попадает в счётчики обмена
(`confirm_key_received` / `_successes` / `_rejections`), только если он
аутентифицирован: защищён на уровне APS с идентификатором ключа данных под
*уникальным* link key Trust Center, защищён на уровне NWK, пришёл от
централизованного Trust Center с адресом `0x0000`, где источником безопасности APS
указан настроенный адрес IEEE Trust Center, указывает тип ключа «link key Trust Center»
и адресован собственному адресу IEEE этого устройства.

Всё остальное — незащищённые, некорректные, адресованные другому устройству или
защищённые общеизвестным ключом `ZigBeeAlliance09` кадры — учитывается только в
`ApsSecurityHandshakeStats::confirm_key_ignored` и на ввод в сеть не влияет.
Без такого разделения один поддельный адресный кадр, для которого вообще не нужен
ключевой материал, мог бы довести вводимое в сеть устройство до жёсткой ошибки,
то есть выбросить его из сети по требованию атакующего.

Если обмен не удался при **первичном** steering, устройство отправляет защищённый
NWK Leave (если Leave отправить нельзя — выполняет локальный `NLME-RESET`),
стирает ключ Trust Center и сообщает
`CommissioningComplete { success: false }` — неудачное первичное подключение R21+
никогда не оставляет устройство в сети.

#### Безопасность Verify-Key и завершение обмена

R22 Table 4-7 и §4.4.7.1.3 требуют отправлять `Verify-Key` без шифрования APS.
Команда всё равно содержит ключевой хеш, вычисленный из установленного уникального
TCLK, а охватывающий кадр NWK остаётся защищённым, но у неё нет вспомогательного
заголовка APS и MIC, и она не расходует исходящий счётчик безопасности TCLK.

Подтверждение APS на эту команду подтверждает только приём. Оно не несёт статуса и
не доказывает, что Trust Center проверил хеш, поэтому не может пометить ключ
проверенным, отложить ошибку или зафиксировать сеть, в которую введено устройство.
Обмен завершается только после аутентифицированного успешного `Confirm-Key`.
При отсутствии `Confirm-Key` действует описанная выше ограниченная политика повторов
Verify-Key и замены ключа; исчерпанные лимиты или общий срок строго приводят к неудаче.

```rust
// Configure and run steering
bdb.attributes_mut().commissioning_mode = CommissioningMode::STEERING;
// The product's channels, also after a factory reset
bdb.set_channel_sets(BDB_PRIMARY_CHANNEL_SET, BDB_SECONDARY_CHANNEL_SET);

// Option A: Run the full state machine (recommended)
bdb.commission().await?;

// Option B: Call steering directly
// (`network_steering_with_persistence(&mut store)` reserves counters durably)
bdb.network_steering().await?;

// Then drive the unique-TCLK exchange from your tick until it finishes
while let TclkProgress::InProgress = bdb.advance_tclk_exchange(None).await {
    // ... service normal stack traffic ...
}
```

Когда steering запускает обмен TCLK, `commission()` возвращает управление сразу
после поднятия сети, не выполняя последующие методы (Formation, Finding & Binding).

Лимит повторов steering задаётся `steering_attempts_remaining`
(по умолчанию 5). Каждый вызов `steer_off_network` уменьшает этот счётчик.

### Уже в сети — открытие для подключения

Когда `node_is_on_a_network` равен `true`, steering открывает сеть, чтобы к ней
могли подключиться *другие* устройства:

```text
1. Broadcast Mgmt_Permit_Joining_req (180 s, TC significance) to 0xFFFC
2. Open local permit joining (180 seconds), routers/coordinator only
   └── NLME-PERMIT-JOINING
```

Конечные устройства (которые сами не могут принимать подключения) только отправляют
широковещательный запрос.

## Network Formation

Network Formation создаёт совершенно новую PAN Zigbee. **Координатор** создаёт
централизованную сеть; **роутер** с возможностями координатора и заранее выданным
link key распределённой безопасности создаёт распределённую сеть. MAC должен
сообщать о возможностях координатора.

```text
1. Verify this device is coordinator-capable; generate the NWK key
2. Form network on primary channels
   └── NLME-NETWORK-FORMATION (energy scan + selection)
3. If primary channels fail, try secondary channels
4. Install the fresh NWK key and durably reserve its outgoing counter range
5. Commit the centralized or distributed security model
6. Configure Trust Center policies
7. Open permit joining for 180 seconds
```

Если любая из надёжных фиксаций не удалась, BDB откатывает предварительную PAN
до того, как станут видны Permit Joining или любой другой признак успешного
пребывания в сети.

```rust
// Configure as coordinator
bdb.attributes_mut().commissioning_mode = CommissioningMode::FORMATION;

// Form the network; `store` implements FormationPersistence
// (or is a closure returning a CounterReservation)
bdb.network_formation_with_persistence(&mut store).await?;
```

`network_formation()` (как и `commission()`, у которого нет точки надёжной фиксации)
завершает шаг создания сети ошибкой `PersistenceFailure`; для конечного автомата
используйте `commission_with_formation_persistence(&mut store)`.

После создания сети:
- `aps.aib().aps_designated_coordinator` равен `true` (централизованная сеть) или `false`
  (распределённая)
- `aps.aib().aps_trust_center_address` — адрес IEEE координатора
  (централизованная сеть) или `0xFFFF_FFFF_FFFF_FFFF` (распределённая)
- Ключ NWK (последовательность 0) установлен в безопасность NWK
- Разрешение подключения открыто локально и через `0xFFFC` Mgmt_Permit_Joining_req
  на `BDB_MIN_COMMISSIONING_TIME` (180 секунд)

### Режимы безопасности

Formation поддерживает две модели безопасности:
- **Централизованная**: сеть создаёт координатор, который выступает Trust Center и
  раздаёт ключ NWK всем подключающимся устройствам.
- **Распределённая**: сеть создаёт роутер; роутеры образуют собственный домен доверия
  без центрального TC (`node_join_link_key_type` =
  `DistributedSecurityGlobalLinkKey`).

## Finding & Binding (EZ-Mode)

Finding & Binding (F&B) автоматически создаёт привязки между совместимыми
endpoint'ами на разных устройствах. Для поиска целей используется **кластер Identify**
(0x0003).

Есть две роли:

- `finding-binding-target` компилирует только целевую часть Identify и обработку
  ответов. `apps/sensor-sed` выбирает эту более компактную возможность, а
  `zigbee-runtime/router` включает её.
- `finding-binding` включает `finding-binding-target` и добавляет полный
  конечный автомат инициатора, описанный ниже. Ни одна роль её не включает:
  приложение, запускающее инициатор, включает её само.

### Инициатор — устройство, которое создаёт привязки

Инициатор рассылает **Identify Query** и ждёт ответов от устройств, которые
сейчас находятся в режиме Identify (например, мигают светодиодом после нажатия
кнопки).

```text
1. Send a NWK-secured Identify Query:
   • NWK destination 0xFFFF
   • APS destination endpoint 0xFF
   • actual initiator source endpoint and profile
2. Collect responses for 180 seconds (bdbcMinCommissioningTime)
3. Deduplicate each responding (NWK address, endpoint)
4. For each target:
   a. In unicast mode, resolve its IEEE address from cache or IEEE_addr_req
   b. Send an asynchronous Simple_Desc_req for the responding endpoint
   c. Match clusters:
      • Our output clusters ↔ their input clusters
      • Our input clusters ↔ their output clusters
   d. If commissioning_group_id == 0xFFFF:
      • create local unicast bindings to (IEEE address, endpoint)
   e. Otherwise:
      • create group bindings instead of unicast bindings
      • send APS-acknowledged Groups Add Group to the target
```

```rust
// Start F&B initiator on endpoint 1 (commission() always uses endpoint 1)
bdb.finding_binding_initiator(1).await?;

// In your event loop, tick every second:
loop {
    // ... process incoming frames ...
    let completed = bdb.tick_finding_binding(1).await;
    if completed {
        println!("F&B finished!");
        break;
    }
    sleep(1_second).await;
}
```

Алгоритм сопоставления кластеров:
- Привязка создаётся, когда **выходной** кластер инициатора совпадает с **входным**
  кластером цели (клиент → сервер).
- А также когда **входной** кластер инициатора совпадает с **выходным** кластером
  цели (сервер → клиент).
- У обоих endpoint'ов должен быть одинаковый ID профиля (или один из них должен быть
  подстановочным `0xFFFF`).
- Адресный (unicast) и групповой режимы взаимоисключающие. Групповому режиму адрес
  IEEE цели не нужен.
- Ответы IEEE и Simple Descriptor обрабатываются ограниченными асинхронными слотами
  ожидающих ответов, поэтому обычная обработка APS/ZDO/ZCL продолжается, пока открыто
  каждое пятисекундное окно ответа.
- Привязки создаются только в локальной таблице привязок APS инициатора; F&B
  не отправляет удалённый ZDP `Bind_req`.

### Цель — устройство, к которому создаётся привязка

Цель входит в режим Identify и ждёт, пока её обнаружит инициатор:

```rust
// Enter F&B target mode on endpoint 1 (LED blinks for 180 seconds)
bdb.finding_binding_target(1).await?;
```

Узел должен быть в сети, а на endpoint'е должен быть серверный кластер Identify,
иначе возвращается `NotOnNetwork` / `NotPermitted`. Вызов устанавливает
`fb_target_request` в `Some((endpoint, 180))`. Ваш runtime читает это значение и
записывает атрибут `IdentifyTime` кластера Identify, после чего устройство начинает
отвечать на широковещательные Identify Query.

Identify Query и `Simple_Desc_req` на стороне цели обрабатываются обычным путём
APS/ZCL. В групповом режиме цель также обрабатывает команду `Add Group` кластера Groups.

Одна лишь поддержка цели не делает устройство инициатором F&B и не устанавливает
бит режима ввода в сеть `FINDING_BINDING`.

## Touchlink

Touchlink (ранее — ввод в сеть ZLL) — метод, основанный на близости. Устройства
нужно физически поднести близко друг к другу (порог RSSI: **−40 дБм**).

```text
1. Initiator sends Scan Request via Inter-PAN on each primary channel
   └── Channels: 11, 15, 20, 25
2. Target responds if RSSI > -40 dBm
3. Initiator sends Network Start/Join Request
4. Target applies network parameters and joins
```

### Текущее состояние

> **⚠️ Touchlink экспериментален и не завершён.**
>
> Модуль `touchlink` существует только с выключенной по умолчанию feature
> `touchlink`. `touchlink_commissioning()` отправляет Scan Request как обычные кадры
> MAC; без поддержки Inter-PAN в MAC ни один Scan Response не приходит, и функция
> возвращает `Err(BdbStatus::TouchlinkFailure)`, восстанавливая рабочий канал.

Основные типы и константы:

```rust
use zigbee_bdb::touchlink::*;

// Touchlink primary channels
const TOUCHLINK_PRIMARY_CHANNELS: [u8; 4] = [11, 15, 20, 25];

// RSSI threshold for proximity detection
const TOUCHLINK_RSSI_THRESHOLD: i8 = -40; // dBm

// Pre-configured link key for key transport
const TOUCHLINK_PRECONFIGURED_LINK_KEY: [u8; 16] = [0xD0, ..., 0xDF];

// Command IDs (cluster 0x1000)
touchlink::command_id::SCAN_REQUEST          // 0x00
touchlink::command_id::SCAN_RESPONSE         // 0x01
touchlink::command_id::NETWORK_START_REQUEST // 0x10
touchlink::command_id::FACTORY_NEW_RESET     // 0x07
// ... and more
```

## Атрибуты BDB

Структура `BdbAttributes` управляет всем поведением BDB. Настройте эти атрибуты
до вызова `commission()`:

```rust
pub struct BdbAttributes {
    /// Group ID for F&B group bindings (0xFFFF = disabled)
    pub commissioning_group_id: u16,

    /// Which commissioning modes to run
    pub commissioning_mode: CommissioningMode,

    /// Result of the last commissioning attempt
    pub commissioning_status: BdbCommissioningStatus,

    /// Whether this node is currently on a network
    pub node_is_on_a_network: bool,

    /// How this node's link key was obtained
    pub node_join_link_key_type: NodeJoinLinkKeyType,

    /// Primary channels to scan first (default: 11, 15, 20, 25)
    pub primary_channel_set: ChannelMask,

    /// Secondary channels if primary fails (default: all others)
    pub secondary_channel_set: ChannelMask,

    /// Beacon scan duration exponent (default: 3)
    pub scan_duration: u8,

    /// TC join timeout in seconds (default: 15)
    pub trust_center_node_join_timeout: u8,

    /// bdbTrustCenterRequireKeyExchange (BDB default: true; the ZRHP
    /// coordinator NCP sets false so legacy devices are not removed)
    pub trust_center_require_key_exchange: bool,

    /// Steering retry budget (default: 5)
    pub steering_attempts_remaining: u8,

    // ... plus node_commissioning_capability, tc_link_key_exchange_* and
    // the trust_center_* policy attributes (allow joins/rejoins, whitelist,
    // install-code / key-request policies, network-key update)
}
```

### Наборы каналов

BDB определяет два набора каналов для сканирования:

```rust
use zigbee_bdb::attributes::*;

// Primary: channels 11, 15, 20, 25 (fastest discovery)
BDB_PRIMARY_CHANNEL_SET   // ChannelMask(0x0210_8800)

// Secondary: all other 2.4 GHz channels
BDB_SECONDARY_CHANNEL_SET // ChannelMask(0x05EF_7000)

// Minimum commissioning time for F&B (180 seconds)
BDB_MIN_COMMISSIONING_TIME // 180
```

Также определены `BDB_POPULAR_CHANNEL_SET` / `BDB_POPULAR_CHANNEL_FALLBACK_SET`.

### Типы link key

```rust
pub enum NodeJoinLinkKeyType {
    DefaultGlobalTrustCenterLinkKey = 0x00, // "ZigBeeAlliance09"
    DistributedSecurityGlobalLinkKey = 0x01,
    InstallCodeDerivedPreconfiguredLinkKey = 0x02,
    TouchlinkPreconfiguredLinkKey = 0x03,
}
```

## `BdbStatus` — все варианты

| Вариант | Значение | Смысл |
|---|---|---|
| `Success` | `0x00` | Ввод в сеть успешно завершён |
| `InProgress` | `0x01` | Ввод в сеть сейчас выполняется |
| `NotOnNetwork` | `0x02` | Операция требует членства в сети |
| `NotPermitted` | `0x03` | Не поддерживается этим типом устройства |
| `NoScanResponse` | `0x04` | При steering не принято ни одного beacon |
| `FormationFailure` | `0x05` | Не удалось создать сеть |
| `SteeringFailure` | `0x06` | Steering не удался после всех повторов |
| `NoIdentifyResponse` | `0x07` | Нет ответа на Identify Query при F&B |
| `BindingTableFull` | `0x08` | Таблица привязок заполнилась при F&B |
| `TouchlinkFailure` | `0x09` | Touchlink не удался или не поддерживается |
| `TargetFailure` | `0x0A` | Цель не в режиме идентификации |
| `Timeout` | `0x0B` | Истекло время ожидания операции |
| `TrustCenterLinkKeyExchangeFailure` | `0x0C` | Не удался обмен уникальным TCLK |
| `PersistenceFailure` | `0x0D` | Состояние безопасности не удалось надёжно сохранить |

## `BdbCommissioningStatus`

Атрибут `commissioning_status` подробнее фиксирует результат последней попытки
ввода в сеть:

```rust
pub enum BdbCommissioningStatus {
    Success                   = 0x00,
    InProgress                = 0x01,
    NotAaCapable              = 0x02,
    NoNetwork                 = 0x03,
    TargetFailure             = 0x04,
    FormationFailure          = 0x05,
    NoIdentifyQueryResponse   = 0x06,
    BindingTableFull          = 0x07,
    NoScanResponse            = 0x08,
    NotPermitted              = 0x09,
    TcLinkKeyExchangeFailure  = 0x0A,
    NotOnANetwork             = 0x0B,
    OnANetwork                = 0x0C,
}
```

## Сброс к заводским настройкам

BDB предоставляет полную процедуру возврата в заводское состояние:

```rust
bdb.factory_reset().await?;
```

Она выполняет:
1. Выход из текущей сети (если устройство подключено)
2. Сброс уровней NWK и MAC (очищает таблицу соседей, безопасность, маршрутизацию) и
   освобождение всех слотов ожидающих запросов ZDO
3. Очистку таблиц привязок, групп и ключей APS, а также отслеживания APS ACK
4. Сброс всех атрибутов BDB к значениям по умолчанию

После сброса устройство находится в состоянии «только из коробки», и его нужно
снова ввести в сеть.

Это не то же самое, что команда **Reset to Factory Defaults** кластера Basic.
Та команда порождает `StackEvent::BasicResetToFactoryDefaults` и сбрасывает
записываемые атрибуты прикладных кластеров к значениям по умолчанию, сохраняя
членство в сети, ключи NWK/APS, нижние границы исходящих счётчиков, группы и
привязки. Приложения не должны превращать команду Basic в Leave или в полную
операцию `bdb.factory_reset()`.

## Rejoin

Когда устройство теряет родителя или обнаруживает проблемы в сети, оно может
попытаться выполнить повторное подключение (rejoin):

```rust
// Attempt rejoin using stored NWK key
bdb.rejoin().await?;

// Or leave (with the Rejoin flag, keeping network identity/key) and rejoin
bdb.leave_and_rejoin().await?;
```

Процедура rejoin:
1. Поиск прежней сети; попытки чередуются между последним известным каналом и
   расширенным сканированием основного и вторичного наборов каналов
2. Фильтрация и ранжирование beacon по правилам выбора родителя при rejoin в R22
   (см. ниже) и отбрасывание всех, кто не подходит в качестве родителя
3. Попытка `NLME-JOIN` методом Rejoin (с сохранённым ключом NWK) — сначала кандидат
   с минимальной глубиной, при неудаче — следующий подходящий родитель
4. Широковещательная рассылка `Device_annce`
5. В централизованной сети, где родители были слышны, но отклонили защищённый
   rejoin, — попытка Trust Center rejoin; если родитель принял его, но ключ
   сети не пришёл за 5 с, — через следующего подходящего родителя (не более трёх
   таких)
6. Если rejoin не удался — возврат к полному Network Steering

### Выбор родителя при rejoin (R22 §3.6.1.4.2)

§3.6.1.4.2 определяет rejoin на уровне NWK как идентичный ассоциации (§3.6.1.4.1),
за исключением того, что ассоциация MAC заменяется обменом NWK Rejoin
Request/Response, а подключение к **закрытой** сети разрешено.

`NwkLayer::select_rejoin_parents` (построенный на
`zigbee_nwk::nlme::RejoinParentCriteria`) одновременно фильтрует и упорядочивает
результат обнаружения.

**Базовая пригодность** — определяется по одному beacon
(`RejoinParentCriteria::is_base_eligible`). Должны выполняться все условия:

- его extended PAN ID равен `nwkExtendedPANID`;
- он заявляет свободную ёмкость **для запрашиваемого типа устройства**:
  `router_capacity` при rejoin в роли роутера, `end_device_capacity` при rejoin
  в роли конечного устройства. R22 требует ёмкость, хотя и снимает требование
  разрешённого подключения;
- его `nwkUpdateId` равен нашему или новее; сравнение идёт как для **8-битного
  порядкового номера**, поэтому сеть, у которой произошёл переход `0xFF → 0x00`,
  всё равно считается более свежей. Устаревший родитель отвергается, даже если его
  сигнал самый сильный, а неоднозначное расстояние в полокна (128) считается
  устаревшим в обоих направлениях. Это условие применяется **только когда наш
  собственный `nwkUpdateId` достоверен**: `RejoinParentCriteria::nwk_update_id` —
  это `Option<u8>`, заполняемый из `Nib::nwk_update_id()`, и устройство без
  достоверного состояния обновления (в заводском состоянии или восстановленное из
  записи без состояния обновления) никого не отвергает как устаревшего — см.
  [NWK → достоверность `nwkUpdateId`](nwk.ru.md);
- его стоимость линка (вычисляется из LQI beacon, R22 §3.6.3.1) действительна и не
  превышает `MAX_PARENT_LINK_COST` (3). Это жёсткое условие, а не штраф при ранжировании.

**Подходящесть** — определяется только по всему результату сканирования. Среди
базово пригодных кандидатов подходят только те, у которых **единственный самый
свежий** `nwkUpdateId`; базово пригодные кандидаты с более старым (но не устаревшим)
идентификатором обновления отбрасываются. «Самый свежий» вычисляется как максимальное
с учётом переполнения расстояние вперёд от нашего `nwkUpdateId`; для базово пригодных
кандидатов оно не превышает 127, поэтому результат детерминирован и при переполнении
(`RejoinParentCriteria::most_recent_update_id`).

Если локальное состояние обновления **неизвестно**, точки отсчёта нет, а сравнение
порядковых номеров на произвольном множестве не является полным порядком. Тогда самый
свежий идентификатор — неподвижная точка свёртки слева направо, только вперёд: первый
базово пригодный кандидат в порядке обнаружения задаёт начальный ответ, а следующий
заменяет его, только если он *строго новее*. Так более старые и неоднозначные значения
никогда не откатывают ответ назад, а порядок обнаружения разрешает все ничьи. Выбор
всё равно сужается ровно до одного идентификатора обновления, и успешный rejoin делает
этот идентификатор достоверным.

**Упорядочивание** подходящих кандидатов:

1. **минимальная глубина** — единственное предпочтение, которое указано в R22, а значит,
   единственное нормативное правило ранжирования;
2. *выбор реализации при равенстве*: меньшая стоимость линка при одинаковой глубине;
3. *выбор реализации при равенстве*: прежний родитель;
4. *выбор реализации при равенстве*: порядок обнаружения (сортировка стабильная).

Правила 2–4 выбраны только для того, чтобы порядок попыток был детерминированным;
спецификация их не ранжирует.

`NLME-JOIN` методом Rejoin повторно проверяет только **базовую пригодность**, поэтому
вручную выбранный дескриптор не может обойти правила для отдельного кандидата; такой
кандидат отклоняется с `NwkStatus::InvalidRequest` до передачи какого-либо кадра.
Семантика известного и неизвестного состояния обновления здесь та же, что и при выборе
по всему сканированию, потому что проверка построена на том же `RejoinParentCriteria`.
Правило самого свежего идентификатора обновления эта проверка намеренно не применяет:
без множества результатов сканирования она не может знать, какой идентификатор был
самым свежим, и этот фильтр остаётся на уровне политики (`select_rejoin_parents`).

Разрешение подключения намеренно *не* требуется: §3.6.1.4.2 допускает rejoin в
закрытую сеть. Для Network Steering на основе ассоциации это требование сохраняется.

### Выбор безопасности по сохранённому состоянию

Общий путь запуска runtime и приложения опирается на надёжно сохранённый
`node_join_link_key_type`, а не обрабатывает все сохранённые сети одинаково:

1. попытаться выполнить защищённый NWK rejoin с сохранённым активным сетевым ключом;
2. если он не удался и сохранённый тип централизованный (`0x00` или `0x02`),
   попытаться выполнить незащищённый Trust Center rejoin;
3. дождаться текущего сетевого ключа, зашифрованного сохранённым link key APS
   Trust Center;
4. зарезервировать и сохранить полученный ключ, номер последовательности, состояние
   родителя, входящий счётчик Trust Center и диапазон исходящих счётчиков NWK;
5. только после этого разослать `Device_annce` и разрешить обычный прикладной трафик.

Типы `0x01` и `0x03` означают распределённую безопасность. Для них переход к
Trust Center никогда не выполняется: R22 §4.6.3.3.2 разрешает эту процедуру только
в сети с централизованной безопасностью. Если фиксация состояния ключей не удалась,
`Device_annce` не отправляется, надёжно сохранённый маркер ожидающего rejoin остаётся,
и после перезагрузки попытка повторяется со старым зафиксированным состоянием.

## Полный пример: ввод в сеть конечного устройства

Вот как типичный датчик температуры подключается к сети:

```rust
use zigbee_bdb::{BdbLayer, BdbStatus, CommissioningMode};
use zigbee_bdb::attributes::BDB_PRIMARY_CHANNEL_SET;

// 1. Create the stack (MAC → NWK → APS → ZDO → BDB)
let mac = MyMacDriver::new();
let nwk = NwkLayer::new(mac, DeviceType::EndDevice);
let aps = ApsLayer::new(nwk);
let zdo = ZdoLayer::new(aps);
let mut bdb = BdbLayer::new(zdo);

// 2. Register our endpoint (temperature sensor)
bdb.zdo_mut().register_endpoint(SimpleDescriptor {
    endpoint: 1,
    profile_id: 0x0104,               // Home Automation
    device_id: 0x0302,                // Temperature Sensor
    device_version: 1,
    input_clusters: vec![
        0x0000,   // Basic
        0x0003,   // Identify
        0x0402,   // Temperature Measurement
    ].into(),
    output_clusters: heapless::Vec::new(),
});

// 3. Initialize BDB (F&B must be enabled as a capability first)
bdb.attributes_mut().node_commissioning_capability =
    CommissioningMode::FINDING_BINDING;
bdb.initialize()?;

// 4. Configure commissioning
bdb.attributes_mut().commissioning_mode =
    CommissioningMode::STEERING.or(CommissioningMode::FINDING_BINDING);

// 5. Commission! This will:
//    - Skip Touchlink (not requested)
//    - Run Network Steering (scan, join, announce) and arm the TCLK exchange
//    - Skip Formation (we're an End Device, not supported)
//    - Return at network-up while the TCLK exchange is armed
bdb.commission().await?;
while let TclkProgress::InProgress = bdb.advance_tclk_exchange(None).await {}

// 6. We're on the network! Now run Finding & Binding on endpoint 1
assert!(bdb.is_on_network());
bdb.finding_binding_initiator(1).await?;

// 7. Now send periodic temperature reports via indirect addressing
//    (bindings were created by F&B)
loop {
    let temp = read_temperature_sensor();
    send_zcl_report(bdb.zdo_mut().aps_mut(), 0x0402, temp).await;
    sleep(60_seconds).await;
}
```

## Полный пример: создание сети координатором

А вот как координатор создаёт сеть и управляет ею:

```rust
// 1. Create the stack as Coordinator
let nwk = NwkLayer::new(mac, DeviceType::Coordinator);
let aps = ApsLayer::new(nwk);
let zdo = ZdoLayer::new(aps);
let mut bdb = BdbLayer::new(zdo);

// 2. Initialize
bdb.initialize()?;

// 3. Form the network (formation needs a durable commit point)
bdb.attributes_mut().commissioning_mode = CommissioningMode::FORMATION;
bdb.commission_with_formation_persistence(&mut store).await?;

// The network is now active:
// - NWK key is installed
// - Permit joining is open for 180 seconds
// - We are the Trust Center

// 4. Later, open joining for more devices
bdb.attributes_mut().commissioning_mode = CommissioningMode::STEERING;
bdb.commission().await?;
// This calls steer_on_network() which broadcasts Mgmt_Permit_Joining_req
```

## Итоги

Ввод в сеть по BDB — стандартизированный и совместимый способ подключить
устройства Zigbee 3.0 к сети:

- **Network Steering** покрывает типичный случай подключения к существующей сети
  (сканирование каналов, подключение к лучшей PAN, обмен ключами с TC).
- **Network Formation** позволяет координаторам создавать новые PAN с правильной
  настройкой Trust Center.
- **Finding & Binding** автоматизирует утомительное создание привязок между
  совместимыми устройствами с помощью кластера Identify.
- **Touchlink** даёт удобный для пользователя ввод в сеть по близости
  (экспериментально, за feature — нужна поддержка Inter-PAN в MAC).
- **Конечный автомат** запускает методы в порядке приоритета и обрабатывает переходы
  к запасным вариантам.
- **Сброс к заводским настройкам** и **rejoin** дают пути восстановления, когда
  что-то пошло не так.

Всем этим управляет структура `BdbLayer` и её конфигурация `BdbAttributes`.
Задайте атрибуты, вызовите `commission()` — остальное zigbee-rs сделает сам.
