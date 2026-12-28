[English](foundation.md) | **Русский**
<!-- source: foundation.md sha256:17af1ee1aa44 -->

# Базовые команды ZCL (Foundation)

Foundation-команды — это **глобальный набор команд, общий для всех кластеров ZCL**. Они отвечают за чтение, запись, отчёты и обнаружение атрибутов, а также за Default Response. В zigbee-rs runtime обрабатывает их автоматически — коду вашего кластера редко приходится работать с ними напрямую.

Все foundation-типы находятся в `zigbee_zcl::foundation`.

## Обзор команд

| ID | Команда | Направление | ID ответа |
|----|---------|-------------|-----------|
| `0x00` | Read Attributes | Client → Server | `0x01` |
| `0x01` | Read Attributes Response | Server → Client | — |
| `0x02` | Write Attributes | Client → Server | `0x04` |
| `0x03` | Write Attributes Undivided | Client → Server | `0x04` |
| `0x04` | Write Attributes Response | Server → Client | — |
| `0x05` | Write Attributes No Response | Client → Server | — |
| `0x06` | Configure Reporting | Client → Server | `0x07` |
| `0x07` | Configure Reporting Response | Server → Client | — |
| `0x08` | Read Reporting Configuration | Client → Server | `0x09` |
| `0x09` | Read Reporting Configuration Response | Server → Client | — |
| `0x0A` | Report Attributes | Server → Client | — |
| `0x0B` | Default Response | В обе стороны | — |
| `0x0C` | Discover Attributes | Client → Server | `0x0D` |
| `0x0D` | Discover Attributes Response | Server → Client | — |
| `0x11` | Discover Commands Received | Client → Server | `0x12` |
| `0x13` | Discover Commands Generated | Client → Server | `0x14` |
| `0x15` | Discover Attributes Extended | Client → Server | `0x16` |

Среда выполнения отвечает на `0x00` и `0x08` только целыми записями. То, что не
помещается, пропускается, и клиент запрашивает остаток. Оконечное устройство не
умеет отправлять фрагменты APS, поэтому его ответ — один кадр (80 байт вместе с
заголовком ZCL); сборка с `router` отвечает объёмом до 128 байт.

В Rust они описаны перечислением:

```rust
pub enum FoundationCommandId {
    ReadAttributes           = 0x00,
    ReadAttributesResponse   = 0x01,
    WriteAttributes          = 0x02,
    WriteAttributesUndivided = 0x03,
    WriteAttributesResponse  = 0x04,
    WriteAttributesNoResponse = 0x05,
    ConfigureReporting       = 0x06,
    ConfigureReportingResponse = 0x07,
    ReadReportingConfig      = 0x08,
    ReadReportingConfigResponse = 0x09,
    ReportAttributes         = 0x0A,
    DefaultResponse          = 0x0B,
    DiscoverAttributes       = 0x0C,
    DiscoverAttributesResponse = 0x0D,
    DiscoverCommandsReceived = 0x11,
    DiscoverCommandsReceivedResponse = 0x12,
    DiscoverCommandsGenerated = 0x13,
    DiscoverCommandsGeneratedResponse = 0x14,
    DiscoverAttributesExtended = 0x15,
    DiscoverAttributesExtendedResponse = 0x16,
}
```

---

## Read Attributes (0x00 / 0x01)

Самая распространённая foundation-команда. Координатор или партнёр по привязке (binding) читает значения атрибутов кластера.

**Запрос** — список `AttributeId`:

```rust
use zigbee_zcl::foundation::read_attributes::*;

let req = ReadAttributesRequest::parse(&payload)?;
// req.attributes: Vec<AttributeId, 16>
```

**Обработка** — runtime автоматически вызывает `process_read_dyn()`:

```rust
use zigbee_zcl::foundation::read_attributes::process_read_dyn;

let response = process_read_dyn(cluster.attributes(), &request);
// Each record: { id, status, data_type, value }
```

Каждая запись `ReadAttributeRecord` в ответе содержит:
- `id` — запрошенный ID атрибута;
- `status` — `Success`, `UnsupportedAttribute`, `WriteOnly` или `Failure` (атрибут объявлен, но значение не сохранено);
- `data_type` / `value` — присутствуют, только если `status == Success`.

---

## Write Attributes (0x02 / 0x04)

Записывает один или несколько атрибутов. Runtime проверяет **права доступа** (запись в атрибуты только для чтения отклоняется) и **типы** (несовпадающие типы данных отклоняются).

```rust
use zigbee_zcl::foundation::write_attributes::*;

let req = WriteAttributesRequest::parse(&payload)?;
let resp = process_write_dyn(cluster.attributes_mut(), &req);
// resp.records: Vec<WriteAttributeStatusRecord, 16>
```

`parse()` возвращает `None`, если хотя бы одна запись использует отключённый или
неподдерживаемый тип данных. Runtime вместо этого использует
`WriteAttributesRequest::parse_checked()`. Он возвращает `WriteAttributesParseOutcome`
с декодируемыми записями и ошибками `INVALID_DATA_TYPE` / `INVALID_VALUE` для
отдельных записей; затем они объединяются в порядке запроса через
`merge_in_request_order()`. Тип, для которого у этого стека нет значения,
например `map24`, стоит только своей записи: его ширина указана в его теге. На
пустую, обрезанную или использующую неопределённый тип полезную нагрузку
отвечает `MALFORMED_COMMAND`. Так же работает Configure Reporting.

**Write Attributes Undivided** (0x03) работает по принципу «всё или ничего»: каждая запись сначала проходит предварительную проверку через `validate_write_undivided_dyn()` (с помощью `AttributeStoreMutAccess::validate_set()`). Если запись хотя бы одного атрибута завершилась бы ошибкой, не применяется ни одна:

```rust
let resp = process_write_undivided_dyn(cluster.attributes_mut(), &req);
```

**Write Attributes No Response** (0x05) записывает атрибуты молча, без кадра ответа:

```rust
process_write_no_response_dyn(cluster.attributes_mut(), &req);
```

По спецификации ZCL, если все записи прошли успешно, ответ состоит из одного байта `0x00` (Success). В ответе по отдельности перечисляются только атрибуты с ошибкой.

---

## Configure Reporting (0x06 / 0x07)

Настраивает периодические отчёты об атрибутах и отчёты по изменению. `ReportingEngine` хранит эти настройки и решает, когда формировать кадры `ReportAttributes` (0x0A).

```rust
use zigbee_zcl::foundation::reporting::*;

let req = ConfigureReportingRequest::parse(&payload)?;
for config in &req.configs {
    engine.configure_for_cluster(endpoint, cluster_id, config.clone())?;
}
```

Движок хранит до `MAX_REPORT_CONFIGS` записей на все endpoint'ы и кластеры:
16 по умолчанию, 8 с feature `constrained-memory`, 4 с
`compact-single-endpoint`.

Каждый `ReportingConfig` содержит:

| Поле | Описание |
|------|----------|
| `direction` | `Send` (0x00) или `Receive` (0x01) |
| `attribute_id` | Атрибут, о котором нужно отчитываться |
| `data_type` | Тип данных ZCL этого атрибута |
| `min_interval` | Минимальный интервал между отчётами, в секундах |
| `max_interval` | Максимальный интервал между отчётами, в секундах; `0` отключает периодические отчёты, `0xFFFF` отключает все автоматические отчёты |
| `reportable_change` | Минимальное изменение значения, вызывающее отчёт (только для аналоговых типов) |

Каждая запись получает собственный статус в ответе 0x07: `UNSUPPORTED_ATTRIBUTE`,
`UNREPORTABLE_ATTRIBUTE`, `INVALID_DATA_TYPE` или `INSUFFICIENT_SPACE` — для
записи, которую устройство не может выполнить, и `SUCCESS` — для остальных.
Успешные записи остаются настроенными, даже если соседняя запись в той же
команде завершилась ошибкой.

При `max_interval = 0` отчёты по изменению по-прежнему учитывают
`min_interval` и `reportable_change`; неизменившееся значение не порождает
отчёт при каждой проверке. При `max_interval = 0xFFFF` ни начальное значение,
ни последующие изменения не порождают автоматических отчётов — даже после
насыщения счётчика прошедшего времени. Явный снимок по запросу оператора через
`force_all_due()` доступен в обоих режимах и обходит интервалы ровно один раз.

`min_interval = 0xFFFF` вместе с `max_interval = 0` — не конфигурация, а просьба
вернуть атрибуту конфигурацию по умолчанию (ZCL r8 §2.5.7.1.6): механизм отчётов
удаляет конфигурацию клиента, а `ZigbeeNode` снова устанавливает значения продукта
по умолчанию — только для этого атрибута. То же происходит со всеми атрибутами,
когда устройство покидает сеть: следующая сеть не наследует то, что настроил клиент
прежней.

Отдельные вспомогательные функции `ConfigureReportingRequest::parse()` и
`ReadReportingConfigRequest::parse()` требуют непустую полезную нагрузку из
полных записей. Обрезанный хвост приводит к отклонению всего запроса, а не к
возврату только его корректного начала.

### Состояние interview (runtime)

`zigbee-runtime` дополнительно запоминает, какие пары `(endpoint, cluster)`
настроил **удалённый** клиент, в
[`remote_reporting`](https://github.com/faronov/zigbee-rs/blob/master/zigbee-runtime/src/remote_reporting.rs). Это хранилище отдельно от
`ReportingEngine`, где также лежат собственные настройки продукта по умолчанию.
Кластер записывается, только если вся команда была корректно сформирована
*и каждая запись вернула `SUCCESS`*, команда не была пустой и все записи
использовали направление Send. Команды только с Receive и команды со смешанными
направлениями не продвигают прогресс исходящих отчётов. Подходящая команда
выдаётся как `StackEvent::ReportingConfigured` вместо общего `CommandReceived`.
Приложения на основе профилей определяют завершение по точному набору ожидаемых
ID кластеров активного профиля; посторонний настроенный серверный кластер не
может заменить отсутствующий кластер с отчётами. См.
[главу о цикле событий](../core-concepts/event-loop.ru.md).

---

## Report Attributes (0x0A)

Отправляется сервером, когда срабатывает настроенный отчёт. Этим занимается `ReportingEngine`:

```rust
// In the main loop, advance timers:
engine.tick(elapsed_seconds);

// Then check each cluster for due reports:
let mut reports = heapless::Vec::new();
engine.check_and_collect_dyn(
    endpoint, cluster_id, cluster.attributes(), &mut reports,
);
if !reports.is_empty() {
    let payload = ReportAttributes { reports };
    // Send payload as ZCL frame with command ID 0x0A
}
```

Движок отслеживает состояние каждого атрибута:
- **время**, прошедшее с последнего отчёта;
- **последнее отправленное значение** — для обнаружения изменений;
- для **аналоговых типов** проверяет, превышает ли изменение заданный порог;
- для **дискретных типов** отчёт вызывает любое изменение значения.

---

## Default Response (0x0B)

Отправляется в ответ на любую команду, у которой нет собственного ответа кластера, если только отправитель не установил флаг «disable default response».

```rust
use zigbee_zcl::foundation::default_response::DefaultResponse;

let dr = DefaultResponse {
    command_id: 0x00,           // The command this responds to
    status: ZclStatus::Success, // Result
};
let mut buf = [0u8; 2];
dr.serialize(&mut buf);
```

Runtime формирует Default Response автоматически, когда `handle_command()` возвращает `Ok(empty_vec)` или `Err(status)`.

---

## Discover Attributes (0x0C / 0x0D)

Позволяет клиенту перечислить атрибуты, которые поддерживает кластер, начиная с заданного ID атрибута.

```rust
use zigbee_zcl::foundation::discover::*;

let req = DiscoverAttributesRequest::parse(&payload)?;
let resp = process_discover_dyn(cluster.attributes(), &req);
// resp.complete: bool (true = all attributes returned)
// resp.attributes: Vec<DiscoverAttributeInfo, 16>
//   each: { id: AttributeId, data_type: ZclDataType }
```

---

## Discover Attributes Extended (0x15 / 0x16)

Аналог Discover Attributes, но дополнительно возвращает флаги доступа для каждого атрибута:

```rust
let resp = process_discover_extended_dyn(cluster.attributes(), &req);
// resp.attributes: Vec<DiscoverAttributeExtendedInfo, 16>
//   each: { id, data_type, access_control }
//   access_control bits: 0x01=readable, 0x02=writable, 0x04=reportable
```

---

## Discover Commands (0x11–0x14)

Перечисляет команды кластера, которые он поддерживает. Каждый кластер реализует `received_commands()` и `generated_commands()`:

```rust
// The Cluster trait provides:
fn received_commands(&self) -> heapless::Vec<u8, 32>;
fn generated_commands(&self) -> heapless::Vec<u8, 32>;

// Processing:
let resp = process_discover_commands(
    &cluster.received_commands(), req.start_command_id, req.max_results,
);
```

---

## Как runtime обрабатывает foundation-команды

Обрабатывать foundation-команды самостоятельно почти никогда не нужно. Runtime zigbee-rs:

1. **Разбирает** входящий кадр ZCL (`ZclFrame::parse`) и проверяет `header.frame_type()`.
2. **Foundation-кадры** (`ZclFrameType::Global`, 0b00) передаются соответствующему обработчику:
   - Read Attributes → `process_read_dyn()`
   - Write Attributes → `process_write_dyn()` или `process_write_undivided_dyn()`
   - Configure Reporting → `ReportingEngine::configure_for_cluster()`
   - Discover → `process_discover_dyn()` / `process_discover_extended_dyn()`
3. **Кадры конкретного кластера** (`ZclFrameType::ClusterSpecific`, 0b01) передаются в `handle_command_from()` вашего кластера; его реализация по умолчанию перенаправляет вызов в `handle_command()`.
4. **Отчёты** запускаются циклом событий, который периодически вызывает `engine.tick()` и `check_and_collect_dyn()`.

Поэтому вашей реализации `Cluster` достаточно:
- регистрировать атрибуты с правильными режимами `AttributeAccess`;
- реализовать `handle_command()` для команд кластера;
- реализовать `received_commands()` / `generated_commands()` для обнаружения;
- реализовать `reset_to_factory_defaults()` (обязательно; используется командой Basic `ResetToFactoryDefaults`).
