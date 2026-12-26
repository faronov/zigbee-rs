[English](general.md) | **Русский**
<!-- source: general.md sha256:205121e43d84 -->

# Общие кластеры (General)

Общие кластеры дают базовую функциональность, нужную большинству Zigbee-устройств. В этой главе описан каждый общий кластер, реализованный в zigbee-rs.

---

## Basic (0x0000)

**Обязателен для всех Zigbee-устройств.** Публикует сведения об устройстве и версиях.

| Атрибут | ID | Тип | Доступ | Описание |
|---------|----|-----|--------|----------|
| ZCLVersion | `0x0000` | U8 | Read | Ревизия ZCL (8) |
| ApplicationVersion | `0x0001` | U8 | Read | Версия приложения |
| StackVersion | `0x0002` | U8 | Read | Версия стека |
| HWVersion | `0x0003` | U8 | Read | Версия аппаратной части |
| ManufacturerName | `0x0004` | CharString | Read | Название производителя |
| ModelIdentifier | `0x0005` | CharString | Read | Идентификатор модели |
| DateCode | `0x0006` | CharString | Read | Код даты |
| PowerSource | `0x0007` | Enum8 | Read | Источник питания (0x01 = сеть, 0x03 = батарея) |
| LocationDescription | `0x0010` | CharString | R/W | Местоположение, задаваемое пользователем |
| SWBuildID | `0x4000` | CharString | Read | Идентификатор сборки ПО |

**Команды:** `ResetToFactoryDefaults` (0x00)

```rust
use zigbee_zcl::clusters::basic::{BasicCluster, PowerSource};

let basic = BasicCluster::new(
    "zigbee-rs",     // manufacturer
    "MyDevice",      // model
    "20250101",      // date code
    "1.0.0",         // sw build
    PowerSource::Battery,
);
```

`BasicCluster::new_with_application_version()` дополнительно задаёт
ApplicationVersion (по умолчанию 1). Строки длиннее `MAX_STRING_LEN`
обрезаются по границе символа UTF-8.

Обычно приложение устройства настраивает этот кластер, которым владеет runtime,
через `DeviceBuilder`, а не создаёт второй экземпляр.

---

## Power Configuration (0x0001)

Контроль батареи и пороги тревог.

| Атрибут | ID | Тип | Доступ | Описание |
|---------|----|-----|--------|----------|
| BatteryVoltage | `0x0020` | U8 | Report | Напряжение в единицах 100 мВ |
| BatteryPercentageRemaining | `0x0021` | U8 | Report | Заряд в единицах 0,5 % |
| BatterySize | `0x0031` | Enum8 | R/W | Типоразмер батареи (3 = AA, 4 = AAA, …) |
| BatteryQuantity | `0x0033` | U8 | R/W | Количество элементов питания |
| BatteryRatedVoltage | `0x0034` | U8 | R/W | Номинальное напряжение (в единицах 100 мВ) |
| BatteryAlarmMask | `0x0035` | Bitmap8 | R/W | Биты включения тревог |
| BatteryVoltageMinThreshold | `0x0036` | U8 | R/W | Порог низкого напряжения |
| BatteryAlarmState | `0x003E` | Bitmap32 | Read | Биты активных тревог |

```rust
use zigbee_zcl::clusters::power_config::PowerConfigCluster;

let mut pwr = PowerConfigCluster::new();
pwr.set_battery_voltage(33);       // 3.3V
pwr.set_battery_percentage(200);   // 100%
pwr.set_battery_size(3);           // AA
pwr.set_battery_quantity(2);
pwr.set_battery_voltage_min_threshold(24); // 2.4V alarm threshold
pwr.update_alarm_state();           // Recalculate alarms
```

---

## Device Temperature Configuration (0x0002)

Внутренняя температура устройства с учётом минимума/максимума и порогами тревог.

| Атрибут | ID | Тип | Доступ |
|---------|----|-----|--------|
| CurrentTemperature | `0x0000` | I16 | Read |
| MinTempExperienced | `0x0001` | I16 | Read |
| MaxTempExperienced | `0x0002` | I16 | Read |
| OverTempTotalDwell | `0x0003` | U16 | Read |
| DeviceTempAlarmMask | `0x0010` | U8 | R/W |
| LowTempThreshold / HighTempThreshold | `0x0011` / `0x0012` | I16 | R/W |
| LowTempDwellTripPoint / HighTempDwellTripPoint | `0x0013` / `0x0014` | U24 | R/W |

Ради совместимости с ZHA значения хранятся в **сотых долях градуса**
(2500 = 25,00 °C), а не в целых градусах, как в спецификации.

```rust
use zigbee_zcl::clusters::device_temp_config::DeviceTempConfigCluster;

let mut dev_temp = DeviceTempConfigCluster::new();
dev_temp.set_temperature(2500); // also updates min/max experienced
```

---

## Identify (0x0003)

Позволяет координатору попросить устройство обозначить себя (например, помигать светодиодом).

| Атрибут | ID | Тип | Доступ |
|---------|----|-----|--------|
| IdentifyTime | `0x0000` | U16 | R/W |

**Команды:** `Identify` (0x00), `IdentifyQuery` (0x01), `TriggerEffect` (0x40)

```rust
let endpoint = 1;
if device.is_identifying(endpoint) {
    toggle_led();
}
// Check for trigger effects:
if let Some((effect_id, variant)) = device.take_identify_effect(endpoint) {
    play_effect(effect_id, variant);
}
```

Стандартным кластером Identify владеет `ZigbeeDevice`, он же вызывает его tick.
Приложение может опросить состояние через `device.is_identifying(endpoint)` и
забрать эффекты через `device.take_identify_effect(endpoint)`.

---

## Groups (0x0004)

Управляет членством в группах для групповой (multicast) адресации.

| Атрибут | ID | Тип | Доступ |
|---------|----|-----|--------|
| NameSupport | `0x0000` | Bitmap8 | Read |

**Команды:** `AddGroup` (0x00), `ViewGroup` (0x01), `GetGroupMembership` (0x02), `RemoveGroup` (0x03), `RemoveAllGroups` (0x04), `AddGroupIfIdentifying` (0x05)

```rust
use zigbee_zcl::clusters::groups::{GroupsCluster, GroupAction};

let mut groups = GroupsCluster::new();
// After handling a command, check for APS table actions:
match groups.take_action() {
    GroupAction::Added(id) => aps_add_group(endpoint, id),
    GroupAction::Removed(id) => aps_remove_group(endpoint, id),
    GroupAction::RemovedAll => aps_remove_all_groups(endpoint),
    GroupAction::None => {},
}
```

---

## Scenes (0x0005)

Сохраняет и восстанавливает снимки атрибутов (сцены), связанные с группами.

| Атрибут | ID | Тип | Доступ |
|---------|----|-----|--------|
| SceneCount | `0x0000` | U8 | Read |
| CurrentScene | `0x0001` | U8 | Read |
| CurrentGroup | `0x0002` | U16 | Read |
| SceneValid | `0x0003` | Bool | Read |
| NameSupport | `0x0004` | Bitmap8 | Read |
| LastConfiguredBy | `0x0005` | IEEE | Read |

**Команды:** `AddScene` (0x00), `ViewScene` (0x01), `RemoveScene` (0x02), `RemoveAllScenes` (0x03), `StoreScene` (0x04), `RecallScene` (0x05), `GetSceneMembership` (0x06)

Кластер ведёт таблицу сцен фиксированной ёмкости (16 записей) с данными расширений для снимков атрибутов.

```rust
use zigbee_zcl::clusters::scenes::ScenesCluster;

let scenes = ScenesCluster::new();
// scene_count() returns number of active scenes
```

---

## On/Off (0x0006)

Самый распространённый кластер исполнительных устройств — управляет логическим состоянием «включено/выключено».

| Атрибут | ID | Тип | Доступ | Описание |
|---------|----|-----|--------|----------|
| OnOff | `0x0000` | Bool | Report | Текущее состояние |
| GlobalSceneControl | `0x4000` | Bool | Read | Флаг вызова глобальной сцены |
| OnTime | `0x4001` | U16 | R/W | Остаток времени включения по таймеру (в 1/10 с) |
| OffWaitTime | `0x4002` | U16 | R/W | Остаток времени ожидания выключения (в 1/10 с) |
| StartUpOnOff | `0x4003` | Enum8 | R/W | Поведение при включении питания |

**Команды:** `Off` (0x00), `On` (0x01), `Toggle` (0x02), `OffWithEffect` (0x40), `OnWithRecallGlobalScene` (0x41), `OnWithTimedOff` (0x42)

```rust
use zigbee_zcl::clusters::on_off::OnOffCluster;

let mut on_off = OnOffCluster::new();
assert!(!on_off.is_on());

// In the 100ms timer callback:
on_off.tick(); // manages OnTime/OffWaitTime timers

// On startup:
on_off.apply_startup(previous_state);
```

---

## On/Off Switch Configuration (0x0007)

| Атрибут | ID | Тип | Доступ |
|---------|----|-----|--------|
| SwitchType | `0x0000` | Enum8 | Read |
| SwitchActions | `0x0010` | Enum8 | R/W |

```rust
use zigbee_zcl::clusters::on_off_switch_config::*;

let cfg = OnOffSwitchConfigCluster::new(SWITCH_TYPE_TOGGLE);
```

---

## Level Control (0x0008)

Плавное изменение яркости с помощью `TransitionManager` (`zigbee_zcl::transition`).

| Атрибут | ID | Тип | Доступ | Описание |
|---------|----|-----|--------|----------|
| CurrentLevel | `0x0000` | U8 | Report | Текущая яркость (0–254) |
| RemainingTime | `0x0001` | U16 | Read | Оставшееся время перехода (в 1/10 с) |
| MinLevel | `0x0002` | U8 | Read | Минимальный уровень |
| MaxLevel | `0x0003` | U8 | Read | Максимальный уровень |
| OnOffTransitionTime | `0x0010` | U16 | R/W | Время перехода по умолчанию |
| OnLevel | `0x0011` | U8 | R/W | Уровень при включении |
| Options | `0x000F` | Bitmap8 | R/W | Битовая маска опций (только хранится) |
| StartUpCurrentLevel | `0x4000` | U8 | R/W | Уровень при подаче питания |

**Команды:** `MoveToLevel` (0x00), `Move` (0x01), `Step` (0x02), `Stop` (0x03), `MoveToLevelWithOnOff` (0x04), `MoveWithOnOff` (0x05), `StepWithOnOff` (0x06), `StopWithOnOff` (0x07)

```rust
use zigbee_zcl::clusters::level_control::LevelControlCluster;

let mut level = LevelControlCluster::new();
// In the 100ms timer callback:
level.tick(1); // 1 decisecond
let brightness = level.current_level(); // 0–254
set_pwm(brightness);
```

---

## Time (0x000A)

Предоставляет время UTC и сведения о часовом поясе. Атрибуты `Time`, `TimeStatus`, `TimeZone`,
`DstStart`/`DstEnd`/`DstShift` и `ValidUntilTime` доступны для записи, чтобы координатор
мог установить время; `StandardTime`, `LocalTime` и `LastSetTime` — только для чтения.

```rust
use zigbee_zcl::clusters::time::TimeCluster;

let mut time = TimeCluster::new();
time.set_time(zcl_utc_seconds); // seconds since 2000-01-01 (ZCL epoch)
let now = time.get_time();
```

---

## Alarms (0x0009)

Публикует `AlarmCount` и принимает команды `ResetAlarm` (0x00), `ResetAllAlarms` (0x01),
`GetAlarm` (0x02) и `ResetAlarmLog` (0x03). Журнал тревог не хранится: Get Alarm
всегда отвечает «не найдено», а команды сброса обнуляют `AlarmCount`.
Исходящие уведомления Alarm приложение формирует с помощью
`AlarmsCluster::build_alarm_payload()`.

```rust
use zigbee_zcl::clusters::alarms::AlarmsCluster;

let payload = AlarmsCluster::build_alarm_payload(alarm_code, cluster_id);
```

---

## OTA Upgrade (0x0019)

Клиентский кластер для обновления прошивки по воздуху. Отслеживает версию образа, смещение в файле и состояние загрузки.

```rust
use zigbee_zcl::clusters::ota::OtaCluster;

let mut ota = OtaCluster::new(manufacturer_code, image_type, current_version);
// See also: zigbee_zcl::clusters::ota_image for image header parsing
```

---

## Poll Control (0x0020)

Управляет интервалами опроса для спящих конечных устройств (SED).

| Атрибут | ID | Тип | Доступ |
|---------|----|-----|--------|
| CheckInInterval | `0x0000` | U32 | R/W |
| LongPollInterval | `0x0001` | U32 | Read |
| ShortPollInterval | `0x0002` | U16 | Read |
| FastPollTimeout | `0x0003` | U16 | R/W |
| CheckInIntervalMin / LongPollIntervalMin | `0x0004` / `0x0005` | U32 | Read |
| FastPollTimeoutMax | `0x0006` | U16 | Read |

**Команды:** C→S `CheckInResponse` (0x00), `FastPollStop` (0x01),
`SetLongPollInterval` (0x02), `SetShortPollInterval` (0x03); S→C `CheckIn` (0x00).

```rust
use zigbee_zcl::clusters::poll_control::PollControlCluster;

let mut poll = PollControlCluster::new();
if poll.tick() { // call every 250 ms (quarter-second)
    let payload = poll.trigger_checkin(); // send as CheckIn (0x00)
}
```

`PollControlCluster::with_config(PollControlConfig { .. })` задаёт значения
атрибутов при включении и диапазоны, которые клиент может записать или запросить
(минимум check-in, минимум/максимум long poll, максимальный таймаут fast poll).
Команды вне этих диапазонов возвращают `INVALID_VALUE`. `take_fast_poll_event()`
сообщает приложению о запуске fast poll по Check-in Response и о Fast Poll Stop;
сам период опроса задаёт приложение. `sensor-sed-app` обслуживает это через
`SensorProfile::poll_control_mut`.

`state()` / `restore_state()` дают доступ к значениям, которые может менять клиент
(`PollControlState`: CheckInInterval, LongPollInterval, ShortPollInterval,
FastPollTimeout). `restore_state` проверяет их вместе на соответствие ограничениям
`PollControlConfig` продукта и отклоняет несогласованное состояние.
`zigbee_runtime::reporting_store::ReportingPersistence::{restore_with,
sync_with}` сохраняет их как необязательную 13-байтовую секцию снимка отчётов,
привязанную к extended PAN ID сети, к которой подключено устройство; без бэкенда
сохранения состояния после сброса значения возвращаются к значениям продукта по умолчанию.
Устройство, загрузившееся без родителя, хранит снимок и применяет его после повторного
подключения (rejoin). Когда оно покидает сеть, `sensor-sed-app` возвращает кластеру значения продукта.

`sensor-sed-app` просыпается ради Check-in, срок которого наступает между двумя опросами,
поэтому CheckInInterval не обязан быть кратен LongPollInterval.

---

## Green Power (0x0021)

Прокси/приёмник (sink) для устройств Green Power (датчиков без батарей).

```rust
use zigbee_zcl::clusters::green_power::{GreenPowerCluster, GpRole};

let gp = GreenPowerCluster::new(GpRole::Proxy); // or Sink / Combined
```

---

## Diagnostics (0x0B05)

Диагностические счётчики сети и аппаратной части (счётчики Rx/Tx на уровнях MAC/APS,
`NumberOfResets`, `LastMessageLQI`/`LastMessageRSSI`). Все атрибуты доступны
только для чтения.

```rust
use zigbee_zcl::clusters::diagnostics::{DiagnosticsCluster, ATTR_MAC_TX_UCAST};

let mut diag = DiagnosticsCluster::new();
diag.increment_counter(ATTR_MAC_TX_UCAST);
```

---

## Analog, Binary и Multistate (Basic) (0x000C–0x0012)

Кластеры значений в стиле BACnet. Все они публикуют `PresentValue` (0x0055),
`StatusFlags` (0x006F), `OutOfService` (0x0051), `Reliability` (0x0067) и
`ApplicationType` (0x0100).

| ID | Кластер | Структура | Тип PresentValue | Сеттер |
|----|---------|-----------|------------------|--------|
| `0x000C` | Analog Input | `AnalogInputCluster` | Float32 (с отчётами) | `set_present_value(f32)` |
| `0x000D` | Analog Output | `AnalogOutputCluster` | Float32 (R/W) | `set_present_value(f32)` |
| `0x000E` | Analog Value | `AnalogValueCluster` | Float32 (R/W) | `set_present_value(f32)` |
| `0x000F` | Binary Input | `BinaryInputCluster` | Bool (с отчётами) | `set_present_value(bool)` |
| `0x0010` | Binary Output | `BinaryOutputCluster` | Bool (R/W) | `set_present_value(bool)` |
| `0x0011` | Binary Value | `BinaryValueCluster` | Bool (R/W) | `set_present_value(bool)` |
| `0x0012` | Multistate Input | `MultistateInputCluster` | U16 (с отчётами) | `set_value(u16)` |

Кластеры Analog компилируются только с feature `float32` (включена по
умолчанию). `MultistateInputCluster::new(number_of_states)` принимает значение
`NumberOfStates`.

---

## Общий шаблон

Все общие кластеры устроены одинаково:

```rust
use zigbee_zcl::clusters::Cluster;

// 1. Create the cluster
let mut cluster = OnOffCluster::new();

// 2. The runtime dispatches foundation commands automatically
//    (read attributes, write attributes, reporting, discovery)

// 3. Cluster-specific commands go through handle_command():
let result = cluster.handle_command(CommandId(0x02), &[]); // Toggle

// 4. Read attributes from application code:
let val = cluster.attributes().get(AttributeId(0x0000));

// 5. If the cluster has a tick(), call it from your timer:
cluster.tick();
```
