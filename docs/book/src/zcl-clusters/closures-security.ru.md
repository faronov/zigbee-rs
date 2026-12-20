[English](closures-security.md) | **Русский**
<!-- source: closures-security.md sha256:09e66caebb0f -->

# Кластеры запирающих устройств и безопасности

Кластеры для физического контроля доступа (дверные замки, шторы и жалюзи) и обнаружения вторжений (зоны IAS).

---

## Door Lock (0x0101)

Полнофункциональный дверной замок с управлением PIN-кодами, автоматическим повторным запиранием и режимами работы.

### Атрибуты

| Атрибут | ID | Тип | Доступ | Описание |
|---------|----|-----|--------|----------|
| LockState | `0x0000` | Enum8 | Report | 0 = NotFullyLocked, 1 = Locked, 2 = Unlocked |
| LockType | `0x0001` | Enum8 | Read | DeadBolt(0), Magnetic(1), Other(2) и т. д. |
| ActuatorEnabled | `0x0002` | Bool | Read | Привод исправен |
| DoorState | `0x0003` | Enum8 | Report | Open(0), Closed(1), Jammed(2) и т. д. |
| DoorOpenEvents | `0x0004` | U32 | R/W | Счётчик открываний двери |
| DoorClosedEvents | `0x0005` | U32 | R/W | Счётчик закрываний двери |
| OpenPeriod | `0x0006` | U16 | R/W | Период до автоматического закрытия |
| NumberOfLogRecordsSupported | `0x0010` | U16 | Read | Поддерживаемое число записей журнала |
| NumberOfTotalUsersSupported | `0x0011` | U16 | Read | Поддерживаемое общее число пользователей |
| NumberOfPINUsersSupported | `0x0012` | U16 | Read | Максимум пользователей с PIN |
| NumberOfRFIDUsersSupported | `0x0013` | U16 | Read | Максимум пользователей с RFID |
| MaxPINCodeLength | `0x0017` | U8 | Read | Максимальная длина PIN (по умолчанию 8) |
| MinPINCodeLength | `0x0018` | U8 | Read | Минимальная длина PIN (по умолчанию 4) |
| Language | `0x0021` | CharString | R/W | Язык отображения |
| AutoRelockTime | `0x0023` | U32 | R/W | Задержка автоматического запирания в секундах |
| OperatingMode | `0x0025` | Enum8 | R/W | Normal(0), Vacation(1), Privacy(2) и т. д. |

### Команды (Client → Server)

| ID | Команда | Описание |
|----|---------|----------|
| `0x00` | LockDoor | Запереть дверь |
| `0x01` | UnlockDoor | Отпереть (запускает таймер автоматического запирания) |
| `0x02` | Toggle | Переключить запереть/отпереть |
| `0x03` | UnlockWithTimeout | Отпереть и запустить таймер автоматического запирания (используется `AutoRelockTime`; таймаут из полезной нагрузки не используется) |
| `0x05` | SetPINCode | Задать PIN пользователя |
| `0x06` | GetPINCode | Получить PIN пользователя |
| `0x07` | ClearPINCode | Удалить PIN пользователя |
| `0x08` | ClearAllPINCodes | Удалить все PIN |
| `0x09` | SetUserStatus | Включить/отключить пользователя |
| `0x0A` | GetUserStatus | Запросить состояние пользователя |

Server → client: LockDoorResponse (0x00), UnlockDoorResponse (0x01),
ToggleResponse (0x02), OperatingEventNotification (0x20),
ProgrammingEventNotification (0x21).

### Автоматическое запирание

Если `AutoRelockTime` не равен нулю, команды UnlockDoor, UnlockWithTimeout или Toggle в отпертое состояние запускают обратный отсчёт. Метод `tick()` (вызывайте раз в секунду) уменьшает таймер и по его истечении автоматически запирает замок:

```rust
use zigbee_zcl::clusters::door_lock::DoorLockCluster;

let mut lock = DoorLockCluster::new(0x00); // DeadBolt type
lock.set_lock_state(0x01); // Locked

// When UnlockDoor command arrives, the cluster:
// 1. Sets LockState = Unlocked
// 2. Reads AutoRelockTime attribute
// 3. Starts countdown in auto_relock_remaining

// In your 1-second timer:
lock.tick(); // When countdown reaches 0 → auto-locks
```

### Управление PIN-кодами

PIN-коды хранятся в таблице фиксированной ёмкости (8 записей `(user_id, PinEntry)`):

```rust
// SetPINCode payload: user_id(2) + status(1) + type(1) + pin_len(1) + pin[]
// The cluster stores: { status, user_type, pin: Vec<u8, 8> }

// PinEntry fields:
//   status: 0=available, 1=occupied_enabled, 3=occupied_disabled
//   user_type: 0=unrestricted, 1=year_day, 2=week_day, 3=master
```

---

## Window Covering (0x0102)

Управляет рулонными шторами, жалюзи, маркизами и другими оконными покрытиями.

### Атрибуты

| Атрибут | ID | Тип | Доступ | Описание |
|---------|----|-----|--------|----------|
| WindowCoveringType | `0x0000` | Enum8 | Read | Тип покрытия |
| ConfigStatus | `0x0007` | Bitmap8 | Read | Флаги конфигурации |
| CurrentPositionLiftPercentage | `0x0008` | U8 | Report | Положение подъёма (0–100 %) |
| CurrentPositionTiltPercentage | `0x0009` | U8 | Report | Угол наклона (0–100 %) |
| InstalledOpenLimitLift | `0x0010` | U16 | Read | Предел открытия |
| InstalledClosedLimitLift | `0x0011` | U16 | Read | Предел закрытия |
| InstalledOpenLimitTilt | `0x0012` | U16 | Read | Предел открытия по наклону |
| InstalledClosedLimitTilt | `0x0013` | U16 | Read | Предел закрытия по наклону |
| Mode | `0x0017` | Bitmap8 | R/W | Флаги режима работы |

### Типы покрытий

| Значение | Тип |
|----------|-----|
| `0x00` | Roller Shade (рулонная штора) |
| `0x02` | Roller Shade (exterior) (наружная рулонная штора) |
| `0x04` | Drapery (портьеры) |
| `0x05` | Awning (маркиза) |
| `0x06` | Shutter (ставни) |
| `0x07` | Tilt Blind (только наклон) |
| `0x08` | Tilt Blind (подъём + наклон) |
| `0x09` | Projector Screen (проекционный экран) |

### Команды

| ID | Команда |
|----|---------|
| `0x00` | UpOpen |
| `0x01` | DownClose |
| `0x02` | Stop |
| `0x04` | GoToLiftValue |
| `0x05` | GoToLiftPercentage |
| `0x07` | GoToTiltValue |
| `0x08` | GoToTiltPercentage |

UpOpen/DownClose сразу переводят процент подъёма в 0/100; Stop ничего не делает.
GoTo*Percentage отклоняет значения больше 100 с `InvalidValue`. Команды GoTo*Value
проверяются, но не применяются — абсолютные значения должно пересчитывать приложение.

```rust
use zigbee_zcl::clusters::window_covering::{WindowCoveringCluster, COVERING_ROLLERSHADE};

let covering = WindowCoveringCluster::new(COVERING_ROLLERSHADE);
let lift = covering.lift_percentage(); // drive the motor towards this
```

---

## IAS Zone (0x0500)

Основной кластер безопасности для датчиков вторжения и тревоги. Реализует конечный автомат регистрации зоны (enrollment) в CIE (Control and Indicating Equipment, приёмно-контрольное оборудование).

### Атрибуты

| Атрибут | ID | Тип | Доступ | Описание |
|---------|----|-----|--------|----------|
| ZoneState | `0x0000` | Enum8 | Read | NotEnrolled(0) / Enrolled(1) |
| ZoneType | `0x0001` | Enum16 | Read | Код типа датчика |
| ZoneStatus | `0x0002` | Bitmap16 | Read | Биты тревоги и вскрытия |
| IAS_CIE_Address | `0x0010` | IeeeAddr | R/W | IEEE-адрес CIE |
| ZoneID | `0x0011` | U8 | Read | Назначенный ID зоны |
| NumberOfZoneSensitivityLevelsSupported | `0x0012` | U8 | Read | Поддерживаемые уровни чувствительности |
| CurrentZoneSensitivityLevel | `0x0013` | U8 | R/W | Текущая чувствительность |

### Типы зон

| Значение | Тип |
|----------|-----|
| `0x0000` | Standard CIE |
| `0x000D` | Motion Sensor (датчик движения) |
| `0x0015` | Contact Switch (датчик открытия) |
| `0x0028` | Fire Sensor (пожарный датчик) |
| `0x002A` | Water Sensor (датчик протечки) |
| `0x002B` | CO Sensor (датчик CO) |
| `0x002C` | Personal Emergency (тревожная кнопка) |
| `0x002D` | Vibration / Movement Sensor (датчик вибрации/движения) |
| `0x010F` | Remote Control (пульт) |
| `0x0115` | Key Fob (брелок) |
| `0x021D` | Keypad (клавиатура) |
| `0x0225` | Standard Warning (стандартное устройство оповещения) |

### Биты состояния зоны

| Бит | Значение |
|-----|----------|
| 0 | Alarm1 (зависит от типа зоны) |
| 1 | Alarm2 (зависит от типа зоны) |
| 2 | Вскрытие (tamper) |
| 3 | Низкий заряд батареи |
| 4 | Контрольные отчёты (supervision) |
| 5 | Отчёты о восстановлении (restore) |
| 6 | Неисправность |
| 7 | Сбой сетевого питания (AC) |

### Процесс регистрации

```
Device                           CIE
  │                               │
  │  Write IAS_CIE_Address ◄──────┤
  │                               │
  ├──── Zone Enroll Request ─────►│
  │     (zone_type + mfr_code)    │
  │                               │
  │  Zone Enroll Response ◄───────┤
  │  (status=0x00, zone_id)       │
  │                               │
  │  [ZoneState → Enrolled]       │
  │                               │
  ├── Zone Status Change Notif ──►│
  │   (alarm bits + zone_id)      │
```

### Использование

```rust
use zigbee_zcl::clusters::ias_zone::*;

// Motion sensor
let mut zone = IasZoneCluster::new(ZONE_TYPE_MOTION_SENSOR);

// CIE writes its address during setup:
zone.set_cie_address(0x00124B0012345678);

// Build enrollment request to send to CIE:
let enroll_payload = zone.build_zone_enroll_request(0x1234); // mfr code

// After CIE responds with ZoneEnrollResponse(success, zone_id=5):
// handle_command_from() accepts it only if the source IEEE matches
// IAS_CIE_Address (else Failure), then sets ZoneState=Enrolled, ZoneID=5.
// A non-zero enroll status leaves the zone NotEnrolled (ZoneID=0xFF).

// When motion detected:
zone.set_zone_status(0x0001); // Alarm1
let notif = zone.build_zone_status_change_notification();
// Send as cluster-specific command 0x00 (server→client)

// Check enrollment:
if zone.is_enrolled() {
    // Device is enrolled and can send notifications
}
```

### Регистрация после перезапуска и смены CIE

ZCL r8 §8.2.2.2.3: зона сохраняет `IAS_CIE_Address`, `ZoneID` и `ZoneState`
при перезапуске, поэтому после отключения питания новая регистрация не нужна.
`IasZoneCluster::enrollment()` возвращает их вместе с конечной точкой CIE в
виде `IasZoneEnrollment`, а `restore_enrollment()` восстанавливает.
`zigbee_runtime::ias_zone_store::IasZonePersistence` хранит регистрации зон
узла (не больше `MAX_PERSISTED_IAS_ZONES`, двух) в одной записи
`SettingsStore`, привязанной к расширенному PAN ID и к конечной точке каждой
зоны:

- `restore(device, resumed, zones)` — один раз после старта стека:
  регистрации возвращаются только для сети, которую стек восстановил из
  журнала безопасности (`resumed`, прочитан до старта), и никогда после
  нового присоединения, даже к тому же расширенному PAN ID. Если узел
  загрузился в ожидающий secure rejoin (ключи восстановлены, но узел ещё
  не присоединён), сохранённая запись остаётся отложенной
  (`restore_pending()`): `sync` применяет её при первом присоединении к
  этой сети, до того не перезаписывает и отбрасывает, когда узел покидает
  сеть (Leave, сброс к заводским настройкам, другая сеть);
- `observe(device, event, zones)` — для каждого `StackEvent`: Write
  Attributes или Zone Enroll Response от CIE (по адресу IEEE) запоминает его
  исходную конечную точку, куда зона затем шлёт свои кадры (в
  `IAS_CIE_Address` конечной точки нет; зоопарк устройств до этого шлёт на
  точку 1);
- `sync(device, zones)` — из основного цикла: пишет запись только при
  изменении регистрации и забывает все регистрации, когда расширенный PAN ID
  уровня NWK очищен или заменён (Leave, сброс к заводским настройкам, другая
  сеть; rejoin его сохраняет).

Запись другого `IAS_CIE_Address` (CIE заменён) снимает регистрацию зоны
(`ZoneState` NotEnrolled, `ZoneID` 0xFF) и забывает конечную точку старого
CIE, так что зона регистрируется у нового CIE; повторная запись того же
адреса регистрацию сохраняет. Basic Reset to Factory Defaults её не трогает;
путь Leave — `forget_enrollment()`.

---

## IAS ACE (0x0501)

Ancillary Control Equipment — клавиатуры и тревожные кнопки. Кластер управляется
командами; единственный атрибут — синтетический `PanelStatus` из диапазона
производителя (`0xFF00`, Enum8, Read), который используется для внутреннего учёта
состояния панели.

| ID | Client → Server | ID | Server → Client |
|----|-----------------|----|-----------------|
| `0x00` | Arm | `0x00` | ArmResponse |
| `0x01` | Bypass | `0x01` | GetZoneIdMapResponse |
| `0x02` | Emergency | `0x02` | GetZoneInformationResponse |
| `0x03` | Fire | `0x03` | ZoneStatusChanged |
| `0x04` | Panic | `0x04` | PanelStatusChanged |
| `0x05` | GetZoneIdMap | `0x05` | GetPanelStatusResponse |
| `0x06` | GetZoneInformation | `0x06` | SetBypassedZoneList |
| `0x07` | GetPanelStatus | `0x07` | BypassResponse |
| `0x08` | GetBypassedZoneList | `0x08` | GetZoneStatusResponse |
| `0x09` | GetZoneStatus | | |

```rust
use zigbee_zcl::clusters::ias_ace::IasAceCluster;

let ace = IasAceCluster::new(); // PanelStatus = Disarmed
```

---

## IAS WD (0x0502)

Warning Device — сирены и стробоскопы.

| Атрибут | ID | Тип | Доступ | Описание |
|---------|----|-----|--------|----------|
| MaxDuration | `0x0000` | U16 | R/W | Максимальная длительность оповещения в секундах (по умолчанию 240) |

Команды (client → server): StartWarning (`0x00`, длительность ограничивается
MaxDuration) и Squawk (`0x01`). Кластер только запоминает `warning_mode` /
`warning_duration`; управлять сиреной и стробоскопом должно приложение.

```rust
use zigbee_zcl::clusters::ias_wd::*;

let mut wd = IasWdCluster::new();
wd.start_warning(WARNING_MODE_BURGLAR, true, SIREN_LEVEL_HIGH, 60);
wd.squawk(SQUAWK_MODE_SYSTEM_ARMED, false, SIREN_LEVEL_LOW);
```
