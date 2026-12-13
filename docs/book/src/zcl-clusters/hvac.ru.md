[English](hvac.md) | **Русский**
<!-- source: hvac.md sha256:6fe9fee1559b -->

# Кластеры HVAC

Кластеры отопления, вентиляции и кондиционирования (HVAC) для устройств управления климатом.

---

## Thermostat (0x0201)

Полнофункциональный термостат с уставками нагрева и охлаждения, недельным расписанием и автоматическим переключением режимов. Все температуры задаются в единицах **0,01 °C**.

### Атрибуты

| Атрибут | ID | Тип | Доступ | Описание |
|---------|----|-----|--------|----------|
| LocalTemperature | `0x0000` | I16 | Report | Текущее показание датчика |
| OutdoorTemperature | `0x0001` | I16 | Read | Температура снаружи (необязательный) |
| Occupancy | `0x0002` | U8 | Read | Битовая маска присутствия |
| AbsMinHeatSetpointLimit | `0x0003` | I16 | Read | Абсолютный минимум уставки нагрева (700 = 7 °C) |
| AbsMaxHeatSetpointLimit | `0x0004` | I16 | Read | Абсолютный максимум уставки нагрева (3000 = 30 °C) |
| AbsMinCoolSetpointLimit | `0x0005` | I16 | Read | Абсолютный минимум уставки охлаждения (1600 = 16 °C) |
| AbsMaxCoolSetpointLimit | `0x0006` | I16 | Read | Абсолютный максимум уставки охлаждения (3200 = 32 °C) |
| OccupiedCoolingSetpoint | `0x0011` | I16 | R/W | Активная уставка охлаждения (2600 = 26 °C) |
| OccupiedHeatingSetpoint | `0x0012` | I16 | R/W | Активная уставка нагрева (2000 = 20 °C) |
| MinHeatSetpointLimit | `0x0015` | I16 | R/W | Настраиваемый минимум уставки нагрева |
| MaxHeatSetpointLimit | `0x0016` | I16 | R/W | Настраиваемый максимум уставки нагрева |
| MinCoolSetpointLimit | `0x0017` | I16 | R/W | Настраиваемый минимум уставки охлаждения |
| MaxCoolSetpointLimit | `0x0018` | I16 | R/W | Настраиваемый максимум уставки охлаждения |
| ControlSequenceOfOperation | `0x001B` | Enum8 | R/W | 0x04 = охлаждение и нагрев |
| SystemMode | `0x001C` | Enum8 | R/W | Текущий режим работы |
| ThermostatRunningMode | `0x001E` | Enum8 | Read | Вычисленный рабочий режим |

### Режимы системы

| Значение | Режим | Описание |
|----------|-------|----------|
| `0x00` | Off | Система выключена |
| `0x01` | Auto | Автоматическое переключение нагрева/охлаждения |
| `0x03` | Cool | Только охлаждение |
| `0x04` | Heat | Только нагрев |
| `0x05` | Emergency Heat | Аварийный/вспомогательный нагрев |
| `0x07` | Fan Only | Только вентилятор, без нагрева и охлаждения |

### Команды

| ID | Направление | Команда |
|----|-------------|---------|
| `0x00` | Client→Server | SetpointRaiseLower |
| `0x01` | Client→Server | SetWeeklySchedule |
| `0x02` | Client→Server | GetWeeklySchedule |
| `0x03` | Client→Server | ClearWeeklySchedule |
| `0x00` | Server→Client | GetWeeklyScheduleResponse |

### Использование

```rust
use zigbee_zcl::clusters::thermostat::ThermostatCluster;

let mut therm = ThermostatCluster::new();

// Update temperature from sensor (22.50°C):
therm.set_local_temperature(2250);

// In the periodic callback — advance schedule and compute running mode:
// day_of_week: bitmask (bit 0 = Sunday .. bit 6 = Saturday)
// minutes_since_midnight: current time of day
therm.tick(0b0000010, 480); // Monday, 08:00

// SystemMode and setpoints can be written remotely via Write Attributes
// RunningMode is computed automatically by tick():
//   - Auto mode: heats if temp < heat SP, cools if temp > cool SP
//   - Heat / Emergency Heat mode: heats if temp < heat SP
//   - Cool mode: cools if temp > cool SP
//   - Off / Fan Only: running mode Off
```

### Недельное расписание

Термостат хранит до 16 записей `WeeklyScheduleEntry` (по одной на пару «дни недели + режим»; новая команда SetWeeklySchedule для той же пары заменяет запись). Каждая запись содержит до 10 переходов `ScheduleTransition`:

```rust
// A coordinator sends SetWeeklySchedule (0x01):
//   num_transitions: 3
//   days_of_week: 0b0111110 (Monday–Friday)
//   mode: 0x01 (heat only)
//   transitions:
//     06:00 → heat SP = 21.00°C
//     09:00 → heat SP = 18.00°C  (away)
//     17:00 → heat SP = 21.00°C  (home)

// tick() finds the latest passed transition and applies its setpoints
```

---

## Fan Control (0x0202)

Простое управление скоростью вентилятора через перечисление режимов.

### Атрибуты

| Атрибут | ID | Тип | Доступ | Описание |
|---------|----|-----|--------|----------|
| FanMode | `0x0000` | Enum8 | R/W | Текущий режим вентилятора |
| FanModeSequence | `0x0001` | Enum8 | R/W | Доступная последовательность режимов |

### Режимы вентилятора

| Значение | Режим |
|----------|-------|
| `0x00` | Off |
| `0x01` | Low |
| `0x02` | Medium |
| `0x03` | High |
| `0x04` | On |
| `0x05` | Auto |
| `0x06` | Smart |

### Последовательности режимов вентилятора

| Значение | Последовательность |
|----------|--------------------|
| `0x00` | Low/Med/High |
| `0x01` | Low/High |
| `0x02` | Low/Med/High/Auto |
| `0x03` | Low/High/Auto |
| `0x04` | On/Auto |

Собственных команд нет — режим вентилятора задаётся через Write Attributes.

```rust
use zigbee_zcl::clusters::fan_control::FanControlCluster;

let mut fan = FanControlCluster::new();
assert_eq!(fan.fan_mode(), 0x05); // Auto by default
fan.set_fan_mode(0x03); // High
```

---

## Thermostat User Interface Configuration (0x0204)

Определяет поведение локального интерфейса термостата.

### Атрибуты

| Атрибут | ID | Тип | Доступ | Описание |
|---------|----|-----|--------|----------|
| TemperatureDisplayMode | `0x0000` | Enum8 | R/W | 0 = Цельсий, 1 = Фаренгейт |
| KeypadLockout | `0x0001` | Enum8 | R/W | 0 = без блокировки, 1–5 = уровни блокировки |
| ScheduleProgrammingVisibility | `0x0002` | Enum8 | R/W | 0 = включено, 1 = выключено |

```rust
use zigbee_zcl::clusters::thermostat_ui::ThermostatUiCluster;

let mut ui = ThermostatUiCluster::new();
ui.set_display_mode(0x01); // Fahrenheit
ui.set_keypad_lockout(0x01); // Level 1 lockout
```

---

## Собираем вместе: умный термостат

```rust
use zigbee_zcl::clusters::thermostat::ThermostatCluster;
use zigbee_zcl::clusters::fan_control::FanControlCluster;
use zigbee_zcl::clusters::thermostat_ui::ThermostatUiCluster;
use zigbee_zcl::clusters::temperature::TemperatureCluster;

let mut therm = ThermostatCluster::new();
let mut fan = FanControlCluster::new();
let mut ui = ThermostatUiCluster::new();
let mut temp_sensor = TemperatureCluster::new(-1000, 5000);

// Periodic callback (every minute):
let reading = read_temperature_sensor(); // 0.01°C units
temp_sensor.set_temperature(reading);
therm.set_local_temperature(reading);
therm.tick(get_day_of_week(), get_minutes_since_midnight());

// The thermostat running mode drives the HVAC relays
```
