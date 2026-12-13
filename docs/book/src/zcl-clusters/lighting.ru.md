[English](lighting.md) | **Русский**
<!-- source: lighting.md sha256:1733c27a6c27 -->

# Кластеры освещения

Кластеры освещения управляют цветом и настройками балласта умных светильников.

---

## Color Control (0x0300)

Самый сложный кластер в zigbee-rs. Поддерживает три цветовые модели (Hue/Saturation, CIE XY и цветовую температуру), а также расширенный оттенок (enhanced hue) и цветовой цикл (color loop). Все цветовые переходы ведёт встроенный `TransitionManager`.

### Атрибуты

| Атрибут | ID | Тип | Доступ | Описание |
|---------|----|-----|--------|----------|
| CurrentHue | `0x0000` | U8 | Report | Оттенок (0–254) |
| CurrentSaturation | `0x0001` | U8 | Report | Насыщенность (0–254) |
| RemainingTime | `0x0002` | U16 | Read | Оставшееся время перехода (в 1/10 с) |
| CurrentX | `0x0003` | U16 | Report | Цветность CIE x (0–65279) |
| CurrentY | `0x0004` | U16 | Report | Цветность CIE y (0–65279) |
| ColorTemperatureMireds | `0x0007` | U16 | Report | Цветовая температура в майредах |
| ColorMode | `0x0008` | Enum8 | Read | Активный режим (0 = Hue/Sat, 1 = XY, 2 = температура) |
| Options | `0x000F` | Bitmap8 | R/W | Флаги обработки |
| EnhancedCurrentHue | `0x4000` | U16 | Read | 16-битный расширенный оттенок |
| EnhancedColorMode | `0x4001` | Enum8 | Read | Индикатор расширенного режима |
| ColorLoopActive | `0x4002` | U8 | Read | Цветовой цикл запущен (0/1) |
| ColorLoopDirection | `0x4003` | U8 | Read | Направление цикла (0 = уменьшение, 1 = увеличение) |
| ColorLoopTime | `0x4004` | U16 | Read | Период цикла в секундах |
| ColorCapabilities | `0x400A` | Bitmap16 | Read | Битовая маска поддерживаемых возможностей |
| ColorTempPhysicalMinMireds | `0x400B` | U16 | Read | Минимум в майредах (например, 153 = 6500K) |
| ColorTempPhysicalMaxMireds | `0x400C` | U16 | Read | Максимум в майредах (например, 500 = 2000K) |

### Цветовые режимы

```rust
pub const COLOR_MODE_HUE_SAT: u8 = 0x00;
pub const COLOR_MODE_XY: u8 = 0x01;
pub const COLOR_MODE_TEMPERATURE: u8 = 0x02;
```

### Команды

| ID | Команда | Описание |
|----|---------|----------|
| `0x00` | MoveToHue | Переход к заданному оттенку |
| `0x01` | MoveHue | Непрерывное изменение оттенка |
| `0x02` | StepHue | Изменение оттенка на шаг |
| `0x03` | MoveToSaturation | Переход к заданной насыщенности |
| `0x04` | MoveSaturation | Непрерывное изменение насыщенности |
| `0x05` | StepSaturation | Изменение насыщенности на шаг |
| `0x06` | MoveToHueAndSaturation | Переход по обоим параметрам |
| `0x07` | MoveToColor | Переход к цвету XY |
| `0x08` | MoveColor | Непрерывное изменение XY |
| `0x09` | StepColor | Изменение XY на шаг |
| `0x0A` | MoveToColorTemperature | Переход к цветовой температуре |
| `0x40` | EnhancedMoveToHue | Переход к 16-битному оттенку |
| `0x41` | EnhancedMoveHue | Непрерывное изменение 16-битного оттенка |
| `0x42` | EnhancedStepHue | Шаг 16-битного оттенка |
| `0x43` | EnhancedMoveToHueAndSaturation | 16-битный оттенок + насыщенность |
| `0x44` | ColorLoopSet | Запуск/остановка цветового цикла |
| `0x47` | StopMoveStep | Остановка всех переходов |
| `0x4B` | MoveColorTemperature | Непрерывное изменение температуры |
| `0x4C` | StepColorTemperature | Шаг цветовой температуры |

### Использование

```rust
use zigbee_zcl::clusters::color_control::ColorControlCluster;

let mut color = ColorControlCluster::new();
// Default: XY mode, color temp 250 mireds (~4000K), ColorCapabilities 0x001F (all)

// In your timer callback (call every 100ms):
color.tick(1); // advance transitions by 1 decisecond

// Read current state for LED driver:
let hue = color.attributes().get(AttributeId(0x0000)); // CurrentHue
let sat = color.attributes().get(AttributeId(0x0001)); // CurrentSaturation
let temp = color.attributes().get(AttributeId(0x0007)); // ColorTemperature
```

### Механизм переходов

Color Control использует `TransitionManager<4>`, который поддерживает 4 одновременных перехода (оттенок, насыщенность, X, Y или цветовая температура). Когда приходит команда вроде `MoveToColor`:

1. Кластер вычисляет начальное значение, целевое значение и время перехода.
2. Запускает `Transition` в `TransitionManager`.
3. Каждый вызов `tick()` линейно интерполирует текущее значение.
4. Хранилище атрибутов обновляется интерполированным значением.
5. Атрибут `RemainingTime` показывает оставшееся время.

### Цветовой цикл

Механизм цветового цикла (команда `ColorLoopSet`, 0x44) непрерывно прокручивает оттенок:

- **Active**: атрибут ColorLoopActive (0 = выключен, 1 = работает);
- **Direction**: 0 = уменьшение оттенка, 1 = увеличение оттенка;
- **Time**: период полного цикла в секундах;
- `tick()` сдвигает оттенок с учётом прошедшего времени и параметров цикла.

---

## Ballast Configuration (0x0301)

Атрибуты настройки балластов для люминесцентных ламп.

| Атрибут | ID | Тип | Доступ | Описание |
|---------|----|-----|--------|----------|
| PhysicalMinLevel | `0x0000` | U8 | Read | Минимальный световой поток |
| PhysicalMaxLevel | `0x0001` | U8 | Read | Максимальный световой поток |
| BallastStatus | `0x0002` | U8 | Read | Флаги состояния |
| MinLevel | `0x0010` | U8 | R/W | Настроенный минимум |
| MaxLevel | `0x0011` | U8 | R/W | Настроенный максимум |
| PowerOnLevel | `0x0012` | U8 | R/W | Уровень при включении питания |
| PowerOnFadeTime | `0x0013` | U16 | R/W | Время плавного разгорания при включении |
| IntrinsicBallastFactor | `0x0014` | U8 | R/W | Коэффициент балласта |
| BallastFactorAdjustment | `0x0015` | U8 | R/W | Поправка коэффициента |
| LampQuantity | `0x0020` | U8 | Read | Количество ламп |
| LampRatedHours | `0x0032` | U24 | R/W | Номинальный срок службы лампы |
| LampBurnHours | `0x0033` | U24 | R/W | Накопленное время работы |
| LampAlarmMode | `0x0034` | U8 | R/W | Биты включения тревог |
| LampBurnHoursTripPoint | `0x0035` | U24 | R/W | Порог тревоги по времени работы |

Для `LampType` (0x0030) и `LampManufacturer` (0x0031) есть константы ID, но в
хранилище атрибутов они не зарегистрированы.

Собственных команд нет — настройка выполняется через Write Attributes.

```rust
use zigbee_zcl::clusters::ballast_config::BallastConfigCluster;

let mut ballast = BallastConfigCluster::new();
ballast.set_lamp_burn_hours(1200); // masked to 24 bits
```

---

## Собираем вместе: диммируемый цветной светильник

Типичный цветной светильник использует вместе On/Off, Level Control и Color Control:

```rust
use zigbee_zcl::clusters::on_off::OnOffCluster;
use zigbee_zcl::clusters::level_control::LevelControlCluster;
use zigbee_zcl::clusters::color_control::ColorControlCluster;

let mut on_off = OnOffCluster::new();
let mut level = LevelControlCluster::new();
let mut color = ColorControlCluster::new();

// In the 100ms timer:
on_off.tick();
level.tick(1);
color.tick(1);

// Drive the LED:
if on_off.is_on() {
    let brightness = level.current_level();
    // Read color temp from attribute store
    // Apply to LED driver
}
```
