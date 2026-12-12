[English](smart-energy.md) | **Русский**
<!-- source: smart-energy.md sha256:58297f7bef3c -->

# Кластеры Smart Energy

Кластеры Smart Energy обеспечивают учёт потребления электроэнергии, газа и воды.

---

## Simple Metering (0x0702)

Отслеживает накопленное потребление энергии и мгновенную нагрузку. Это кластер **только для чтения и отчётов**, без собственных команд: все данные публикуются через чтение атрибутов и отчёты.

### Атрибуты

| Атрибут | ID | Тип | Доступ | Описание |
|---------|----|-----|--------|----------|
| CurrentSummationDelivered | `0x0000` | U48 | Report | Всего энергии, поставленной на объект |
| CurrentSummationReceived | `0x0001` | U48 | Report | Всего энергии, отданной в сеть (солнечные панели и т. п.) |
| UnitOfMeasure | `0x0300` | Enum8 | Read | Единица измерения |
| Multiplier | `0x0301` | U24 | Read | Множитель значения |
| Divisor | `0x0302` | U24 | Read | Делитель значения |
| SummationFormatting | `0x0303` | Bitmap8 | Read | Формат отображения |
| DemandFormatting | `0x0304` | Bitmap8 | Read | Формат отображения нагрузки |
| MeteringDeviceType | `0x0308` | Bitmap8 | Read | Тип устройства |
| InstantaneousDemand | `0x0400` | I32 | Report | Текущая потребляемая мощность (со знаком) |
| PowerFactor | `0x0510` | I8 | Read | Коэффициент мощности (от -100 до +100) |

### Значения единиц измерения

| Значение | Единица | Описание |
|----------|---------|----------|
| `0x00` | kWh | Киловатт-часы |
| `0x01` | m³ | Кубические метры |
| `0x02` | ft³ | Кубические футы |
| `0x03` | CCF | Сотни кубических футов |
| `0x04` | US gal | Американские галлоны |
| `0x05` | IMP gal | Британские галлоны |
| `0x06` | BTU | Британские тепловые единицы |
| `0x07` | L | Литры |
| `0x08` | kPa | Килопаскали (давление газа) |

### Типы счётчиков

| Значение | Тип |
|----------|-----|
| `0x00` | Счётчик электроэнергии |
| `0x01` | Счётчик газа |
| `0x02` | Счётчик воды |

### Пересчёт значений

Чтобы перевести «сырые» значения атрибутов в физические единицы:

```
Actual Value = RawValue × Multiplier ÷ Divisor
```

Например, при `Multiplier=1` и `Divisor=1000`:
- `CurrentSummationDelivered = 123456` → 123,456 кВт·ч
- `InstantaneousDemand = 1500` → 1,500 кВт

### Использование

```rust
use zigbee_zcl::clusters::metering::*;

// Electric meter: kWh, multiplier=1, divisor=1000
let mut meter = MeteringCluster::new(UNIT_KWH, 1, 1000);

// In your metering ISR / periodic callback:
meter.add_energy_delivered(100);  // Add 100 Wh
meter.set_instantaneous_demand(1500); // 1.5 kW draw

// Read cumulative total:
let total_wh = meter.get_total_delivered(); // returns u64

// After reboot, restore the counter persisted by the application:
meter.set_total_delivered(saved_wh);
```

Счётчик суммы насыщается на 48-битном максимуме; `handle_command()`
возвращает `UnsupClusterCommand`. У `CurrentSummationReceived` и `PowerFactor`
нет сеттеров, их нужно записывать через `attributes_mut().set_raw()`.

### Пример настройки отчётов

Типичный монитор энергии отправляет отчёты так:
- **InstantaneousDemand**: каждые 10 с или при изменении на 100 Вт;
- **CurrentSummationDelivered**: каждые 5 мин или при изменении на 100 Вт·ч.

```
Configure Reporting for Metering (0x0702):
  Attribute: InstantaneousDemand (0x0400), Type: I32
    Min: 10s, Max: 60s, Change: 100
  Attribute: CurrentSummationDelivered (0x0000), Type: U48
    Min: 60s, Max: 300s, Change: 100
```

---

## Electrical Measurement (0x0B04)

Формально Electrical Measurement относится к кластерам «измерений и датчиков» (`zigbee_zcl::clusters::electrical::ElectricalMeasurementCluster`), но он тесно связан с учётом Smart Energy. Кластер предоставляет электрические параметры в реальном времени, в том числе:

- **RMS Voltage** (0x0505)
- **RMS Current** (0x0508)
- **Active Power** (0x050B)
- **Power Factor** (0x0510)

Подробнее — в главе [Кластеры измерений и датчиков](./measurement.ru.md).
