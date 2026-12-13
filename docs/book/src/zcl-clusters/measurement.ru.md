[English](measurement.md) | **Русский**
<!-- source: measurement.md sha256:5e31a57bb6a0 -->

# Кластеры измерений и датчиков

Кластеры измерений — это **серверные кластеры только для чтения**, которые используют датчики. Они устроены по общему шаблону: атрибут `MeasuredValue` (с отчётами) и границы `MinMeasuredValue` и `MaxMeasuredValue`. Приложение обновляет измеренное значение через метод-сеттер, а чтение атрибутов и отчёты обрабатывает runtime.

Ни один из этих кластеров не определяет собственных команд — `handle_command()` всегда возвращает `UnsupClusterCommand`.

---

## Temperature Measurement (0x0402)

Значения в единицах **0,01 °C** (например, 2250 = 22,50 °C).

| Атрибут | ID | Тип | Доступ | Описание |
|---------|----|-----|--------|----------|
| MeasuredValue | `0x0000` | I16 | Report | Текущая температура × 100 |
| MinMeasuredValue | `0x0001` | I16 | Read | Минимальное измеримое значение |
| MaxMeasuredValue | `0x0002` | I16 | Read | Максимальное измеримое значение |
| Tolerance | `0x0003` | U16 | Read | Погрешность измерения |

```rust
use zigbee_zcl::clusters::temperature::TemperatureCluster;

let mut temp = TemperatureCluster::new(-4000, 8500); // -40°C to 85°C
temp.set_temperature(2250); // 22.50°C
```

---

## Relative Humidity (0x0405)

Значения в единицах **0,01 % RH** (например, 5000 = 50,00 % RH).

| Атрибут | ID | Тип | Доступ | Описание |
|---------|----|-----|--------|----------|
| MeasuredValue | `0x0000` | U16 | Report | Текущая влажность × 100 |
| MinMeasuredValue | `0x0001` | U16 | Read | Минимальное измеримое значение |
| MaxMeasuredValue | `0x0002` | U16 | Read | Максимальное измеримое значение |
| Tolerance | `0x0003` | U16 | Read | Погрешность измерения |

```rust
use zigbee_zcl::clusters::humidity::HumidityCluster;

let mut hum = HumidityCluster::new(0, 10000); // 0–100%
hum.set_humidity(5000); // 50.00% RH
```

---

## Pressure Measurement (0x0403)

Значения в единицах **0,1 кПа** (= 1 гПа), например 1013 = 1013 гПа. Масштабированные атрибуты нужны для повышенной точности, но `set_pressure()` обновляет только `MeasuredValue`. Если вы используете `ScaledValue` (по умолчанию 0, `Scale` = 0), приложение должно записывать его само через `attributes_mut().set_raw()`.

| Атрибут | ID | Тип | Доступ | Описание |
|---------|----|-----|--------|----------|
| MeasuredValue | `0x0000` | I16 | Report | Давление в единицах 0,1 кПа |
| MinMeasuredValue | `0x0001` | I16 | Read | Минимальное измеримое значение |
| MaxMeasuredValue | `0x0002` | I16 | Read | Максимальное измеримое значение |
| Tolerance | `0x0003` | U16 | Read | Погрешность измерения |
| ScaledValue | `0x0010` | I16 | Report | Давление с повышенной точностью |
| MinScaledValue | `0x0011` | I16 | Read | Минимальное масштабированное значение |
| MaxScaledValue | `0x0012` | I16 | Read | Максимальное масштабированное значение |
| ScaledTolerance | `0x0013` | U16 | Read | Погрешность масштабированного значения |
| Scale | `0x0014` | I8 | Read | Множитель 10^Scale |

```rust
use zigbee_zcl::clusters::pressure::PressureCluster;

let mut press = PressureCluster::new(300, 1100); // 300–1100 hPa
press.set_pressure(1013); // 1013 hPa
```

---

## Illuminance Measurement (0x0400)

Измеряет уровень окружающего освещения.

| Атрибут | ID | Тип | Доступ |
|---------|----|-----|--------|
| MeasuredValue | `0x0000` | U16 | Report |
| MinMeasuredValue | `0x0001` | U16 | Read |
| MaxMeasuredValue | `0x0002` | U16 | Read |
| Tolerance | `0x0003` | U16 | Read |
| LightSensorType | `0x0004` | Enum8 | Read |

Значения вычисляются по логарифмической формуле: `MeasuredValue = 10,000 × log10(lux) + 1`.
`measured_value_from_centi_lux()` выполняет это преобразование в целочисленной арифметике
(0 лк → `MEASURED_VALUE_TOO_LOW`, результат ограничивается `MEASURED_VALUE_MAX` = 0xFFFE).

```rust
use zigbee_zcl::clusters::illuminance::{IlluminanceCluster, measured_value_from_centi_lux};

let mut lux = IlluminanceCluster::new(1, 0xFFFE);
lux.set_illuminance(measured_value_from_centi_lux(12_345)); // 123.45 lx
```

---

## Flow Measurement (0x0404)

Измеряет расход в единицах **0,1 м³/ч**.

| Атрибут | ID | Тип | Доступ |
|---------|----|-----|--------|
| MeasuredValue | `0x0000` | U16 | Report |
| MinMeasuredValue | `0x0001` | U16 | Read |
| MaxMeasuredValue | `0x0002` | U16 | Read |
| Tolerance | `0x0003` | U16 | Read |

```rust
use zigbee_zcl::clusters::flow_measurement::FlowMeasurementCluster;

let mut flow = FlowMeasurementCluster::new(0, 1000); // min, max
flow.set_flow(125); // 12.5 m³/h
```

---

## Occupancy Sensing (0x0406)

Двоичное обнаружение присутствия с настраиваемым типом датчика.

| Атрибут | ID | Тип | Доступ | Описание |
|---------|----|-----|--------|----------|
| Occupancy | `0x0000` | Bitmap8 | Report | Бит 0 = присутствие обнаружено |
| OccupancySensorType | `0x0001` | Enum8 | Read | 0 = PIR, 1 = ультразвуковой, 2 = PIR + ультразвук, 3 = физический контакт |
| OccupancySensorTypeBitmap | `0x0002` | Bitmap8 | Read | Имеющиеся типы датчиков |
| PIROccupiedToUnoccupiedDelay | `0x0010` | U16 | R/W | Секунды |
| PIRUnoccupiedToOccupiedDelay | `0x0011` | U16 | R/W | Секунды |
| PIRUnoccupiedToOccupiedThreshold | `0x0012` | U8 | R/W | Количество событий движения |
| UltrasonicOccupiedToUnoccupiedDelay | `0x0020` | U16 | R/W | Секунды |
| UltrasonicUnoccupiedToOccupiedDelay | `0x0021` | U16 | R/W | Секунды |

```rust
use zigbee_zcl::clusters::occupancy::{OccupancyCluster, SENSOR_TYPE_PIR};

let mut occ = OccupancyCluster::new(SENSOR_TYPE_PIR);
occ.set_occupied(true);
```

---

## Electrical Measurement (0x0B04)

Электрические измерения в реальном времени (напряжение, ток, мощность, коэффициент мощности).

| Атрибут | ID | Тип | Доступ |
|---------|----|-----|--------|
| MeasurementType | `0x0000` | U32 | Read |
| DcVoltage / DcCurrent / DcPower | `0x0100` / `0x0103` / `0x0106` | I16 | Read |
| AcFrequency | `0x0300` | U16 | Read |
| RmsVoltage | `0x0505` | U16 | Report |
| RmsCurrent | `0x0508` | U16 | Report |
| ActivePower | `0x050B` | I16 | Report |
| ReactivePower | `0x050E` | I16 | Read |
| ApparentPower | `0x050F` | U16 | Read |
| PowerFactor | `0x0510` | I8 | Read |
| Множители и делители AcVoltage/Current/Power | `0x0600`–`0x0605` | U16 | Read |

```rust
use zigbee_zcl::clusters::electrical::{AcScaling, ElectricalMeasurementCluster};

let mut em = ElectricalMeasurementCluster::new();
em.set_ac_scaling(AcScaling::default())?; // divisors must be non-zero
em.set_measurements(2301, 450, 100); // RMS voltage, RMS current, active power
```

---

## PM2.5 Measurement (0x042A)

Концентрация твёрдых частиц PM2.5 в мкг/м³. Требует feature `float32`
(включена по умолчанию).

| Атрибут | ID | Тип | Доступ |
|---------|----|-----|--------|
| MeasuredValue | `0x0000` | Float32 | Report |
| MinMeasuredValue | `0x0001` | Float32 | Read |
| MaxMeasuredValue | `0x0002` | Float32 | Read |
| Tolerance | `0x0003` | Float32 | Read |

```rust
use zigbee_zcl::clusters::pm25::Pm25Cluster;

let mut pm = Pm25Cluster::new();
pm.set_pm25(12.5); // µg/m³
```

---

## Carbon Dioxide (0x040D)

Концентрация CO₂. Как и во всех кластерах измерения концентрации ZCL, атрибут
хранит долю (ppm × 10⁻⁶); преобразование выполняет `set_co2_ppm()`.
Требует feature `float32` (включена по умолчанию).

| Атрибут | ID | Тип | Доступ |
|---------|----|-----|--------|
| MeasuredValue | `0x0000` | Float32 | Report |
| MinMeasuredValue | `0x0001` | Float32 | Read |
| MaxMeasuredValue | `0x0002` | Float32 | Read |
| Tolerance | `0x0003` | Float32 | Read |

```rust
use zigbee_zcl::clusters::carbon_dioxide::CarbonDioxideCluster;

let mut co2 = CarbonDioxideCluster::new();
co2.set_co2_ppm(415.0);
```

---

## Soil Moisture (0x0408)

Влажность почвы в единицах **0,01 %**.

| Атрибут | ID | Тип | Доступ |
|---------|----|-----|--------|
| MeasuredValue | `0x0000` | U16 | Report |
| MinMeasuredValue | `0x0001` | U16 | Read |
| MaxMeasuredValue | `0x0002` | U16 | Read |
| Tolerance | `0x0003` | U16 | Read |

```rust
use zigbee_zcl::clusters::soil_moisture::SoilMoistureCluster;

let mut soil = SoilMoistureCluster::new();
soil.set_moisture(4250); // 42.50 %
```

---

## Общий шаблон для датчиков

Все кластеры измерений используются одинаково:

```rust
// 1. Declare the server cluster on an endpoint via the builder
let mut device = ZigbeeDevice::builder(mac)
    .endpoint(1, 0x0104, DeviceId::TEMPERATURE_SENSOR, |ep| {
        ep.cluster_server(ClusterId::TEMPERATURE)
    })
    .build();

// 2. Create the cluster instance with min/max bounds
let mut sensor = TemperatureCluster::new(-4000, 8500);

// 3. In your sensor read callback, update the value:
sensor.set_temperature(read_adc_temperature());

// 4. Pass the instance to the runtime on every process/tick call
let mut clusters = [ClusterRef { endpoint: 1, cluster: &mut sensor }];
device.tick(elapsed_secs, &mut clusters).await;

// 5. The runtime handles:
//    - Read Attributes responses
//    - Attribute reporting (when configured)
//    - Discover Attributes responses
```

### Пример настройки отчётов

Обычно координатор настраивает кластеры измерений на отчёты по изменению:

```
Configure Reporting for TemperatureMeasurement (0x0402):
  Attribute: MeasuredValue (0x0000)
  Type: I16
  Min Interval: 30 seconds
  Max Interval: 300 seconds
  Reportable Change: 50 (= 0.50°C)
```

`ReportingEngine` отслеживает последнее отправленное значение и отправляет новый отчёт, когда:
- значение изменилось больше чем на 0,50 °C **и** прошло не меньше 30 с, **или**
- прошло 300 с, независимо от изменений.
