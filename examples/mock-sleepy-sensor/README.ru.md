[English](README.md) | **Русский**
<!-- source: README.md sha256:4eca66e69e8c -->

# Конечный mock спящего датчика

Хостовая демонстрация того же `sensor_sed_app::SensorApp`, что используют
встраиваемые продукты.

Пример собирает:

- `MockMac`;
- сохранённое состояние после ввода в сеть в `RamSecurityStateStore`;
- `DeviceProfile<TemperatureHumidityBattery>`;
- явные `SensorSedParts`;
- конечный `initialize()` и четыре вызова `step()`.

```rust,ignore
let mut app = SensorApp::new(
    node,
    &POLICY,
    SensorSedParts {
        wake: HostWake::default(),
        status: NoStatus,
        environment: DemoEnvironment::default(),
        battery: FixedBattery::new(...),
        ota: NoOta,
        actions: NoUserAction,
        supervisor: HostSupervisor,
        diagnostics: HostDiagnostics,
    },
)?;

app.initialize().await?;
for _ in 0..4 {
    app.step().await?;
}
```

Пример показывает, что общий жизненный цикл может работать под внешним
планировщиком без вызова бесконечной обёртки `run()`. Он также показывает,
что `NoStatus` принимает нулевые периоды мигания, а `NoOta` используется в
паре с явным профилем без OTA.

## Запуск

```bash
cd examples/mock-sleepy-sensor
cargo +nightly-2026-03-23 run --locked
```

Это поведение проверено на хосте; оно не доказывает работу радио или
режима низкого потребления на железе.
