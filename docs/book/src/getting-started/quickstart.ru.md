[English](quickstart.md) | **Русский**
<!-- source: quickstart.md sha256:4dc3d3799ed8 -->

# Быстрый старт

Начните с примера для хоста. Он использует тот же конечный прикладной
фронтенд, но не требует радиоплаты.

## Требования

```bash
rustup toolchain install nightly-2026-03-23
git clone https://github.com/faronov/zigbee-rs.git
cd zigbee-rs
```

Основной тулчейн зафиксирован. Не подставляйте плавающий nightly, если
сравниваете размер кода или поведение на встраиваемой цели.

## Запуск приложения спящего датчика

```bash
cd examples/mock-sleepy-sensor
cargo +nightly-2026-03-23 run --locked
```

Пример создаёт `ZigbeeNode`, явные `SensorSedParts` и `SensorApp`. Он один раз
вызывает `initialize()` и четыре раза `step()`, поэтому процесс завершается
сам и подходит для тестов и отладчиков.

Композиция имеет ту же форму, что и в аппаратных продуктах:

```rust,ignore
let mut app = SensorApp::new(
    node,
    &POLICY,
    SensorSedParts {
        wake: HostWake::default(),
        status: NoStatus,
        environment: DemoEnvironment::default(),
        battery,
        ota: NoOta,
        actions: NoUserAction,
        supervisor: HostSupervisor,
        diagnostics: HostDiagnostics,
    },
)?;

app.initialize().await?;
for _ in 1..=4 {
    app.step().await?;
}
```

`run()` — невозвращающая обёртка, которую использует большинство корней
прошивок.

## Запуск типизированных примеров роутера

```bash
cd ../mock-light
cargo +nightly-2026-03-23 run --locked

cd ../mock-coordinator
cargo +nightly-2026-03-23 run --locked
```

`mock-light` использует `RelayRouterApp + NoChildren`. `mock-coordinator`
использует `TrustCenterCoordinatorApp + PersistentChildren`: он создаёт PAN,
сохраняет его и доказывает, что следующая инициализация перезапускает тот же
PAN, а не создаёт его заново.

## Запуск основных тестов

```bash
cd ../..
cargo +nightly-2026-03-23 test --workspace --locked
cargo +nightly-2026-03-23 test -p sensor-sed-app --features ota --locked
cargo +nightly-2026-03-23 test -p zigbee-runtime --features router --locked
```

## Сборка аппаратной прошивки

Аппаратные крейты не входят в корневой workspace. Собирайте их из их
собственного каталога и зафиксированным тулчейном для конкретной цели:

```bash
cd examples/nrf52840-sensor
cargo +nightly-2026-03-23 build --release --locked
```

ESP32 и PHY6222 используют `nightly-2026-08-01`. Telink использует
`tc32-1.98.1-20261003-31a272`. Перед прошивкой прочитайте
[руководства по платформам](../platform-guides/nrf.ru.md) и
[`BUILD.md`](https://github.com/faronov/zigbee-rs/blob/master/BUILD.md).

Успешная сборка — это не заявка на поддержку железа. Прочитайте раздел о
проверке в руководстве по вашей цели и сохраните области загрузчика, журнала
безопасности, заводской идентификации и OTA.
