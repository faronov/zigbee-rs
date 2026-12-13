[English](README.md) | **Русский**
<!-- source: README.md sha256:ac78c01e74ed -->

# Mock sensor: псевдоним для совместимости

`mock-sensor` теперь делегирует работу конечной демонстрации
[`mock-sleepy-sensor`](../mock-sleepy-sensor/). Собственной реализации
сканирования, ассоциации и приложения в нём больше нет.

```bash
cd examples/mock-sensor
cargo +nightly-2026-03-23 run --locked
```

Новую работу над хостовыми датчиками ведите в `mock-sleepy-sensor` с явными
`SensorSedParts`.
