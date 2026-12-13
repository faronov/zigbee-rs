[English](README.md) | **Русский**
<!-- source: README.md sha256:e3967fcbe75b -->

# Конечный mock-координатор

Хостовая демонстрация типизированного `router_app::TrustCenterCoordinatorApp`.

Первый экземпляр приложения создаёт PAN и сохраняет состояние координатора.
Второй экземпляр использует то же хранилище безопасности и показывает, что
`initialize()` перезапускает тот же PAN без повторного создания сети и без
ассоциации. Оба выполняют конечное число вызовов `step()`.

```rust,ignore
let mut app = TrustCenterCoordinatorApp::new(
    node,
    PersistentChildren::new(RamChildTableStore::new()),
    RamTrustCenterDeviceStore::new(),
    &POLICY,
    RouterParts::new(NoStatus, NoSupervisor, NoDiagnostics),
)?;
```

Создание сети и перезапуск сохранённого PAN доступны только фронтендам
координатора. `TrustCenterCoordinatorApp` дополнительно владеет постоянной
базой ключей отдельных устройств и сам выполняет аутентифицированные команды
Trust Center (центра доверия). `RelayRouterApp` и `ParentRouterApp` вместо
этого выбирают steering (поиск сети).

## Запуск

```bash
cd examples/mock-coordinator
cargo +nightly-2026-03-23 run --locked
```

Пример подтверждает поведение жизненного цикла на хосте, а не работу
серийного координатора на железе.
