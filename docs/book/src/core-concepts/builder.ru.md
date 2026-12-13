[English](builder.md) | **Русский**
<!-- source: builder.md sha256:00f22e6f3ee5 -->

# Построитель устройства

`ZigbeeDevice::builder(mac)` собирает стек протоколов и фиксирует его
логическую роль. Профиль продукта и жизненный цикл приложения остаются
отдельными.

## Сборка от продукта

Обычно продукт сначала создаёт типизированный профиль, а затем настраивает
устройство через него:

```rust,ignore
let mut profile = product::profile::sensor_profile();

let mut device = ZigbeeDevice::builder(mac)
    .power_mode(product::policy::SENSOR_POLICY.power_mode())
    .automatic_polling(false)
    .manufacturer(product::MANUFACTURER)
    .model(product::MODEL)
    .date_code(product::DATE_CODE)
    .sw_build(product::SW_BUILD)
    .power_source(PowerSource::Battery)
    .channels(product::CHANNEL_MASK)
    .endpoint(
        profile.endpoint(),
        profile.profile_id(),
        profile.device_id(),
        |endpoint| profile.configure_endpoint(endpoint),
    )
    .build();
```

Профиль отвечает за объявление endpoint, кластеры, настройки отчётов по
умолчанию и преобразование измерений в значения ZCL. Построитель отвечает за
сборку уровней протокола и метаданные устройства.

## Завершающие методы, выбирающие роль

| завершающий метод | результат | требование к MAC |
|---|---|---|
| `build()` | `ZigbeeDevice<M, EndDevice>` | `MacDriver` |
| `build_relay()` | `ZigbeeDevice<M, RelayRouter>` | feature `router` + `ParentMacDriver` |
| `build_router()` | `ZigbeeDevice<M, Router>` | feature `router` + `ParentMacDriver` |
| `build_coordinator()` | тип устройства «координатор» в роли `Router` | feature `router` + `ParentMacDriver` |

```rust,ignore
let sensor = ZigbeeDevice::builder(mac).build();
let parent = ZigbeeDevice::builder(parent_mac).build_router();
let coordinator = ZigbeeDevice::builder(parent_mac).build_coordinator();
```

Без feature `router` методов `build_relay`, `build_router` и
`build_coordinator` не существует. Завершающий метод выбирает канонический
`DeviceType`. Противоречащий ему вызов `.device_type(...)` отклоняется.
`try_build*` возвращает типизированную ошибку `BuildError`; удобная форма
`build*` паникует при некорректной статической композиции.

API, доступные только родителю, недоступны конечным устройствам и
ретрансляторам (relay).

`ParentMacDriver` реализован общей родительской ролью
`SoftMacCore<P, Parent<..>>` для любого `RadioPhy`, `Stm32wbMac` для STM32WB
и хостовым `MockMac`. Родительскую роль используют образы роутеров
(например, `NrfRouterMac` для nRF52 и `TelinkRouterMac` для TLSR8258).
Возможности координатора она объявляет только с feature `pan-coordinator`
крейта `zigbee-mac`; его включают образы ZRHP NCP для `build_coordinator()`.
Бинарники nRF52 `ed` используют `build()` и `AlwaysOnEndDeviceApp` поверх
роли конечного устройства в `SoftMacCore`.

## Опрос спящего конечного устройства

`PowerMode::Sleepy` задаёт capability при ассоциации и базовую политику
опроса:

```rust,ignore
.power_mode(PowerMode::Sleepy {
    poll_interval_ms: product::policy::SENSOR_POLICY.slow_poll_ms,
    wake_duration_ms: product::policy::SENSOR_POLICY.wake_duration_ms,
})
```

Общий `SensorApp` должен быть единственным владельцем опроса:

```rust,ignore
.automatic_polling(false)
```

`SensorApp::new` отклоняет устройство с включённым автоматическим опросом.
`SensorPolicy` продукта отдельно задаёт быстрый и медленный интервалы опроса
и `SleepDepth::{Active, Idle, Retention}`. Построитель сам не переводит
платформу в сон.

## Метаданные

Построитель заполняет атрибуты кластера Basic, которыми владеет runtime:

```rust,ignore
.manufacturer("Example")
.model("Env-Sensor")
.application_version(2)
.date_code("20260826")
.sw_build("2.0.0")
.power_source(PowerSource::Battery)
```

Значения идентификации принадлежат крейту продукта, а не плате или общему
HAL.

## Каналы и endpoint

```rust,ignore
.channels(ChannelMask::ALL_2_4GHZ)
.endpoint(endpoint, profile_id, device_id, |ep| {
    profile.configure_endpoint(ep)
})
```

Используйте переиспользуемый `ApplicationProfile` вместо копирования списков
кластеров в каждый платформенный пример. Собственный профиль по-прежнему может
настроить `EndpointBuilder` напрямую через `cluster_server`, `cluster_client`
и `device_version`.

## Сборка в статическую память

Целевые платформы, которым нужно статическое размещение, могут использовать
соответствующий завершающий метод `build_into`:

```rust,ignore
let device = ZigbeeDevice::builder(mac)
    // configuration
    .build_into(DEVICE.uninit());
```

Варианты для конкретных ролей — `build_relay_into`, `build_router_into` и
формы для координатора — сохраняют те же ограничения по возможностям.

## Подключение хранилища, профиля и приложения

Результат построителя — ещё не полный цикл продукта. Создайте `ZigbeeNode`
и выберите общий фронтенд приложения:

```rust,ignore
let node = ZigbeeNode::new(&mut device, &mut security_store, &mut profile);
let mut app = SensorApp::new(
    node,
    &product::policy::SENSOR_POLICY,
    SensorSedParts {
        wake,
        status,
        environment,
        battery,
        ota,
        actions,
        supervisor,
        diagnostics,
    },
)?;

app.run().await
```

Для роутеров сочетайте `build_relay` с `RelayRouterApp`, `build_router` — с
`ParentRouterApp` или `DistributedRouterApp`, а `build_coordinator` — с
`CoordinatorApp` (или с `TrustCenterCoordinatorApp` при включённом feature
`trust-center` у router-app). Распределённому фронтенду дополнительно нужен
заранее записанный глобальный ключ распределённой безопасности до
инициализации. Эти API — реализации на уровне протокола и приложения; для
рабочей поддержки дополнительно нужны соответствующий бэкенд с честно
заявленными возможностями и композиция продукта.

См. [Архитектура](../getting-started/architecture.ru.md) и
[Цикл событий](event-loop.ru.md).
