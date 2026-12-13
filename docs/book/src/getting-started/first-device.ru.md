[English](first-device.md) | **Русский**
<!-- source: first-device.md sha256:a000f2a99c60 -->

# Создание первого устройства

В этой главе показано, как добавить продукт, не создавая ещё один
платформенный конечный автомат приложения.

## Сначала выберите роль

- Датчик на батарейке: `sensor_sed_app::SensorApp`.
- Устройство с сетевым питанием, которое только пересылает трафик:
  `router_app::RelayRouterApp`.
- Роутер, принимающий дочерние устройства: `router_app::ParentRouterApp` и
  настоящий `ParentMacDriver`.
- Распределённый PAN, которым владеет роутер: `router_app::DistributedRouterApp`,
  настоящий `ParentMacDriver` и заранее загруженный сертифицированный ключ
  распределённой безопасности.
- Координатор: `router_app::CoordinatorApp` (или `TrustCenterCoordinatorApp`)
  и `ParentMacDriver` с поддержкой роли координатора (родительская роль
  `SoftMacCore` с функцией `pan-coordinator` крейта `zigbee-mac`). В этом
  репозитории координатор поставляется только как сетевой сопроцессор ZRHP
  (`apps/ncp-coordinator`), которым управляет хост; координатор без хоста
  проверен только на хосте.

Не выбирайте роль роутера для датчика на батарейке. Не выбирайте
родительскую роль для MAC-бэкенда, у которого нет ответов на ассоциацию,
отложенных транзакций и косвенной доставки.

## Создайте четыре слоя владения

```text
application/profile         device behavior and clusters
        ↓
products/<product>/         identity, profile selection, layout, storage, OTA
        ↓
boards/<board>/             fitted pins and peripherals
        ↓
<chip>-hal/                 generic chip mechanisms
```

`examples/<product-role>/main.rs` — короткий корень композиции, который
связывает эти четыре слоя.

### 1. HAL чипа и MAC

Предоставьте:

- настоящие монотонные часы;
- ограниченные по времени задержки и обработку прерываний;
- эксклюзивные ресурсы GPIO, шин и флеша;
- «сырые» TX/RX IEEE 802.15.4 с корректной обработкой FCS;
- `MacDriver` — обычно тонкий `RadioPhy`, которым управляет общий
  `SoftMacCore` (см. [Перенос радио на
  SoftMacCore](../advanced/soft-mac-porting.ru.md));
- `ParentMacDriver` — только если бэкенд действительно поддерживает
  родительские операции.

Запустите «сырые» TX/RX, сканирование, ассоциацию, тайминги ACK, опрос и
адресную передачу данных, прежде чем отлаживать полный стек Zigbee.

### 2. Ресурсы платы

Крейт платы описывает физическое подключение:

```rust,ignore
pub struct BoardResources {
    pub led0: Led0,
    pub button0: Button0,
    pub sensor_bus: SensorBus,
    pub storage: OnChipFlash,
}
```

Он должен один раз забрать токены периферии и отдать типизированное
владение. Он не выбирает идентификацию производителя, кластеры, химию
батареи, адреса сохранения состояния или политику OTA.

### 3. Профиль и политика продукта

Крейт продукта владеет:

- производителем/моделью и версией ПО;
- составом конечных точек, профилей и кластеров;
- настройками отчётов по умолчанию и преобразованием измерений;
- химией батареи;
- политикой быстрого/медленного опроса и глубины ожидания;
- защищёнными разделами флеша и скриптом компоновщика;
- выбором механизма сохранения состояния и OTA/загрузчика.

Для профиля окружающей среды без OTA явно реализуйте маркер «без OTA» через
один из общих архетипов профиля `NonOtaComponent`. Не сочетайте `NoOta` с
профилем, который объявляет кластер OTA.

### 4. Узкие адаптеры

Реализуйте только те возможности, которые запрашивает общее приложение:

```rust,ignore
SensorSedParts {
    wake: MyWakeController::new(timer, button),
    status: MyStatusLed::new(led),
    environment: MySensor::new(i2c),
    battery: MyBattery::new(adc),
    ota: NoOta,
    actions: product::policy::USER_ACTIONS,
    supervisor: MySupervisor,
    diagnostics: MyDiagnostics,
}
```

Адаптеры датчиков обычно оборачивают драйвер из
[`zigbee-rs-drivers`](https://github.com/faronov/zigbee-rs-drivers),
подключённый как git-зависимость, зафиксированная по `rev`; в этом
репозитории нет драйверов датчиков.

`WakeController::wait` должен сохранять атомарность перехода:

1. отклонить неподдерживаемую глубину сна или подготовить MAC/радио;
2. войти в ограниченное по времени ожидание;
3. восстановить нужные тактовые сигналы, калибровку, радио, таймеры и
   состояние обходов errata;
4. вернуть управление, только когда обычные операции MAC снова безопасны.

Не добавляйте широкий платформенный провайдер или поиск периферии во время
выполнения.

## Сборка датчика

```rust,ignore
let mut profile = product::profile::sensor_profile();
let mut device = ZigbeeDevice::builder(mac)
    .power_mode(product::policy::SENSOR_POLICY.power_mode())
    .automatic_polling(false)
    .manufacturer(product::MANUFACTURER)
    .model(product::MODEL)
    .endpoint(
        profile.endpoint(),
        profile.profile_id(),
        profile.device_id(),
        |endpoint| profile.configure_endpoint(endpoint),
    )
    .build();

let mut security_store = product::storage::security_store(flash)?;
device.reset_security_state_if_identity_changed(&mut security_store, ieee)?;

let node = ZigbeeNode::new(&mut device, &mut security_store, &mut profile);
let mut app = SensorApp::new(node, &product::policy::SENSOR_POLICY, parts)?;
app.run().await
```

Для внешнего планировщика или цели со сбросом при пробуждении вызовите
`initialize()` один раз, а затем явно вызывайте `step()`.

## Сборка роутера

```rust,ignore
let mut app = RelayRouterApp::new(
    ZigbeeNode::new(&mut relay_device, &mut security_store, &mut profile),
    NoChildren,
    &product::policy::ROUTER_POLICY,
    RouterParts::new(status, supervisor, diagnostics),
)?;
```

Используйте `ParentRouterApp` только после создания
`ZigbeeDevice<_, Router>` из `ParentMacDriver` и отдельного хранилища таблицы
дочерних устройств. Используйте `CoordinatorApp`, только если создание сети и
перезапуск сохранённого PAN — задуманное поведение продукта, а бэкенд честно
заявляет возможность работы координатором. Сейчас единственный аппаратный
координатор — это NCP с ZRHP; координатор без хоста существует только на
хосте и в моках.

## Чек-лист сохранения состояния

- Скрипт компоновщика продукта и Rust-обёртка раздела должны описывать одни и
  те же границы.
- Сохраняйте области загрузчика, заводской идентификации/калибровки, журнала
  безопасности, таблицы дочерних устройств и OTA.
- Используйте `SecurityStateJournal` для ключей и резервирования исходящих
  счётчиков.
- Храните таблицу дочерних устройств отдельно от счётчиков безопасности.
- Проверяйте стёртый флеш, неверный CRC, прерванную запись, переполнение
  (rollover), сброс/возобновление и смену идентификации.

## Этапы проверки

1. запуск, тактирование, таймер, идентификация, компоновщик и SRAM;
2. «сырые» TX/RX IEEE 802.15.4;
3. сканирование и биконы;
4. ассоциация, ACK, опрос и адресная передача данных;
5. переиспользуемый `MacDriver`;
6. безопасность Zigbee и BDB commissioning;
7. ZDO-интервью и отчёты ZCL;
8. сохранение состояния и сброс/повторное подключение (rejoin);
9. работа в режиме низкого энергопотребления с измерением тока;
10. установка OTA, перезагрузка и сохранение состояния ввода в сеть.

Документируйте самый высокий этап, который действительно пройден. Не
называйте скомпилированный путь сохранения, драйвер флеша, координатор или
модуль записи OTA поддерживаемым на железе до прохождения приёмочного теста.
