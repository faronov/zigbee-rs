[English](custom-clusters.md) | **Русский**
<!-- source: custom-clusters.md sha256:4d5294145b7c -->

# Создание собственных кластеров

Если стандартных кластеров ZCL недостаточно, вы можете реализовать собственный кластер на тех же трейтах, что и встроенные. В этой главе шаг за шагом создаётся собственный кластер датчика.

---

## Трейт Cluster

Каждый кластер в zigbee-rs реализует трейт `Cluster`:

```rust
pub trait Cluster {
    /// The cluster identifier.
    fn cluster_id(&self) -> ClusterId;

    /// Handle a cluster-specific command.
    /// Returns response payload on success, or a ZCL status on failure.
    fn handle_command(
        &mut self,
        cmd_id: CommandId,
        payload: &[u8],
    ) -> Result<heapless::Vec<u8, 64>, ZclStatus>;

    /// Like `handle_command`, but with the sender's IEEE address (if known).
    /// The runtime always calls this; the default ignores the source.
    fn handle_command_from(
        &mut self,
        src_ieee: Option<u64>,
        cmd_id: CommandId,
        payload: &[u8],
    ) -> Result<heapless::Vec<u8, 64>, ZclStatus> {
        let _ = src_ieee;
        self.handle_command(cmd_id, payload)
    }

    /// Immutable access to the attribute store.
    fn attributes(&self) -> &dyn AttributeStoreAccess;

    /// Mutable access to the attribute store.
    fn attributes_mut(&mut self) -> &mut dyn AttributeStoreMutAccess;

    /// Command IDs this cluster can receive (client→server).
    fn received_commands(&self) -> heapless::Vec<u8, 32> {
        heapless::Vec::new()
    }

    /// Scene table / scene-capable hooks (default: none).
    fn cluster_role(&mut self) -> ClusterRole<'_> {
        ClusterRole::None
    }

    /// Command IDs this cluster can generate (server→client).
    fn generated_commands(&self) -> heapless::Vec<u8, 32> {
        heapless::Vec::new()
    }

    /// Restore every attribute to its default (Basic ResetToFactoryDefaults).
    fn reset_to_factory_defaults(&mut self);
}
```

У `reset_to_factory_defaults()` нет реализации по умолчанию, поэтому её должен реализовать каждый кластер.

---

## Хранилище атрибутов

`AttributeStore<N>` — контейнер значений атрибутов фиксированной ёмкости, пригодный для `#![no_std]`. Константный параметр `N` задаёт, сколько атрибутов может хранить кластер.

### Описание атрибута

Каждому атрибуту нужно описание с метаданными:

```rust
use zigbee_zcl::attribute::{AttributeAccess, AttributeDefinition};
use zigbee_zcl::data_types::{ZclDataType, ZclValue};
use zigbee_zcl::AttributeId;

let def = AttributeDefinition {
    id: AttributeId(0x0000),
    data_type: ZclDataType::U16,
    access: AttributeAccess::Reportable,
    name: "MyMeasuredValue",
};
```

### Режимы доступа

| Режим | Чтение | Запись | Отчёты |
|-------|--------|--------|--------|
| `ReadOnly` | ✓ | ✗ | ✓ |
| `WriteOnly` | ✗ | ✓ | ✗ |
| `ReadWrite` | ✓ | ✓ | ✓ |
| `Reportable` | ✓ | ✗ | ✓ |

### Операции с хранилищем

```rust
use zigbee_zcl::attribute::AttributeStore;

let mut store = AttributeStore::<8>::new();

// Register attribute with initial value:
store.register(def, ZclValue::U16(0))?;

// Read (returns Option<&ZclValue>):
let val = store.get(AttributeId(0x0000));

// Write (respects access control + type checking):
store.set(AttributeId(0x0000), ZclValue::U16(42))?;

// Check whether set() would succeed, without writing:
store.validate_set(AttributeId(0x0000), &ZclValue::U16(42))?;

// Write bypassing access control and type checks (for server-side updates):
store.set_raw(AttributeId(0x0000), ZclValue::U16(42))?;
```

Для удалённых команд Write Attributes runtime вызывает `set()`, который проверяет `is_writable()`. Код приложения должен обновлять через `set_raw()` значения, которые для сети доступны только для чтения, но задаются прошивкой.

---

## Трейты доступа со стиранием типа

Трейт `Cluster` возвращает хранилища атрибутов через два трейта со стиранием типа (type-erased):

```rust
/// Read access
pub trait AttributeStoreAccess {
    fn get(&self, id: AttributeId) -> Option<&ZclValue>;
    fn find(&self, id: AttributeId) -> Option<&AttributeDefinition>;
    fn len(&self) -> usize;
    fn is_empty(&self) -> bool;
    fn all_ids(&self) -> heapless::Vec<AttributeId, 32>;
}

/// Write access
pub trait AttributeStoreMutAccess {
    fn set(&mut self, id: AttributeId, value: ZclValue) -> Result<(), ZclStatus>;
    fn set_raw(&mut self, id: AttributeId, value: ZclValue) -> Result<(), ZclStatus>;
    fn find(&self, id: AttributeId) -> Option<&AttributeDefinition>;
    /// Dry-run of `set()`; used to preflight Write Attributes Undivided.
    fn validate_set(&self, id: AttributeId, value: &ZclValue) -> Result<(), ZclStatus>;
}
```

Оба трейта автоматически реализованы для любого `AttributeStore<N>`, поэтому кластеру достаточно возвращать `&self.store` и `&mut self.store`.

---

## Пример: собственный датчик UV-индекса

Полный собственный кластер для датчика UV-индекса:

```rust
use zigbee_zcl::attribute::{AttributeAccess, AttributeDefinition, AttributeStore};
use zigbee_zcl::clusters::{
    AttributeStoreAccess, AttributeStoreMutAccess, Cluster,
};
use zigbee_zcl::data_types::{ZclDataType, ZclValue};
use zigbee_zcl::{AttributeId, ClusterId, CommandId, ZclStatus};

// Cluster ID — use manufacturer-specific range (0xFC00–0xFFFF)
pub const CLUSTER_UV_INDEX: ClusterId = ClusterId(0xFC01);

// Attribute IDs
pub const ATTR_UV_INDEX: AttributeId = AttributeId(0x0000);
pub const ATTR_UV_INDEX_MIN: AttributeId = AttributeId(0x0001);
pub const ATTR_UV_INDEX_MAX: AttributeId = AttributeId(0x0002);

// Command IDs
pub const CMD_RESET_MAX: CommandId = CommandId(0x00);

pub struct UvIndexCluster {
    store: AttributeStore<4>,
}

impl UvIndexCluster {
    pub fn new() -> Self {
        let mut store = AttributeStore::new();
        let _ = store.register(
            AttributeDefinition {
                id: ATTR_UV_INDEX,
                data_type: ZclDataType::U8,
                access: AttributeAccess::Reportable,
                name: "UVIndex",
            },
            ZclValue::U8(0),
        );
        let _ = store.register(
            AttributeDefinition {
                id: ATTR_UV_INDEX_MIN,
                data_type: ZclDataType::U8,
                access: AttributeAccess::ReadOnly,
                name: "MinUVIndex",
            },
            ZclValue::U8(0),
        );
        let _ = store.register(
            AttributeDefinition {
                id: ATTR_UV_INDEX_MAX,
                data_type: ZclDataType::U8,
                access: AttributeAccess::ReadOnly,
                name: "MaxUVIndex",
            },
            ZclValue::U8(0),
        );
        Self { store }
    }

    /// Update the UV index reading.
    pub fn set_uv_index(&mut self, index: u8) {
        let _ = self.store.set_raw(ATTR_UV_INDEX, ZclValue::U8(index));

        // Track maximum
        if let Some(ZclValue::U8(max)) = self.store.get(ATTR_UV_INDEX_MAX) {
            if index > *max {
                let _ = self
                    .store
                    .set_raw(ATTR_UV_INDEX_MAX, ZclValue::U8(index));
            }
        }
    }
}

impl Cluster for UvIndexCluster {
    fn cluster_id(&self) -> ClusterId {
        CLUSTER_UV_INDEX
    }

    fn handle_command(
        &mut self,
        cmd_id: CommandId,
        _payload: &[u8],
    ) -> Result<heapless::Vec<u8, 64>, ZclStatus> {
        match cmd_id {
            CMD_RESET_MAX => {
                let _ = self
                    .store
                    .set_raw(ATTR_UV_INDEX_MAX, ZclValue::U8(0));
                Ok(heapless::Vec::new())
            }
            _ => Err(ZclStatus::UnsupClusterCommand),
        }
    }

    fn attributes(&self) -> &dyn AttributeStoreAccess {
        &self.store
    }

    fn attributes_mut(&mut self) -> &mut dyn AttributeStoreMutAccess {
        &mut self.store
    }

    fn received_commands(&self) -> heapless::Vec<u8, 32> {
        heapless::Vec::from_slice(&[CMD_RESET_MAX.0]).unwrap_or_default()
    }

    fn reset_to_factory_defaults(&mut self) {
        let _ = self.store.set_raw(ATTR_UV_INDEX, ZclValue::U8(0));
        let _ = self.store.set_raw(ATTR_UV_INDEX_MIN, ZclValue::U8(0));
        let _ = self.store.set_raw(ATTR_UV_INDEX_MAX, ZclValue::U8(0));
    }
}
```

---

## Регистрация в Device Builder

Объявите ID кластера на endpoint'е в device builder (по нему строится
Simple Descriptor), а затем передайте экземпляр кластера в runtime через срез
`ClusterRef`:

```rust
use zigbee_runtime::ClusterRef;
use zigbee_zcl::DeviceId;

let builder = builder.endpoint(1, 0x0104, DeviceId(0x0302), |ep| {
    ep.cluster_server(CLUSTER_UV_INDEX) // or your custom device ID above
});

let mut uv_sensor = UvIndexCluster::new();

// In the main loop:
let mut clusters = [ClusterRef { endpoint: 1, cluster: &mut uv_sensor }];
device.process_incoming(&indication, &mut clusters).await;
device.tick(elapsed_secs, &mut clusters).await;
```

---

## Обработка команд

Метод `handle_command` получает:
- `cmd_id` — ID команды кластера (0x00, 0x01 и т. д.);
- `payload` — «сырые» байты после заголовка ZCL.

На самом деле runtime вызывает `handle_command_from()` и передаёт IEEE-адрес
отправителя, если он известен. Переопределите этот метод, если команду нужно
проверять по источнику (как делает IAS Zone для Zone Enroll Response).

Возвращаемые значения:
- `Ok(Vec::new())` — успех; runtime отправляет Default Response (только для
  unicast и только если в запросе не установлен Disable Default Response);
- `Ok(vec_with_data)` — успех; runtime отправляет кадр кластера в направлении
  server→client с этой полезной нагрузкой, **используя тот же ID команды, что и в запросе**
  (на другой ID ответа отображается только Identify Query);
- `Err(ZclStatus)` — ошибка; runtime отправляет Default Response с этим статусом.

### Разбор полезной нагрузки

Разбирайте полезную нагрузку команды вручную из среза `&[u8]`:

```rust
fn handle_command(
    &mut self,
    cmd_id: CommandId,
    payload: &[u8],
) -> Result<heapless::Vec<u8, 64>, ZclStatus> {
    match cmd_id {
        CommandId(0x00) => {
            if payload.len() < 3 {
                return Err(ZclStatus::MalformedCommand);
            }
            let param1 = payload[0];
            let param2 = u16::from_le_bytes([payload[1], payload[2]]);
            // Process...
            Ok(heapless::Vec::new())
        }
        _ => Err(ZclStatus::UnsupClusterCommand),
    }
}
```

---

## Что runtime делает автоматически

Когда вы реализуете `Cluster`, runtime бесплатно предоставляет следующее:

| Возможность | Как работает |
|-------------|--------------|
| **Read Attributes** | Вызывает `attributes().get()` для каждого запрошенного ID |
| **Write Attributes** | Вызывает `attributes_mut().set()` с проверкой прав доступа |
| **Write Undivided** | Сначала проверяет все записи, затем применяет их атомарно |
| **Configure Reporting** | Сохраняет настройки в `ReportingEngine` |
| **Report Attributes** | На каждом tick проверяет значения через `attributes()` |
| **Discover Attributes** | Перечисляет атрибуты через `attributes().all_ids()` |
| **Discover Commands** | Вызывает `received_commands()` / `generated_commands()` |
| **Default Response** | Формируется для команд без собственного ответа |

Вам нужно реализовать только `handle_command()` для **команд кластера**. Всё остальное происходит автоматически.
