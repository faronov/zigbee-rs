[English](green-power.md) | **Русский**
<!-- source: green-power.md sha256:d88b26a89230 -->

> Сокращённый перевод; нормативный текст — английская версия: [green-power.md](green-power.md).

# Zigbee Green Power (черновик проекта)

> **Статус: Proxy Basic и однонаправленное приложение GPD (датчик и
> выключатель на MG22) реализованы в `master`. GPD на MG22
> проверены в лаборатории на железе напрямую с ZHA; Proxy Basic проверен в
> лаборатории на роутере ESP32-H2-Zero с ZHA (2026-11-12, §6.1). С 2026-11-13
> Proxy Basic включён по умолчанию во всех сборках роутера (§2, §4.1); на
> железе проверен только роутер ESP32-H2-Zero.** Двунаправленный ввод в сеть
> (commissioning; M4: TempMaster на ESP32-H2 с передачей в заданный момент,
> GPD MG22 с `rxAfterTx`) реализован как опция (opt-in); тайминг ответа H2 и
> ввод MG22 в ZHA проверены в лаборатории, но через сторонний TempMaster
> (IKEA), а не через наш прокси. Этап 2 M4 принят частично 2026-11-14 (этап 1
> + этап 2b, §6.7, §6.9). Полный прокси в работе (M5, opt-in). Combo/Sink
> (слой (c)) — опция за `green-power-sink`; из поставляемых образов он
> включён только в ZRHP NCP (комбо GP, раздел 7.11 протокола хоста). На
> комбо-светильнике ESP32-H2-Zero (`combo-light`) проверен в лаборатории:
> GP-выключатель и двунаправленный датчик MG22 вводятся напрямую в sink,
> датчик — с комбо в роли собственного TempMaster (3 из 3 раундов,
> 2026-11-17; §3.7, §4.5, §6.10). Ссылки на спецификацию — GP 1.0a
> (docs-09-5499-26), где указано — GP 1.1.

## 0. Состояние реализации

| Компонент | Состояние | Проверка |
|---|---|---|
| `zigbee-gp`: кодек GPDF, безопасность GP CCM*, фильтр дубликатов, Proxy Table, кодеки команд GP | реализовано | host-тесты, байтовые шаблоны zigpy, векторы GP 1.0a |
| ID кластера ZCL GP (`zigbee-zcl/green-power`); MAC seq в `MacFrame`; alias TX в NWK/APS | реализовано | host-тесты |
| Прокси в runtime (`zigbee-runtime/green-power`): демультиплексор протокола 3, GPEP 242, `gp_poll` / `gp_next_wait_us` | реализовано | сквозной host-тест: Pairing → Notification → повтор отброшен → восстановление после перезагрузки |
| `GpProxyJournal` (два сектора, слоты 1024 байта, привязка к EPID, CRC + маркер фиксации) | реализовано | host-тесты сбоев журнала |
| `router-app/green-power` (нет хранилища — ошибка, восстановление после таблиц APS, очистка при сбросе) | реализовано | тест жизненного цикла |
| Роутер ESP32-H2 `green-power` + журнал `zbnv` 8 КиБ по адресу 0x3F8000 | проверено в лаборатории (2026-11-12) | ESP32-H2-Zero в сети ZHA: ввод, Pairing, пересылка, восстановление таблицы после сброса (§6.1) |
| `efr32s2-hal::trng` (TRNG MG22) | реализовано | host-тесты; лабораторный `s2-trng` собран, не запускался |
| `apps/gpd` (`gpd-app`): провижининг, `GpdJournal`, однонаправленный ввод, отчёты L3 и команды выключателя | реализовано | host-тесты; счётчик не переиспользуется после перезагрузки |
| `products/efr32mg22-gpd` + `examples/efr32mg22-gpd` (датчик и выключатель) | проверено в лаборатории (2026-11-11/13) | BRD4183A напрямую с ZHA: отчёты каждые 60,09 с, счётчик продолжается после сброса, EM2 ~8 мкА, в среднем ~11 мкА; батарея 3,4 В / 100 % в HA (§6.4) |
| Квирк ZHA `tools/zha-quirks/zigbee_rs_gp.py` | проверено в лаборатории | HA 2026.11: температура, влажность, батарея, события `off`/`on`/`toggle` |
| Proxy Basic по умолчанию в каждом роутере (`router` = `router-core` + `green-power`), раздел Proxy Table у продукта: ESP32-C6/H2 (`zbnv` 0x3F8000), nRF52840 (0xF8000), nRF52833 (0x78000), EFR32MG21 (0x70000), ZBT-1 (0xF0000), STM32WB5MM-DK (0x080CF000), BL702 (0xF7000), TLSR8258 (0x6E000), mock-light (RAM) | реализовано | все образы собираются и проходят проверки; на железе — пересылка на ESP32-H2-Zero; ZBT-1 `zrs-boot` загружается с прокси, пересылка не наблюдалась (§4.1); остальные — только сборка |
| Передача в заданный момент (`zigbee-mac/timed-tx`), бэкенд ESP | реализовано, opt-in | ESP32-H2 в эфире: ответ через 19 998–20 007 мкс в 4 из 5 (§6.8); ESP32-C6 не измерялся |
| TempMaster (`green-power-bidirectional`) | реализовано, opt-in | инжектированный GPD: 10 из 11 ответов вовремя (§6.8); комбо как собственный TempMaster для MG22 — 3 из 3, ответ запускается прерываниями радио (только ESP32, §6.10); наш прокси, назначенный zigpy: не проверено |
| Двунаправленный режим GPD (`gpd-app/bidirectional`) | реализовано, opt-in | ввод в ZHA через роутер IKEA как TempMaster (§6.9); **через наш прокси — ещё нет** |
| Полный прокси (`zigbee-gp/proxy-full`, `zigbee-runtime/green-power-full-proxy`) | в работе, opt-in | host-тесты |
| Combo / Sink (`green-power-sink`): Sink Table, ввод GPD, Notification, встроенная трансляция GPD → ZCL | реализовано, opt-in | host-тесты; **проверено в лаборатории на H2-Zero (§6.10)**; двунаправленный GPD напрямую в sink — **доказано на железе ESP32-H2**, 3 из 3 |
| Pairing Configuration и Translation Table (`green-power-translation-table`; в `combo-light`) | реализовано, opt-in (2026-11-19) | host-тесты; лаборатория: H2-Zero с локальными командами (§6.11), по эфиру от ZRHP NCP на комбо ESP32-C6 (§6.12) |
| GPD Channel Request на sink (`green-power-channel-request`) (§3.9) | реализовано, opt-in (2026-11-21) | host-тесты; **на железе не запускалось** |
| gpsSecurityLevel InvolveTC (`green-power-involve-tc`) (§3.10) | реализовано, opt-in (2026-11-21) | вывод бита проверен в лаборатории (§6.13); install code и отказ — только host |
| Провижининг ключей GPD (`green-power-key-provisioning`) (§3.11) | реализовано, opt-in (2026-11-21) | host-тесты с векторами GP из gecko_sdk; **на железе не запускалось** |
| GPD Application Description (`green-power-app-description`; только ZRHP NCP) (§3.12) | реализовано, opt-in (2026-11-21) | host-тесты; **на железе не запускалось** |
| GP Pairing Search (sink — в `combo-light` и NCP; прокси — ни в одном образе) (§3.13) | реализовано, opt-in (2026-11-21) | проверено в лаборатории (§6.13): C6 → поиск → unicast GP Pairing от NCP → туннелирование |
| Удалённый провижининг GP на ZRHP NCP ([ZRHP 7.11](host-protocol.ru.md#711-green-power-0x0axx-endpoint-2)) | реализовано (2026-11-19) | host-тесты; лаборатория 2026-11-20 и 2026-11-22: NCP настроил комбо C6 по эфиру, ответы за 47–85 мс (§6.12, §6.13) |
| Адаптивное сохранение счётчиков кадров (`zigbee_gp::counter`) | реализовано, во всех образах GP | host-тесты; после отключения питания комбо ни одно нажатие не потеряно (§6.10) |
| Комбо GP на ZRHP NCP координатора (`green-power-ncp`, `ncp-capacity`): Proxy Basic + sink (Sink Table 16, Proxy Table 8) + TempMaster, `NCP_SINK` / `HOST_SINK` | реализовано (2026-11-19) | host-тесты; образы H2 и C6 собираются; **на железе не запускалось** (этап ZRHP H10) |

Полные формулировки строк — в [английской таблице](green-power.md#0-implementation-status).
Отличия от проекта ниже: номер последовательности MAC передаётся в
`MacFrame`; группами GPEP владеет Proxy Table; счётчики GPD сохраняются
адаптивно (§3.3), изменение только счётчика пишется 32-байтовой записью
(примерно в 24 раза меньше износа); исправленный кластер ZCL GP — за
`zigbee-zcl/green-power`, без фичи компилируется прежний
`clusters/green_power_legacy.rs`. Сборки без фичи побайтно идентичны master
или отличаются только полями строки/столбца `core::panic::Location`.

**Стоимость (роутер ESP32-H2, release):** `.text` +25 284 Б, `.rodata`
+1 572 Б, `.data` +320 Б, `.bss` +2 280 Б (около 27,2 КБ flash и 2,6 КБ RAM)
плюс ~1,8 КБ стека при записи или восстановлении Proxy Table.

Green Power (GP) позволяет безбатарейным или очень маломощным устройствам
(GPD) отправлять короткие кадры (GPDF, протокол NWK версии 3), не
подключаясь к сети. Роутеры с **GP-прокси** туннелируют их до **GP sink** (у
нас — координатор ZHA) в GP Notification и GP Commissioning Notification на
endpoint 242 (GPEP), профиль 0xA1E0, кластер 0x0021. Zigbee 3.0 требует
**Proxy Basic** от каждого роутера. Вводный абзац английского текста
описывает исходное состояние: zigbee-rs без GP и скелет кластера ZCL.

## 1. Целевой sink: что на самом деле делает ZHA (HA 2026.11)

Проект ориентирован на фактическое поведение sink (HA 2026.11.0, zigpy
2.4.1, zha 2.4.3, bellows 1.2.1). Работают только адаптеры EZSP; координатор
пользователя — ZBT-1.

- **Ввод в сеть:** permit join рассылает *GP Proxy Commissioning Mode*
  (0x02) на 0xFFFD. Sink принимает Commissioning (0xE0) / Channel Request
  (0xE3), услышанные напрямую, или *GP Commissioning Notification* (0x04) от
  прокси; только ApplicationID 0 (SrcID); уровни безопасности 0, 2, 3 (не 1);
  защищённый GPD должен сам прислать ключ, zigpy ключи не выдаёт. Затем zigpy
  рассылает *GP Pairing* (0x01) в режиме **pre-commissioned groupcast** на
  группу **0x0B84**. Двунаправленный ввод (`rxAfterTx=1`) — *GP Response*
  (0x06) с Commissioning Reply через TempMaster; координатор GPDF не
  передаёт, поэтому **двунаправленный ввод работает только через прокси**.
- **Работа:** парсер Notification строгий (**лишние байты — ошибка**); для
  уровня 0 счётчик = MAC seq (дедупликация zigpy за 2 с). **GPD без квирка
  не создаёт сущностей** — нужен `GreenPowerQuirkBuilder`. Наше приложение
  GPD повторяет шаблон датчиков FlowerX GP / BGT1 GP (производитель 0x6D6B,
  Multi-Cluster Reporting 0xA2).

| Элемент | Нужен для ZHA? |
|---|---|
| Pre-commissioned groupcast с NWK alias | **Да**: единственный режим сопряжения |
| Точные кодировки Notification и Commissioning Notification | **Да**: строгий парсер |
| MAC seq как счётчик уровня 0 | **Да**: дедупликация zigpy |
| gpTxQueue и GP Response | Только для двунаправленных GPD |
| Derived groupcast, lightweight и full unicast | Нет |

[Подробнее](green-power.md#1-target-sink-what-zha-actually-does-ha-202611).

## 2. Слои и фичи

В протокольных крейтах флаги GP **выключены по умолчанию**; сборки роутеров
включают Proxy Basic: `router = ["router-core", "green-power"]`, роутер без
GP — `--no-default-features --features router-core` (BL702/TLSR8258:
`--features router-core` / `scripts/tlsr8258.sh build router-core`).
STM32WB5MM-DK включает `green-power` в фичах по умолчанию. ZBT-1 с
`zrs-boot`: `router,zrs-boot` включает GP, раскладка загрузчика версии 2
уменьшила слоты на 8 КиБ и резервирует окно `0xF0000..0xF4000`. Датчики,
конечные устройства и SED не изменились.

| Слой | Фича (`zigbee-gp` / `zigbee-runtime` / `router-app`) | Содержимое и состояние |
|---|---|---|
| (a) Proxy Basic | `proxy-basic` / `green-power-proxy` / `green-power` | Proxy Table с журналом, режим ввода, Notification, Pairing, Proxy Table Request, задержка туннелирования GP 1.1.1; только однонаправленный |
| (a+) двунаправленный ввод | `proxy-bidir-commissioning` | gpTxQueue (≥ 5), TempMaster, передача в заданный момент *(проверить по 1.1: возможно, обязательно для Basic)* |
| (b) Полный прокси | `proxy-full` | **В работе (M5):** ApplicationID 2, full unicast, повторы, временная смена канала (до 5 с) |
| (c) Combo / Sink | `sink` / `green-power-sink` / `green-power-sink` | **Реализовано как опция, проверено в лаборатории (§3.7, §6.10)**; опции §3.8–§3.13; **отложено:** ввод GPM |
| (d) Приложение GPD | `gpd` + `apps/gpd` | без NWK/APS/ZDO/BDB: ввод, отчёты, команды, журнал счётчика, сон |

[Подробнее](green-power.md#2-layers-and-feature-flags).

## 3. Архитектура

### 3.1 Размещение

```text
apps/router (green-power) ─┐            apps/gpd ──────────────┐
zigbee-runtime (green-power-proxy|sink) │  products/*-gpd       │
   ├─ RX demux: NWK FC proto==3 ────────┼─► zigbee-gp::dgp      │
   ├─ GP cluster client/server (EP 242) │   zigbee-gp::proxy    │
   ├─ GpTableJournal (product partition)│   zigbee-gp::sink     │
   └─ alias TX via APS/NWK              │   zigbee-gp::frame ◄──┘ (gpd feature)
zigbee-nwk  (+alias request fields, cfg)│   zigbee-gp::security (zigbee-crypto CCM*)
zigbee-mac  (+mac_seq in indication, cfg; optional timed-TX PHY capability)
```

Крейт `zigbee-gp` (`no_std`, без аллокаций) зависит только от
`zigbee-types`, `zigbee-crypto` и `zigbee-mac`; протокольные крейты от него
не зависят. Runtime распознаёт протокол 3 до разбора NWK. Широковещательные
кадры от alias записываются в BTT по (alias, seq). TempMaster передаёт GPDF
без CSMA/CA и ACK через gpTxOffset = 20 мс (GP 1.1) после конца GPDF с
`rxAfterTx`; без поддержки timed TX бэкенд возвращает `Unsupported`, и прокси
не объявляет двунаправленность. Механизмы: nRF52840 — RADIO + TIMER/PPI,
EFR32 — RAIL, ESP32-C6/H2 — **реализовано (собрано только для H2)** по метке
RX_DONE, TLSR8258 — system tick, BL702/PHY62x2 — неизвестно.
[Подробнее](green-power.md#31-placement).

### 3.2 Поток данных прокси

GPDF проверяется по порядку: версия 3, тип кадра, ApplicationID, дубликаты,
Proxy Table. В режиме ввода — Commissioning Notification; в рабочем режиме с
записью — проверка безопасности и счётчика, затем GP Notification с alias
(NWK seq и счётчик APS = MAC seq − 9, GP 1.1.2 A.3.6.3.3.2); без записи —
отбросить. Первая передача ждёт задержку туннелирования GP 1.1.1: 5 мс
(rxAfterTx = 0) или 32 мс (rxAfterTx = 1) плюс (3 − Link quality) × 32 мс;
Link quality — по полосам RSSI (≥ −70, ≥ −85, ≥ −95 дБм). Копия от другого
прокси, услышанная раньше, отменяет нашу (A.3.5.2.1). Если все места в
очереди пересылки заняты, кадр отбрасывается до того, как считается
принятым, и его повтор ещё может быть переслан.

Отклонённый GP Pairing не меняет таблицу. Отклоняются уровень безопасности
0b01 (A.3.5.2.3), sink, для которого в записи нет места, и вторая
commissioned-группа с тем же alias, что у первой: обе пересылались бы с
одинаковыми alias и номером, и сеть отбросила бы второй broadcast как
повтор. Её sink должен назначить alias в своём GP Pairing; он хранится
вместе с группой (A.3.4.2.2.2.3).
[Подробнее](green-power.md#32-proxy-data-flow).

### 3.3 Сохранение состояния

- **`GpTableJournal`:** два сектора по 4 КиБ в разделе, **которым владеет
  продукт**; привязка к extended PAN ID, CRC, поколения; запись прокси
  ~72 Б; Sink Table — записи `ZBGS`. Выход из сети и сброс очищают журнал.
  Board-крейты GP-хранилища не получают.
- **Адаптивные счётчики** (2026-11-16, после «мёртвых» ~55 нажатий
  выключателя на комбо, §6.10): команды-события (ID < 0xA0) пишутся точно в
  пределах бюджета (`exact_counter_burst` 16, одна запись в
  `exact_counter_refill_ms` 60 с, ≤ ~1 440 в сутки); отчёты — пакетно с
  шагом `counter_persist_stride` (`N` = 64), при восстановлении
  `stored + N − 1`. Снимок, записанный из-за другого изменения,
  повторяет последнее записанное значение счётчика, а не текущее, сдвинутое
  вперёд при восстановлении. Цена пакетного режима: после перезагрузки роутера до
  `N − 1` новых кадров отвергаются (~1 ч для отчёта раз в 60 с).
  События сверх бюджета так не остаются: через 5 с тишины счётчик пишется
  точно, как только бюджет это позволяет (обычно в пределах минуты), а
  перед известным заранее перезапуском (`SYS_RESET`, новая прошивка)
  пишутся точно все. Нажатие может быть отвергнуто только после пропадания
  питания во время серии длиннее 16 нажатий или до этой записи. Потолок
  прежний: 1 456 точных записей в сутки на таблицу.
- **Исходящий счётчик GPD** (уровни 2/3) резервируется блоками
  `counter + 1024` и никогда не переиспользуется.
- **Компактные записи** (`GP_COUNTER_RECORD_SIZE` = 32): magic `ZBGC`,
  индекс, поколение, тег GPD (CRC32), счётчик, CRC32, маркер `CMIT`.
  Структурное изменение пишет новую полную запись. Запись таблицы, которую
  прошивка не понимает, пропускается, остальные восстанавливаются.
  **Оговорка:** откат
  прошивки роутера на старый образ снова открывает окно повтора для кадров
  после последней полной записи.

| Нагрузка (сектора `zbnv` 2 × 4 КиБ) | записей/сутки | SPI NOR 100k (ESP32-H2) | внутренняя flash 10k |
|---|---:|---:|---:|
| выключатель 1,000 нажатий/сутки, sink + прокси | 2,000 | 17 лет | 1.7 года |
| выключатель 1,000 нажатий/сутки, только прокси | 1,000 | 52 года | 5.2 года |
| датчик раз в 60 с (пакетно) | 22.5 | > 100 лет | 150 лет |

Продуктам на внутренней flash (nRF52840, EFR32) при такой нагрузке нужно
увеличить `exact_counter_refill_ms` или число секторов.
[Подробнее](green-power.md#33-persistence).

### 3.4 ZCL

Исправлены ID атрибутов (sink 0x0000–0x0007, прокси 0x0010–0x0017, общие
0x0020–0x0022), добавлены недостающие команды. Прокси — **клиент** GP на
endpoint 242 (gppFunctionality предположительно 0x09AC2F *(проверить по
1.1)*), комбо добавляет **сервер**. [Подробнее](green-power.md#34-zcl).

### 3.5 Интеграция в роутер

Продукт владеет `GpProxyJournal` и подключает его через
`set_green_power_store`; роутер с `green-power` без хранилища завершается
ошибкой `GreenPowerStoreMissing`. Задержка защиты alias берётся из PRNG
джиттера NWK, а не из `MacDriver::fill_random` (на TLSR8258 это подтянуло бы
CTR_DRBG и программный AES). [Подробнее](green-power.md#35-router-integration).

### 3.6 Приложение GPD (`apps/gpd` и `products/<board>-gpd`)

- `GpdDevice<P: RadioPhy + PlatformServices, S: GpdStore>` платформонезависим;
  продукт даёт профиль, журнал и энтропию (на MG22 — TRNG CRYPTOACC).
- SrcID из EUI-64, случайный индивидуальный ключ (уровень 3), сохраняется
  до первого использования; при повторном вводе забывается только канал.
- Ввод: поиск сети с разрешённым подключением, три GPDF Commissioning (0xE0)
  с ключом, обёрнутым `ZigBeeAlliance09`. Работа: Multi-Cluster Reporting
  (0xA2) или Off/On/Toggle (0x20–0x22); каждый GPDF — дважды, после CCA.
- MG22: BTN0 (кнопка **PB0** на WSTK) — отчёт / Toggle, удержание 3 с —
  повторный ввод; отчёт раз в 60 с, EM2 между событиями; влажность
  **синтетическая**. Батарея: AVDD через IADC0, кривая CR2032 (1,8 В = 0 %,
  3,0 В = 100 %).
- Flash: приложение 0x0–0x70000, журналы выключателя 0x70000–0x74000 и
  датчика 0x74000–0x78000, 0x78000–0x80000 не пишется. Размер: 41 228 Б
  flash, `.bss` 2 312 Б (батарея +884 Б).
- ZHA: 0x6D6B / 0xF300 (DeviceID 0x33) и 0x6D6B / 0xF400 (DeviceID 0x02).
  Открыто: один ранний отчёт не дошёл до ZHA.

[Подробнее](green-power.md#36-gpd-app-appsgpd-plus-productsboard-gpd).

### 3.7 Combo / Sink (как реализовано, opt-in)

Форматы и поведение следуют сертифицированному sink GP 1.1 Silicon Labs
(gecko_sdk) и zigpy. `zigbee_gp::sink::Sink<N, Q>` — sans-IO; runtime держит
`Sink<8, 4>` рядом с прокси. Решения:

- GPDF, услышанный напрямую, идёт и в прокси, и в sink (у каждого свои
  проверки и счётчик); собственный GP Pairing sink не попадает в локальную
  Proxy Table.
- `green-power-sink` требует только `green-power`; для GPD, которого комбо
  слышит напрямую, нужен ещё `green-power-bidirectional` (иначе
  `NoTempMaster`).
- Транслированные команды доставляются локальному endpoint без ответа в
  эфир; остальные — события `SinkEvent::GpdCommand`.
- Умолчания gecko_sdk: окно 180 с, выход после первого сопряжения и
  **gpsSecurityLevel 0x01 — незащищённый GPD (уровень 0) отклоняется
  (`SecurityPolicy`), если продукт явно не задал
  `SinkConfig::security_level` = 0** (решение пользователя 2026-11-15).
- **Незащищённые GPD** помнятся дольше 2 с (`dup::RecentFrames`): копией
  считается кадр с тем же номером MAC и тем же содержимым, что у одного из
  последних 16 кадров (4, если GPD не объявил последовательные номера);
  память сбрасывается после 10 минут без новых кадров. Команда и до трёх
  байт полезной нагрузки сравниваются точно, более длинная — по длине и
  24-битному хешу. Это не защита от
  повторов. Неразличимы: новый такой же кадр с ещё не забытым номером
  отбрасывается; копия, пришедшая после вытеснения оригинала, паузы или
  перезапуска, принимается; поддельный кадр тоже принимается.
- **Commissioning GPDF уже сопряжённого защищённого GPD** не
  аутентифицирован, поэтому он не может уменьшить счётчик (`Stale`),
  сменить ключ, понизить уровень или снять защиту (`SecurityMismatch`).
  Исключения: ключ, введённый пользователем, и ключ, выданный самим sink,
  после Success от GPD. GPD, сброшенный на новый ключ или старый счётчик,
  нужно **сначала удалить из sink**. Команда без счётчика не меняет
  известный: номер MAC о нём ничего не говорит. Проверка повторяется при
  завершении сопряжения; до него кадры под прежним ключом — обычный трафик
  и ничего не завершают. Удаление GPD прекращает и начатое сопряжение.
- **Выбор TempMaster** (`sink::temp_master`): sink собирает переславших
  кадр прокси в течение 100 мс и назначает себя, иначе прокси с битом
  двунаправленности, иначе лучший канал связи с GPD, иначе младший адрес.
  Бит — предпочтение, а не условие (§6.9). Если GPD продолжает спрашивать,
  следующий ответ идёт через другой прокси, а ответ в собственной очереди
  отзывается (GP Response чужого sink его не отзывает). Удаление GPD и
  закрытие окна тоже отзывают ответ, в том числе взведённый в радио.
- Обычные команды сопряжённого GPD принимаются и в Commissioning
  Notification после закрытия окна (прокси выходит из режима позже), по тем
  же правилам: уровень, ключ, счётчик. Кадр, который прокси не смог
  проверить, проверяется ключом сопряжения.
- Байты после последнего объявленного поля команды Commissioning
  игнорируются: их шлют выключатели без батареек.
- Сохранение: пара слотов `ZBGS` + `ZBGP` одного поколения под одним
  маркером фиксации; журналы и прошивки без sink совместимы в обе стороны.

**Первый продукт — комбо-светильник Waveshare ESP32-H2-Zero
(`combo-light`)**: `examples/esp32h2-sensor`, бинарник `esp32h2-router`,
`--no-default-features --features router,waveshare-h2-zero,combo-light`.
On/Off Light (0x0100) на endpoint 1, светодиод WS2812, BOOT (GPIO9) открывает
окно ввода sink (180 с), TempMaster включён с 2026-11-16. Размер:
+41 534 Б flash и +2 568 Б `.bss` относительно роутера H2-Zero; образ
562 960 Б из 2 031 616 Б `ota_0`. Endpoint 242 ядро объявляет
само: Proxy Basic (0x0061) или, с `green-power-sink`, Combo Basic (0x0066). [Подробнее](green-power.md#37-combo--sink-as-implemented-opt-in).

### 3.8 Pairing Configuration и Translation Table (opt-in)

Инструмент (хаб через ZRHP NCP или любой инструмент GP 1.1) удалённо
сопрягает GPD с комбо и перенаправляет команды — «GP binding», которой нет в
zigpy. Форматы — по gecko_sdk 4.5; таблица — 16 записей (4 при
`ncp-capacity`).

| GP Pairing Configuration (`0x09`) | Поведение |
|---|---|
| 0b000 нет действия | с «send GP Pairing» — повторить GP Pairing записи |
| 0b001 extend | создать или обновить запись, сохранив ключ, счётчик и трансляции |
| 0b010 replace | новая запись, трансляции удаляются |
| 0b011 remove pairing | удалить запись при совпадении режима и групп |
| 0b100 remove GPD | удалить запись и трансляции |
| 0b101 application description | `FAILURE` (с `app-description` — §3.12) |

Translation Table (Update `0x07`, Request/Response `0x08`): запись — (GPD,
команда GPD, endpoint, профиль, кластер, команда ZCL, payload); payload
`0x00`–`0x08` — фиксированный, `0xFE` — выведенный, `0xFF` — скопированный;
endpoint `0xFC` — передать приложению. Обновление проверяется целиком;
трансляции живут только вместе с сопряжением. Хранятся секцией `"TT"` в
записи `ZBGS`; старые журналы и прошивки совместимы.
`ZigbeeDevice::gp_sink_configure_locally` выдаёт команды локально.
[Подробнее](green-power.md#38-pairing-configuration-and-translation-table-opt-in).

### 3.9 GPD Channel Request на sink (opt-in)

Sink в режиме ввода отвечает на Channel Request (напрямую или от SrcID 0 с
rxAfterTx через прокси) GP Response с Channel Configuration для TempMaster,
выбранного как в §3.7; повторы в пределах 1 с не дублируются. Комбо без полного прокси доставляет
ответ только на рабочем канале.
[Подробнее](green-power.md#39-gpd-channel-request-on-the-sink-opt-in).

### 3.10 gpsSecurityLevel InvolveTC (opt-in)

Бит 3 выводится из подключения (`gp_sink_derive_involve_tc`): install code
устанавливает, распределённая сеть сбрасывает, ключ по умолчанию не меняет.
При установленном бите ввод GPD отклоняется (`SinkDrop::InvolveTc`); sink,
который сам Trust Center (ZRHP NCP), не блокируется — отличие от gecko_sdk.
[Подробнее](green-power.md#310-gpssecuritylevel-involvetc-opt-in).

### 3.11 Провижининг ключей GPD (opt-in)

Атрибуты gpSharedSecurityKeyType / gpSharedSecurityKey / gpLinkKey (два
ключа только на запись; на NCP — `GP_SET_SHARED_KEY`). GPD, запросивший ключ
при двунаправленном вводе, получает общий ключ в Commissioning Reply,
защищённый gpLinkKey (сетевой ключ — **всегда** защищённым).
`Sink::provision_oob_key` хранит до 4 внеполосных ключей, каждый — до
завершения сопряжения.
[Подробнее](green-power.md#311-gpd-key-provisioning-opt-in).

### 3.12 GPD Application Description на sink (opt-in)

Sink ждёт все дескрипторы отчётов (`0xE4`) до 20 с, выдаёт
`SinkEvent::ApplicationDescription` (на NCP — `EVT_GP_APP_DESCRIPTION`) и
затем сопрягает GPD; по таймауту — `SinkDrop::DescriptionTimeout`.
Дескрипторы не хранятся. Только в ZRHP NCP.
[Подробнее](green-power.md#312-gpd-application-description-on-the-sink-opt-in).

### 3.13 GP Pairing Search (opt-in)

Поведение собственное (gecko_sdk и zigpy его не реализуют). Sink отвечает GP
Pairing **unicast искавшему прокси**. Прокси без записи рассылает поиск не
чаще раза в 60 с, тот же GPD — раз в 15 мин. Сторона sink — в `combo-light`
и NCP, сторона прокси — ни в одном образе.
[Подробнее](green-power.md#313-gp-pairing-search-opt-in).

## 4. Оценки размера

Исходная оценка: Proxy Basic 8–10 КБ flash, двунаправленный ввод +2–3 КБ,
полный прокси +4–6 КБ, Combo/Sink +8–12 КБ, образ GPD 15–30 КБ
(**измерено 40,0 КБ** на MG22). Применимость по платформам — по
[Размеру прошивки](./firmware-size.ru.md). Первым прокси проект называет
роутер TLSR8258 TB-04 (фактически проверен ESP32-H2-Zero).
[Подробнее](green-power.md#4-size-estimates).

| Измерение (release) | Образ | Δ flash, Б | Δ `.bss`, Б |
|---|---|---:|---:|
| [4.1](green-power.md#41-measured-proxy-basic-default-on-2026-11-13) Proxy Basic по умолчанию | ESP32-H2 / C6 / nRF52840 / ZBT-1 / TLSR8258 | +31,078 / +30,954 / +27,468 / +27,252 / +23,549 | +2,048…+2,304 |
| [4.2](green-power.md#42-measured-compact-counter-records-2026-11-14) Компактные записи счётчика | роутеры GP | `.text` +2,252…+2,860 | 0…+40 |
| [4.3](green-power.md#43-measured-bidirectional-commissioning-opt-in-2026-11-14) Двунаправленный ввод | роутер H2-Zero / GPD MG22 | +6,546 / +4,364 | +432 / 0 |
| [4.4](green-power.md#44-measured-gp-111-tunnelling-delay-and-link-quality-bands-2026-11-14) Задержка GP 1.1.1 | роутеры | −78…+12 | 0 |
| [4.5](green-power.md#45-measured-combo--sink-opt-in-2026-11-15) Combo / Sink | роутер H2 / nRF52840 | +26,162 / +21,248 | +1,628 / +1,632 |
| [4.6](green-power.md#46-measured-pairing-configuration-and-translation-table-2026-11-19) Pairing Configuration + Translation Table | комбо / NCP H2 | +17,254 / +13,898 | +776 / +44 |
| [4.7](green-power.md#47-measured-gpd-channel-request-on-the-sink-2026-11-21) Channel Request | комбо / NCP | +746 / +1,382 | +8 / +16 |
| [4.8](green-power.md#48-measured-involvetc-2026-11-21) InvolveTC | комбо / NCP | +816 / +16 | 0 |
| [4.9](green-power.md#49-measured-gpd-key-provisioning-2026-11-21) Провижининг ключей | комбо / NCP | +3,450 / +3,134 | +248 / +248 |
| [4.10](green-power.md#410-measured-gpd-application-description-2026-11-21) Application Description | NCP | +3,648 | +80 |
| [4.11](green-power.md#411-measured-gp-pairing-search-2026-11-21) Pairing Search | комбо / NCP / роутер (прокси, лаб.) | +978 / +872 / +1,194 | 0 / 0 / +96 |

Все проверки стека и раскладки проходят (TLSR8258 с
`tools/tlsr8258-router-gp-stack-gate.args`, BL702, EFR32MG21/ZBT-1,
утверждения линкера для разделов GP); роутер TLSR8258 не линкует CTR_DRBG и
программный AES. GP выключен там, где роутер не линкуется на master
(EFR32MG22, CC2340R5, PB-03F, PHY6222, EFR32MG1).

## 5. Риски

1. **Передача в заданный момент** реализована только для радио ESP; без неё
   двунаправленный режим объявляется неподдерживаемым.
2. **Смена канала** для Channel Configuration (до ~5 с вне рабочего канала) —
   только в опции `proxy-full`.
3. **Alias в NWK** затрагивает общий код роутера (BTT, конфликты адресов).
4. **RAM и стек TLSR8258** (запас стека около 5 КБ).
5. **Строгий парсер zigpy** молча игнорирует ошибки кодирования — защита
   golden-векторами.
6. **Нет сниффера 802.15.4** *(решено 2026-11-14, §6.6)*.
7. **Нет текста спецификации GP 1.1 Basic.**
8. **Сущностям ZHA нужны квирки.**

[Подробнее](green-power.md#5-risks).

## 6. План проверки на железе

План: ZHA пользователя и координатор ZBT-1, прокси — роутер TLSR8258, GPD —
MG22 на WSTK; шаги: host-векторы и идентичность образов, GPD напрямую в sink
с измерением тока, ввод через прокси, безопасность (повтор, неверный MIC),
сохранение состояния, двунаправленный режим, комбо (в английском тексте ещё
«только host», см. §6.10), 24-часовой прогон.
[Подробнее](green-power.md#6-hardware-test-plan).

| § | Дата | Что проверено в лаборатории | Итог |
|---|---|---|---|
| [6.1](green-power.md#61-results-esp32-h2-zero-proxy-2026-11-12) | 2026-11-12 | Прокси ESP32-H2-Zero в сети ZHA, датчик MG22 | Ввод, Pairing, groupcast Notification, восстановление таблицы после сброса |
| [6.2](green-power.md#62-results-ce7e806-re-check-with-an-air-capture-2026-11-12) | 2026-11-12 | Повтор с эфирным захватом | Счётчики совпали с эфиром; найдены эхо alias-broadcast, groupcast на 0xFFFF, неверные alias seq и счётчик APS |
| [6.3](green-power.md#63-fixes-after-62-hardware-re-checked-2026-11-13) | 2026-11-13 | Исправления 6.2 | Эха нет, все кадры на 0xFFFD, HA без пропусков |
| [6.4](green-power.md#64-gpd-battery-on-hardware-and-the-alias-sequence-rule-2026-11-13) | 2026-11-13 | Батарея GPD; alias seq | 3,4 В / 100 %; commissioned groupcast = MAC seq − 9 (GP 1.1.2) подтверждено в эфире |
| [6.5](green-power.md#65-h2-zero-re-identity-and-gp-re-pairing-2026-11-1314) | 2026-11-13/14 | Новый EUI-64 H2-Zero | Переподключение и повторное сопряжение GP |
| [6.6](green-power.md#66-on-air-replay-and-bad-mic-injection-2026-11-14) | 2026-11-14 | Инъекция повтора и неверного MIC | Ни один прокси не переслал, счётчик не «отравлен» |
| [6.7](green-power.md#67-m4-bidirectional-commissioning-2026-11-14-host-only) | 2026-11-14 | Проект M4 (только host) | Окно GPD: 19 мс после начала — 29 мс после конца GPDF |
| [6.8](green-power.md#68-m4-on-air-the-tempmaster-race-2026-11-14) | 2026-11-14 | Гонка TempMaster | zigpy берёт первого переславшего; после задержки GP 1.1.1 H2 первый (+41 мс), ответ ~20 000 мкс |
| [6.9](green-power.md#69-m4-gates-2-and-3-mg22-bidirectional-gpd-into-zha-2026-11-14) | 2026-11-14 | Двунаправленный MG22 в ZHA | Через IKEA как TempMaster; наш прокси не доказан; баги zigpy — [PR #1970](https://github.com/zigpy/zigpy/pull/1970) (открыт) |
| [6.10](green-power.md#610-combo-light-on-the-h2-zero-2026-11-1516) | 2026-11-15/17 | Комбо-светильник H2-Zero | Выключатель, Toggle, таймаут 180 с, адаптивные счётчики; двунаправленный датчик **3 из 3** после запуска ответа из прерываний радио (7b2d6ca) |
| [6.11](green-power.md#611-pairing-configuration-and-translation-table-on-the-h2-zero-2026-11-19) | 2026-11-19 | Локальные Pairing Configuration и Translation Table | Миграция журнала, Toggle → On, сброс, удаление, откат прошивки |
| [6.12](green-power.md#612-remote-gp-provisioning-over-the-air-ncp--c6-combo-2026-11-20) | 2026-11-20 | ZRHP NCP → комбо C6 по эфиру | Провижининг, трансляция после сброса, удаление |
| [6.13](green-power.md#613-merged-master-on-hardware-windows-a-and-b-2026-11-22) | 2026-11-22 | Объединённый master | InvolveTC, Proxy Table Request, Pairing Search, `GP_SEND_PAIRING`, широковещательная Pairing Configuration |

Главные выводы:

- Ответ TempMaster из основного цикла не успевал (цикл занят до 173 мс);
  решение — ответ взводится в MAC (`MacDriver::arm_gp_reply`) и запускается
  прерываниями радио, только ESP32-H2/C6 (§6.10).
- **Открыто:** задержки цикла 41–73 мс без работы с flash; стирание журнала
  маскирует прерывания и может задержать ответ.
- **Не запускалось на железе:** Channel Request, провижининг ключей,
  Application Description, InvolveTC после install code, GPD только через
  удалённый прокси, sink только через групповую Notification (§6.13).

## 7. Открытые вопросы к пользователю

1. Идентичность GPD (производитель 0x6D6B, новый model ID) и первый датчик.
2. Безопасность GPD: уровень 3 со случайным ключом (предложено) или 0.
3. Свободна ли MG22 на WSTK; TLSR8258 TB-04 или ESP32-C6/H2 первым прокси.
4. Можно ли вынести FlowerX GP / BGT1 GP из зоны координатора.
5. Есть ли сниффер 802.15.4 в hwlab.
6. Допустимы ли изменения alias NWK/APS в общем коде.
7. ~~Включить по умолчанию?~~ Одобрено 2026-11-13.
8. Нужен ли Combo/Sink на конкретном роутере *(в английском тексте ещё
   открыт; см. `combo-light`, §3.7)*.

[Подробнее](green-power.md#7-open-questions-for-the-user).

## 8. Предлагаемый порядок реализации

1. Кодеки `zigbee-gp` с golden-векторами zigpy.
2. Однонаправленный GPD на MG22 напрямую в ZHA, квирк.
3. `mac_seq`, демультиплексор, alias, Proxy Basic с `GpTableJournal`.
4. Передача в заданный момент и двунаправленный ввод *(M4: opt-in, этап 2
   принят частично, §6.9)*.
5. Полный прокси.
6. Combo/Sink с таблицей трансляции *(реализовано как опция, проверено в
   лаборатории на ESP32-H2-Zero, §3.7, §6.10)*.

Каждый шаг завершается host-тестами, проверкой идентичности образов без
фичи и записью изменений размера.
