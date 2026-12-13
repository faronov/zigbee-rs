[English](host-protocol.md) | **Русский**
<!-- source: host-protocol.md sha256:803e25e1c719 -->

> Сокращённый перевод; нормативный текст — английская версия: [host-protocol.md](host-protocol.md).

# Протокол хост ↔ координатор (ZRHP v1, проект)

> **Статус: спецификация v1, частично реализована. Решения пользователя от
> 2026-11-18 применены (раздел 16).** Общий крейт `zigbee-zrhp`
> (шаг 1 раздела 15) реализует фрейминг, канальный уровень и кодеки всех
> сообщений и записей и проходит все векторы (проверено на хосте и фаззингом).
> NCP (`apps/ncp-coordinator`, из которого собираются образы для ESP32-H2/C6,
> ESP32-S31, nRF52840, EFR32MG24 и CC2652P7) реализует подмножество,
> перечисленное в
> [`apps/ncp-coordinator/README.md`](https://github.com/faronov/zigbee-rs/blob/master/apps/ncp-coordinator/README.md).
> Он проверен в лаборатории, на разных платах в разном объёме. Каждая
> плата создала сеть и возобновила её со счётчиками кадров, которые только
> растут. Сверх этого: ESP32-H2 (плата Thread BR) — подключение устройства
> с уникальным TCLK и бэкап (резервная копия) с восстановлением; ESP32-C6 —
> только сессия; nRF52840 DK — подключение устройства с уникальным TCLK,
> длительный прогон и Linux-хаб; PCA10059 — подключение спящего конечного
> устройства; ESP32-S31 — подключение роутера с уникальным TCLK; EFR32MG24
> BRD4187A — подключение роутера с уникальным TCLK и бэкап с
> восстановлением. Образ CC2652P7 — только сборка. См.
> [статус на железе](https://github.com/faronov/zigbee-rs/blob/master/apps/ncp-coordinator/README.ru.md#статус-на-железе) в README и руководства по платформам. Часть
> аппаратных проверок (gates) из 14.6 выполнена; ни одна не записана как
> пройденная полностью. Библиотека для zigpy
> ([`faronov/zigpy-zrhp`](https://github.com/faronov/zigpy-zrhp)) проверена
> на векторах, на Python-симуляторе NCP и на Rust NCP на хосте (12.1.1), а
> также на H2 NCP платы Thread BR (2026-11-20: запуск в существующей сети,
> подключение и опрос (interview) устройства, отчёты, бэкап, бесшовное
> возобновление после `SYS_RESET`; замечания Z11–Z14). Адаптер для
> zigbee-herdsman
> ([`faronov/zigbee-herdsman`](https://github.com/faronov/zigbee-herdsman/tree/zrhp),
> ветка `zrhp`) проверен на векторах, на программируемом NCP, на
> Rust-симуляторе NCP и в Zigbee2MQTT поверх этого симулятора (12.3.1), но
> ещё не на железе. Встроенный хаб
> [`faronov/zigbee-rs-hub`](https://github.com/faronov/zigbee-rs-hub)
> существует и сам описывает свой статус; адаптера на Go (12.2) пока нет.
> Раскладки байтов нормативны для v1. Эталонные векторы в
> [`host-protocol-vectors/`](host-protocol-vectors/generate.py) генерируются
> из этих раскладок небольшим скриптом на Python. Скрипт — генератор
> векторов, а не реализация.

ZRHP (zigbee-rs Host Protocol) соединяет хост с сетевым сопроцессором
(Network Co-Processor, NCP) на zigbee-rs. На NCP работает полный координатор
Zigbee PRO, Trust Center (центр доверия) и комбинированный узел Green Power
(proxy + sink). Большие таблицы хранит хост.

Поддерживаемые хосты:

- **Хосты настольного класса:** Home Assistant через zigpy, Go Zigbee hub и
  Zigbee2MQTT через zigbee-herdsman.
- **Встроенный хост:** хаб на Rust `faronov/zigbee-rs-hub` на ESP32-S3
  платы Espressif Thread Border Router / Zigbee Gateway.

**Транспорты.** ZRHP определён только поверх USB-Serial-JTAG (CDC-ACM) и
UART, включая UART S3↔H2 на этой плате. Сетевого транспорта в ZRHP нет.
Если хаб предоставляет сетевой API (например, WebSocket JSON API встроенного
хаба), то это API уровня хаба вне этой спецификации.

Содержание:

1. [Цели и не-цели](#1-цели-и-не-цели)
2. [Предшественники и что мы у них берём](#2-предшественники-и-что-мы-у-них-берём)
3. [Архитектура, владение состоянием и профили хостов](#3-архитектура-владение-состоянием-и-профили-хостов)
4. [Транспорты](#4-транспорты)
5. [Канальный уровень](#5-канальный-уровень)
6. [Уровень сообщений](#6-уровень-сообщений)
7. [Набор команд v1](#7-набор-команд-v1)
8. [Гибридный протокол таблиц](#8-гибридный-протокол-таблиц)
9. [Бэкап, восстановление и Open Coordinator Backup](#9-бэкап-восстановление-и-open-coordinator-backup)
10. [Модель производительности](#10-модель-производительности)
11. [Первая цель: ESP32-H2 / ESP32-C6](#11-первая-цель-esp32-h2--esp32-c6)
12. [Интеграция с хостами](#12-интеграция-с-хостами)
13. [Безопасность канала с хостом](#13-безопасность-канала-с-хостом)
14. [План тестирования](#14-план-тестирования)
15. [Работы по реализации и контрольные проверки](#15-работы-по-реализации-и-контрольные-проверки)
16. [Решения (2026-11-18) и новые открытые вопросы](#16-решения-2026-11-18-и-новые-открытые-вопросы)
17. [Ссылки](#17-ссылки)

Все многобайтовые целые — **little-endian**. IEEE-адреса передаются в
эфирном порядке: младший байт первым, ровно как в MAC-заголовке. Ключи
передаются как 16 байт, подаваемых в AES, в порядке, который выдаёт
`KeyData.serialize()` в zigpy. `u8`/`u16`/`u32`/`u64` — беззнаковые, `i8` —
в дополнительном коде, `[N]` — массив байтов фиксированной длины.

---

## 1. Цели и не-цели

### Цели

| # | Цель | Как достигается |
|---|---|---|
| G1 | Обнаружение искажений и быстрое восстановление | COBS с ресинхронизацией на `0x00`, CRC-32C (HD=6), немедленный NAK |
| G2 | Скорость в больших сетях | Selective-repeat ARQ с окном 8–32, 16-битные TID, пакетирование |
| G3 | Нет head-of-line блокировки | Endpoint’ы со своим порядком и кредитами |
| G4 | Никаких молчаливых потерь | Кредиты; перегрузка — явный `BUSY`/`REJECT` или учтённый сброс |
| G5 | Любая сторона может перезагрузиться | Cookie, эпоха сессии, идемпотентные повторы, счётчики без повторов |
| G6 | 1000+ устройств на чипе с десятками КиБ RAM | Стек на чипе, большие таблицы на хосте, подкачка (paging) |
| G7 | Бэкапы и миграции HA | Экспорт/импорт OCB v1, миграция с EZSP, ZNP, ZBOSS, deCONZ |
| G8 | Одна эталонная реализация | Крейт `zigbee-zrhp`; Rust, Go, Python, TypeScript проходят одни JSON-векторы |
| G9 | Встроенные хосты — полноправные | Ограниченные буферы, без JSON в протоколе, минимум ресурсов (3.3) |

### Не-цели (v1)

Нет Zigbee-стека на хосте (это не RCP: MAC…BDB, безопасность и Trust Center
на чипе); нет совместимости «по проводу» с EZSP, ZNP, ZBOSS NCP, deCONZ
(только на уровне бэкапа OCB); нет сетевого транспорта; нет шифрования
канала (см. 13); нет ZDO loopback (7.4); нет Touchlink и inter-PAN; нет
нескольких сетей на NCP; нет спящего NCP; NCP — всегда координатор с
централизованной безопасностью и Trust Center.

### Терминология

| Термин | Значение |
|---|---|
| NCP | Чип с zigbee-rs: координатор, Trust Center, GP combo |
| Хост | zigpy, Go hub, zigbee-herdsman или встроенный Rust-хаб |
| Кадр (frame) | Единица канального уровня, ограниченная COBS |
| Сообщение | Запрос, ответ или событие внутри кадра DATA |
| Endpoint (канальный) | Мультиплексированная полоса (`SYSTEM`, `ZIGBEE`, …), не Zigbee endpoint |
| Cookie | Случайное 32-битное значение каждой загрузки NCP или открытия порта хостом |
| Эпоха (epoch) | 8-битная метка сессии из обоих cookie |
| Резервирование | Долговременная граница исходящего счётчика кадров (`FRAME_COUNTER_RESERVATION_SIZE` = `0x400`) |

---

## 2. Предшественники и что мы у них берём

Сравниваются ASH + EZSP, ZBOSS NCP LL, TI MT/ZNP, deCONZ serial, Spinel и
Silicon Labs CPC ([таблица](host-protocol.md#2-prior-art-and-what-we-take)).
ZRHP v1: **COBS с разделителем `0x00`**, **CRC-32C**, **selective repeat с
окном 8–32, SACK и немедленным NAK**, **16-битные TID и пакетирование**,
**6 endpoint’ов с собственным порядком и кредитами**. Взято: из ASH — явный
сброс сессии, NAK и адаптивный таймер (без byte stuffing и окна 1–7); из
EZSP/ZBOSS — двухфазная отправка и события-callback’и (без
последовательного выполнения команд); из MT/ZNP — деление на запрос, ответ
и событие; из deCONZ — «свободные слоты», обобщённые до кредитов; из Spinel
— отделение фрейминга от семантики; из CPC — endpoint’ы в одном канале.
CRC-32C снижает долю необнаруженных ошибок с ~2⁻¹⁶ до 2⁻³² (5.14).

---

## 3. Архитектура, владение состоянием и профили хостов

```text
 Host (zigpy / Go hub / herdsman / zigbee-rs-hub)   NCP (zigbee-rs)
+--------------------------------+            +--------------------------------------+
| ControllerApplication / Adapter|            | ncp-coordinator app (new)            |
|   device DB (authoritative)    |            |   command dispatch, host-endpoint    |
|   link-key store (all devices) |  ZRHP msgs |   table, indication/confirm queues   |
|   FC checkpoint log            |<==========>| TrustCenterCoordinatorApp + GP combo |
|   group/binding mirrors        |            |   zigbee-runtime (ZigbeeNode)        |
|   OCB export/import            |            |   BDB -> ZDO/APS -> NWK -> MAC       |
+--------------------------------+            |   host-backed caches (new)           |
| zigbee-zrhp (Rust) or a Go/Py/ |  bytes     | zigbee-zrhp (shared Rust, no_std)    |
| TS port; serial: USJ / UART    |<==========>| transport: USB-Serial-JTAG / UART    |
+--------------------------------+            +--------------------------------------+
```

Размещение: протокол — крейт `zigbee-zrhp` (`no_std`, фичи `alloc`/`std`,
зависит только от `heapless` и `zigbee-types`); приложение NCP —
`apps/ncp-coordinator/`; продукт ESP32-H2 NCP — `products/esp32-zigbee-ncp/`;
транспорты — в HAL чипа через `embedded-io(-async)`; настольные утилиты —
`tools/zrhp/`; встроенный хаб — отдельный репозиторий
`faronov/zigbee-rs-hub`; адаптеры хостов — порты `zigbee-zrhp`, сверенные с
векторами. Крейт протокола не зависит от плат, продуктов, SDK вендоров и
логирования. [Таблица](host-protocol.md#3-architecture-state-ownership-and-host-profiles).

### 3.1 Владение состоянием (кратко)

NCP владеет NIB, IEEE координатора, сетевыми ключами, исходящими
счётчиками NWK и **единым глобальным счётчиком APS** (8.4), TCLK и
политикой TC, таблицами соседей, маршрутов и детей, GP Proxy и **Sink
Table**. Хост владеет **базой устройств**, **ключами устройств с входящими
порогами APS** и **source routes**; у NCP — их чистые кэши. Журнал
контрольных точек счётчиков на хосте служит нижней границей.
[Таблица](host-protocol.md#31-state-ownership-summary).

### 3.2 Репозиторий и имена

Протокол — ZRHP; крейт — `zigbee-zrhp`; пакет Python — `zigpy-zrhp` (тип
радио `zrhp`, GP-хук в форке `faronov/zigpy`); адаптер Go — `adapter/zrhp`;
адаптер zigbee-herdsman — `zrhp`; встроенный хаб — `faronov/zigbee-rs-hub`.
WebSocket JSON API хаба — не часть ZRHP.

### 3.3 Профили хостов

**Настольный (D):** zigpy, Go hub, zigbee-herdsman; USJ или UART через мост
(921 600, RTS/CTS); окно приёма 32; хранилище SQLite или файл.
**Встроенный (E):** `zigbee-rs-hub` на ESP32-S3 (8 или 4 МБ flash, 2 МБ
PSRAM); UART платы к H2; окно 8 (16 с PSRAM); журнал в сыром разделе flash.
[Таблица](host-protocol.md#33-host-profiles).

**Правила для любого хоста:** приём — буфер COBS 656 байт + `rx_window` ×
652 байт, минимальное окно **4**; `rx_mtu` = **640**, сборка не нужна;
передача — до `min(peer rx_window, local TX buffers)` кадров; NCP требует
не больше одного запроса хоста в полёте; запросы NCP ограничены
`max_ncp_requests` (по умолчанию 8); **никакого JSON и разбора текста в
протоколе**; монотонные миллисекундные часы; ответ на `TBL_LOOKUP` — за
250 мс.

### 3.4 Бюджет встроенного хоста (ESP32-S3 на плате Thread BR)

Канал ZRHP — ≈ 11,1 КБ SRAM; **2 000 устройств ≈ 128 КиБ PSRAM** (64 байт на
устройство); хранилище — журнал 128 КиБ. Flash S3 (решение N9): **8 МБ —
продукт** с двумя слотами по 3 МиБ (A/B OTA), **4 МБ — раскладка для
разработки** без OTA. **S3 не хранит образы NCP** (N6).
[Подробнее](host-protocol.md#34-embedded-host-budget-esp32-s3-on-the-thread-br-board).

### 3.5 Сборка NCP на платформе

Образы NCP используют общие `ncp_coordinator_app::{setup, serve}`: продукт
реализует `setup::CoordinatorParts` (радио, журналы), корень композиции
даёт память в `setup::CoordinatorSlots`, `setup::compose` строит
координатор на месте, `serve::NcpLoop::run` крутит цикл с
`serve::NcpHooks`. Библиотека ничего не выделяет. Хост в том же образе
использует канал в памяти, а `setup::compose_scoped` позволяет пересобрать
композицию после `SYS_RESET`.
[Подробнее](host-protocol.md#35-composing-an-ncp-on-a-platform).

## 4. Транспорты

Нужен полнодуплексный упорядоченный поток байтов без гарантии целостности
(байты не переупорядочиваются — на этом строится вывод о потерях, 5.6).
Транспортов ровно два: USB-Serial-JTAG CDC-ACM и UART.

### 4.1 UART

8N1, по умолчанию **921 600 бод с RTS/CTS** (мост USB-UART, плата Thread BR
— решение N10, SONOFF ZBBridge-PR2 — N11). Скорости 460 800 … 3 000 000 с
учётом 4.4, без автоопределения; смена — `SYS_SET_UART`, не сохраняется.
Без RTS/CTS обе стороны обязаны принимать через DMA или IRAM-прерывание в
кольцо ≥ `rx_window × 656` байт, в том числе во время записи flash.
XON/XOFF не используется. Ошибка линии обрабатывается как ошибка CRC (NAK,
`nbad`, при переполнении FIFO — `rx_overflow`). Измеренный максимум H2 —
gate H2. [Подробнее](host-protocol.md#41-uart).

### 4.2 USB CDC-ACM (USB-Serial-JTAG)

Обычный порт CDC-ACM; line coding игнорируется, RTS/CTS нет, управление
потоком — только USB NAK (раздел 11).

### 4.3 Будущие транспорты (расширения, не v1)

USB vendor bulk (без COBS, CRC-32C остаётся) и SPI + INT для встроенного
хоста. Сетевой транспорт не планируется.

### 4.4 Максимальная безопасная скорость UART

| Конфигурация | Максимум |
|---|---|
| RTS/CTS с обеих сторон | 2 000 000 на H2 (3 M после gate H2); 3 000 000 на C6 |
| Без RTS/CTS, приём DMA/IRAM с обеих сторон | 921 600 (gate H8: `rx_overflow = 0` при записи flash) |
| Без RTS/CTS, хотя бы одна сторона без DMA/IRAM | 460 800, потери чинит ARQ |

---

## 5. Канальный уровень

### 5.1 Фрейминг COBS

Кадр кодируется COBS (минимальная форма) и завершается `0x00`; перед кадром
после простоя ≥ 100 мс или открытия порта шлётся лишний `0x00`. Кадр
длиннее 656 байт на проводе, с неверным кодом COBS, длиной или CRC
отбрасывается (`rx_bad_frame`, `nbad`). Максимум на проводе — **656 байт**,
минимум — 14. [Подробнее](host-protocol.md#51-cobs-framing).

### 5.2 Раскладка кадра (после декодирования)

| Смещение | Размер | Поле | Описание |
|---:|---:|---|---|
| 0 | 1 | `ctrl` | биты 7–6 `version` (= 1); бит 5 `POLL`; бит 4 `RETX`; биты 3–0 `type` |
| 1 | 1 | `epoch` | Метка сессии (5.5); `0` только в кадрах RESET |
| 2 | 1 | `endpoint` | Канальный endpoint (5.10); `0` вне DATA |
| 3 | 1 | `seq` | Номер DATA-кадра (mod 256); иначе `0` |
| 4 | 1 | `ack` | Кумулятивное подтверждение: следующий ожидаемый `seq` DATA. В DATA/ACK/NAK/REJECT |
| 5 | 1 | `ep_seq` | Последовательность в endpoint (mod 256); иначе `0` |
| 6 | 2 | `len` | Длина полезной нагрузки, 0..640 |
| 8 | `len` | `payload` | Зависит от типа |
| 8+len | 4 | `crc` | CRC-32C по байтам `[0, 8+len)`, little-endian |

CRC-32C: полином `0x82F63B78` (отражённый), init и xorout `0xFFFFFFFF`,
`crc32c("123456789") = 0xE3069283`. Неизвестные версия или тип при верном
CRC получают REJECT `UNSUPPORTED`.

### 5.3 Типы кадров

| `type` | Имя | Нагрузка | Надёжный | Примечание |
|---:|---|---|---|---|
| 0 | `DATA` | Пакет сообщений (раздел 6) | да | Занимает слот окна и кредит endpoint’а |
| 1 | `ACK` | `AckBody` | нет | Периодический, отложенный, ответ на POLL, обновление кредитов |
| 2 | `NAK` | `AckBody` | нет | Сразу при разрыве или ошибке CRC |
| 3 | `RESET_REQ` | `ResetBody` | нет | `epoch = 0` |
| 4 | `RESET_ACK` | `ResetBody` | нет | `epoch = 0` |
| 5 | `REJECT` | `RejectBody` | нет | Явный отказ от одного DATA-кадра |
| 6–15 | резерв | — | — | Ответ REJECT `UNSUPPORTED` |

Тела: `AckBody` (`sack`, `nbad`, границы кредитов), `ResetBody` (cookie,
роль, окно, `rx_mtu` = 640, таймеры, начальные кредиты), `RejectBody`
(причины 1 `NO_CREDIT`, 2 `TOO_LONG`, 3 `UNKNOWN_ENDPOINT`, 4 `UNSUPPORTED`,
5 `WINDOW_VIOLATION`, 6 `STALE_EPOCH`, 7 `NOT_IN_SESSION`). REJECT с первыми
тремя причинами потребляет `seq`; сообщения кадра получают локальный
статус `LINK_REJECTED` и не повторяются. `WINDOW_VIOLATION` — ошибка пира,
ведёт к сбросу сессии. [Раскладки](host-protocol.md#53-frame-types).

### 5.4 Пример (из `link_frames.json`)

Закодированные `RESET_REQ` и `NAK` с байтами до и после COBS — в
[английском тексте](host-protocol.md#54-example-from-link_framesjson).

### 5.5 Рукопожатие сессии, cookie и эпоха

```text
epoch = 1 + crc32c(le32(host_cookie) || le32(ncp_cookie)) mod 255     (1..255)
```

Состояния `UNSYNCED`, `RESETTING`, `ESTABLISHED`. Стороны обмениваются
`RESET_REQ`/`RESET_ACK` (повтор каждые 200 мс с удвоением до 2 с). Новый
cookie пира — `PEER_RESTARTED`, прежний — `PEER_RESYNC`; в обоих случаях ARQ
сбрасывается, неподтверждённые сообщения получают `LINK_RESET`. Окно и MTU
берутся у пира, keepalive — минимум, link timeout —
`max(A, B, 3 × keepalive)`. Кадры с чужой эпохой отбрасываются. Первое
сообщение NCP в сессии — `EVT_NCP_READY`; первый запрос хоста —
`SYS_NEGOTIATE`. [Подробнее](host-protocol.md#55-session-handshake-cookies-and-epoch).

### 5.6 Отправитель ARQ

Новый кадр — только при месте в окне, кредите endpoint’а и не больше
`max(1, W/2)` слотов на `BULK` + `LOG` (S0). Потеря выводится из FIFO-порядка
по `ack`/`sack` и чинится сразу (S1), NAK с `nbad` вызывает повтор (S2),
потеря хвоста — RTO с `RETX | POLL` и удвоением (S3), после 10 повторов —
`LINK_FAILED` и сброс (S4). Управляющие кадры уходят раньше DATA, DATA
выдаётся при очереди передачи < `B_ack` = 256 байт (S6). RTO отсчитывается
от ухода кадра с линии и не ниже `RTO_floor`; хост за UART обязан сообщать
линку скорость. Повторы побайтно идентичны.
[Подробнее](host-protocol.md#56-arq-sender).

### 5.7 Получатель ARQ

R1 — по порядку: отложенный ACK; R2 — впереди: буфер и немедленный NAK; R3 —
дыра заполнена: ACK; R4 — дубликат: отбросить, ACK; R5 — вне окна: REJECT
`WINDOW_VIOLATION`; R6 — ошибка: NAK; R7 — `POLL`: ACK; R8 — освобождение
буфера сдвигает кредит; R9 — таймер ACK. Кадр endpoint’а доставляется по
своему `ep_seq`, не дожидаясь других endpoint’ов.
[Подробнее](host-protocol.md#57-arq-receiver).

### 5.8 Таймеры и значения по умолчанию

`T_byte = 10 / baud`, `T_frame_max = 656 · T_byte`. Для Python на нагруженных
хостах `RTO_min` можно поднять (например, до 45 мс).

| Таймер / константа | 460 800 | 921 600 | 2 M | 3 M | USJ | Диапазон |
|---|---:|---:|---:|---:|---:|---|
| `T_frame_max` | 14.2 ms | 7.1 ms | 3.3 ms | 2.2 ms | ≤ 11 ms | — |
| `ack_delay` | 2 ms | 1 ms | 1 ms | 0.5 ms | 1 ms | 0.2–5 ms |
| `RTO_min` | 25 ms | 25 ms | 25 ms | 25 ms | 25 ms | ≥ 10 ms |
| `RTO_floor` | 46.5 ms | 36.2 ms | 30.7 ms | 29.1 ms | 25 ms | — |
| `B_ack` | 256 B | ← | ← | ← | ← | — |
| `RTO_initial` | 100 ms | 100 ms | 100 ms | 100 ms | 100 ms | 20–1000 ms |
| `RTO_max` | 1000 ms | 1000 ms | 1000 ms | 1000 ms | 1000 ms | — |
| `N_retx_max` | 10 | 10 | 10 | 10 | 10 | 4–16 |
| `keepalive_ms` | 500 | 500 | 500 | 500 | 500 | 100–5000 |
| `link_timeout_ms` | 3000 | 3000 | 3000 | 3000 | 3000 | ≥ 3·keepalive |
| `reset_retry` | 200 ms → 2 s | ← | ← | ← | ← | — |
| Окно `W` | 16 (NCP rx), 8 (S3 host rx) | 16 (NCP rx), 32 (desktop host rx) | ← | ← | ← | 4–32 (рекомендуется 8–32) |

Все таймеры — на настоящих монотонных часах.

### 5.9 Нормативные трассы

`arq_scenarios.json` — трассы с метками в микросекундах; реализация на
виртуальных часах обязана выдать ровно те же кадры в те же моменты.

### 5.10 Endpoint’ы, приоритеты и кредиты

| ID | Имя | Что несёт | Приоритет | Начальный кредит от NCP / от хоста |
|---:|---|---|---|---|
| 0 | `LINK` | Не для DATA | — | — |
| 1 | `SYSTEM` | Сессия, согласование, конфигурация, сброс, диагностика | 1 (высший) | 4 / 4 |
| 2 | `ZIGBEE` | Сеть, данные, ZDO, безопасность, GP | 3 | 8 / 8 |
| 3 | `TABLES` | Подкачка таблиц (раздел 8) | 2 | 4 / 4 |
| 4 | `BULK` | Бэкап, восстановление, обновление прошивки NCP | 4 | 2 / 4 |
| 5 | `LOG` | Логи, захват пакетов (резерв) | 5 (низший) | 0 / 2 |
| 6–31 | резерв | — | — | — |
| 32–63 | экспериментальные / вендорские | — | — | — |

`TABLES` выше `ZIGBEE`: промах таблицы может блокировать защищённый кадр.
Кредит — один приёмный буфер пира; перегрузка команд — `BUSY` (ёмкость
`max_aps_inflight`, без вытеснения). **Ответы не теряются (Z1):** запрос
принимается, только если есть место под ответ (`host_response_bytes`).
[Подробнее](host-protocol.md#510-endpoints-priorities-and-credits).

### 5.11 Keepalive, отказ канала и восстановление

Без передачи `keepalive_ms` — `ACK | POLL`; без приёма `link_timeout_ms` —
`LINK_DOWN`, `LINK_RESET`, сброс. Падение канала **не** останавливает сеть
на NCP: индикации копятся (32), переполнение сообщается
`EVT_INDICATIONS_DROPPED`. [Подробнее](host-protocol.md#511-keepalive-link-failure-and-recovery).

### 5.12 Счётчики канала

Насыщающиеся `u32`; `DIAG_GET_COUNTERS` группа `0x01`: `0x0101`–`0x010D`
передача, `0x0111`–`0x011C` приём. [Список](host-protocol.md#512-link-counters).

### 5.13 Поведение при сбоях

Искажения чинятся NAK и повтором, потери — выводом S1 или RTO, дубликаты
подавляются, остановка чтения ведёт к явному `LINK_DOWN`, перезагрузка
пира — к `PEER_RESTARTED`. [Таблица](host-protocol.md#513-behaviour-under-faults).

### 5.14 Анализ необнаруженных ошибок

Покрываемая CRC длина — 648 байт = 5 184 бит ≤ 5 243 бит (граница HD 6), поэтому **любые
ошибки до 5 битов и пакеты до 32 бит обнаруживаются**; ложный приём мусора
с учётом структурных проверок оценивается около 2⁻⁵⁹ на кадр.
[Подробнее](host-protocol.md#514-undetected-error-analysis).

---

## 6. Уровень сообщений

### 6.1 Заголовок сообщения

Нагрузка DATA — конкатенация сообщений; сообщение не переходит через границу
кадра.

| Смещение | Размер | Поле | Описание |
|---:|---:|---|---|
| 0 | 1 | `flags` | биты 7–6 `kind`: 0 запрос, 1 ответ, 2 событие, 3 резерв; бит 5 `RETRY`; биты 4–0 резерв (0) |
| 1 | 2 | `msg_id` | ID команды или события (раздел 7) |
| 3 | 2 | `tid` | Запрос/ответ: ID транзакции; событие: последовательность событий endpoint’а |
| 5 | 2 | `len` | Длина нагрузки |
| 7 | `len` | `payload` | Зависит от команды |

Максимум — 633 байт нагрузки. Если длины не покрывают нагрузку точно,
отбрасывается весь кадр (`msg_bad_batch`, `EVT_PROTOCOL_ERROR`).

### 6.2 Виды сообщений и правила TID

TID — из собственного 16-битного счётчика каждой стороны (0 пропускается).
На каждый запрос — ровно один ответ с теми же `msg_id`/`tid` и `status`
первым байтом; молчание недопустимо. События не подтверждаются. Двухфазные
команды отвечают «принято», итог приходит событием с исходным TID.
[Подробнее](host-protocol.md#62-kinds-and-tid-rules).

### 6.3 Пакетирование

В кадр объединяются сообщения **одного endpoint’а** без изменения порядка.

### 6.4 Коды статуса (`u8`)

| Код | Имя | Смысл |
|---:|---|---|
| 0x00 | `SUCCESS` | Выполнено или принято (двухфазная команда) |
| 0x01 | `FAILURE` | Общая ошибка |
| 0x02 | `BUSY` | Очередь или ресурс заняты; ничего не сделано; повторить позже |
| 0x03 | `INVALID_PARAMETER` | Неверная или вне диапазона нагрузка |
| 0x04 | `UNSUPPORTED_COMMAND` | Неизвестный `msg_id` или нет возможности |
| 0x05 | `INVALID_STATE` | Сейчас нельзя (нет согласования, сеть не поднята, идёт восстановление) |
| 0x06 | `NOT_FOUND` | Неизвестная запись |
| 0x07 | `NO_SPACE` | Таблица заполнена |
| 0x08 | `TIMEOUT` | Истёк внутренний срок |
| 0x09 | `LINK_RESET` | **Только локально на хосте:** сессия сброшена до ответа |
| 0x0A | `ACCESS_DENIED` | Запрещено политикой |
| 0x0B | `NOT_FORMED` | Нет сети в NV |
| 0x0C | `ALREADY_EXISTS` | Дубликат записи |
| 0x0D | `STORAGE_ERROR` | Ошибка записи NV; состояние не изменено |
| 0x0E | `SECURITY_ERROR` | Нарушено правило ключа, счётчика или аутентификации |
| 0x0F | `VERSION_MISMATCH` | Нет общей мажорной версии |
| 0x10 | `IN_PROGRESS` | Уже идёт эксклюзивная операция того же рода |
| 0x11 | `TOO_LARGE` | Превышен лимит NCP (например, ASDU) |
| 0x12 | `WRONG_ENDPOINT` | Команда не на своём endpoint’е |
| 0x13 | `CONFLICT` | Запись хоста конфликтует с более новой грязной записью NCP (8.3) |
| 0x14 | `ABORTED` | Отменено сбросом, выходом из сети или восстановлением |
| 0x15 | `LINK_REJECTED` | **Только локально на хосте:** несущий кадр получил REJECT (5.3) |

Результаты Zigbee передаются отдельно как `zb_status` (сырые коды, например
`0xA7` APS NO_ACK, `0xE9` MAC NO_ACK, `0xD0` ROUTE_DISCOVERY_FAILED).

### 6.5 Повторы и идемпотентность

После `PEER_RESYNC` запрос с исходом `LINK_RESET` МОЖНО повторить с тем же
`tid` и флагом `RETRY`: NCP хранит кэш 64 последних результатов и не
выполняет запрос повторно. После `PEER_RESTARTED` кэша нет — доставка
неизвестна (в zigpy `DeliveryError`).

### 6.6 Версии и возможности

`SYS_NEGOTIATE` выбирает **мажорную** версию; **минорные** только добавляют
ID и поля в конце (лишние байты игнорируются). Раскладки `RESET_*`,
`SYS_NEGOTIATE` и `EVT_NCP_READY` заморожены. Биты возможностей `u64` (0–27,
например `KEY_EXPORT`, `HOST_BACKED_TABLES`, `GREEN_POWER_SINK`,
`INSTALL_KEYS`) и ёмкости `{u8 id, u32 value}` (ID 1–22) —
[в таблицах](host-protocol.md#66-versioning-and-capabilities).

### 6.7 Назначение endpoint’ов

Распределение **окончательно для v1**; на чужом endpoint’е —
`WRONG_ENDPOINT`. SYSTEM `0x00xx` и DIAG `0x07xx` → 1 `SYSTEM`; NETWORK
`0x01xx`, DATA `0x02xx`, ZDO `0x03xx`, SECURITY `0x04xx`, GREEN POWER
`0x0Axx` → 2 `ZIGBEE`; TABLES `0x05xx` → 3 `TABLES`; BACKUP `0x06xx` и
FIRMWARE `0x08xx` → 4 `BULK`; LOG `0x09xx` → 5 `LOG`; экспериментальные
`0xF0xx`–`0xFFxx` → ≥ 32. Младший байт `0x00`–`0x7F` — запросы,
`0x80`–`0xFF` — события.

---

## 7. Набор команд v1

Раскладки нагрузок и соответствие рантайму (E/P/N) — в
[английском тексте](host-protocol.md#7-command-set-v1). Ответ всегда
начинается со `status`.

### 7.1 SYSTEM (`0x00xx`, endpoint 1)

| ID | Имя | Назначение |
|---|---|---|
| `0x0001` | `SYS_NEGOTIATE` | Версия, возможности, ёмкости, `fw`, `build_id`, `chip` |
| `0x0002` | `SYS_GET_INFO` | IEEE, чип, flash, транспорт, плата, продукт |
| `0x0003` | `SYS_RESET` | Перезагрузка, загрузчик, заводской сброс (слово "FRES") |
| `0x0004` | `SYS_GET_STATUS` | Состояние сети, uptime, очереди, флаги |
| `0x0005` | `SYS_SET_CONFIG` | Запись параметров |
| `0x0006` | `SYS_GET_CONFIG` | Чтение параметров |
| `0x0007` | `SYS_ECHO` | Эхо до 64 байт |
| `0x0008` | `SYS_SET_IEEE` | Переопределить IEEE (все `FF` — заводской) |
| `0x0009` | `SYS_SET_UART` | Скорость и управление потоком UART (не сохраняется) |
| `0x0080` | `EVT_NCP_READY` | Начало сессии: cookie, причина сброса, сеть, `table_epoch`, лимиты счётчиков |
| `0x0081` | `EVT_INDICATIONS_DROPPED` | Сброшенные индикации |
| `0x0082` | `EVT_FATAL` | Перед намеренным сбросом |
| `0x0083` | `EVT_PROTOCOL_ERROR` | Ошибка протокола |

Параметры `0x0001`–`0x000D` (очереди, таймауты, `log_level`, PTA,
`child_poll_interval_ms`, `tc_require_key_exchange`, `concentrator`) — в
[таблице](host-protocol.md#71-system-0x00xx-endpoint-1). **`SYS_SET_UART`:**
ответ на старой скорости, переключение через `apply_delay_ms`, новый
`RESET_REQ` (`PEER_RESYNC`); без кадров 3 с NCP возвращает прежнюю
скорость.

### 7.2 NETWORK (`0x01xx`, endpoint 2)

| ID | Имя | Назначение |
|---|---|---|
| `0x0101` | `NWK_INIT` | Поднять сохранённую сеть с нижними границами счётчиков |
| `0x0102` | `NWK_FORM` | Создать сеть |
| `0x0103` | `NWK_LEAVE_RESET` | Стереть сеть локально (бит 2 — с NWK Leave) |
| `0x0104` | `NWK_GET_INFO` | Параметры сети |
| `0x0105` | `NWK_PERMIT_JOIN` | Разрешить подключение (бит 1 — только install code) |
| `0x0106` | `NWK_ENERGY_SCAN` | Энергосканирование |
| `0x0107` | `NWK_CHANGE_CHANNEL` | Смена канала |
| `0x0108` | `NWK_SET_TX_POWER` | Мощность на антенне, ответ `applied_dbm` |
| `0x0109` | `NWK_CONCENTRATOR` | Режим many-to-one концентратора |
| `0x010A` | `NWK_ACTIVE_SCAN` | Активное сканирование (синхронно) |
| `0x010B` | `NWK_ADD_ENDPOINT` | Endpoint хоста в ZDO (до 8) |
| `0x010C` | `NWK_SET_MANUFACTURER_CODE` | Код производителя |
| `0x010D` | `NWK_GROUP_MEMBERSHIP` | Группы APS endpoint’ов NCP |
| `0x010E` | `NWK_REMOVE_DEVICE` | Удалить устройство |
| `0x0180` | `EVT_NETWORK_STATE` | Состояние сети |
| `0x0181` | `EVT_DEVICE_JOINED` | Решение TC о подключении |
| `0x0182` | `EVT_DEVICE_AUTHORIZED` | Ключ доставлен / TCLK подтверждён |
| `0x0183` | `EVT_DEVICE_LEFT` | Устройство ушло или удалено |
| `0x0184` | `EVT_ADDRESS_CHANGED` | Смена NWK-адреса |
| `0x0185` | `EVT_ROUTE_RECORD` | Путь устройства (по подписке) |
| `0x0186` | `EVT_NWK_STATUS` | Network Status |
| `0x0187` | `EVT_PAN_ID_CONFLICT` | Конфликт PAN ID |
| `0x0188` | `EVT_PERMIT_JOIN_STATE` | Окно подключения NCP |
| `0x0189` | `EVT_CHANNEL_CHANGED` | Канал сменён |
| `0x018A` | `EVT_ENERGY_SCAN_RESULT` | Итог энергосканирования |
| `0x018B` | `EVT_SCAN_PROGRESS` | Прогресс сканирования |
| `0x018C` | `EVT_CHILD_POLL` | Ребёнок NCP опросил родителя (по подписке) |

Мощности и уровни — **на антенне**. `EVT_CHILD_POLL` (бит 25) и
`EVT_ROUTE_RECORD` (бит 26) приходят только по подписке через `host_caps`.
[Подробнее](host-protocol.md#72-network-0x01xx-endpoint-2).

### 7.3 DATA (`0x02xx`, endpoint 2)

| ID | Имя | Назначение |
|---|---|---|
| `0x0201` | `APS_DATA_REQUEST` | Отправить APS-кадр |
| `0x0280` | `EVT_APS_DATA_INDICATION` | Принятый APS-кадр |
| `0x0281` | `EVT_APS_DATA_CONFIRM` | Итог отправки (`zb_status` по R22) |

`SUCCESS` значит «в очереди», затем приходит confirm. С APS ACK confirm
ждёт ACK или `0xA7` NO_ACK; любой ненулевой `zb_status` — недоставка. Кадры
спящим детям NCP ждут следующего опроса (8–64 с, не дольше End Device
Timeout). [Подробнее](host-protocol.md#73-data-0x02xx-endpoint-2).

### 7.4 ZDO (`0x03xx`, endpoint 2)

ZDP идёт обычным `APS_DATA_REQUEST` (профиль 0). NCP сам отвечает на
обязательные запросы к себе и пересылает их с флагом `handled by NCP`.
**Loopback нет** (решение 10): вместо него `NWK_*`/`DIAG_*`. Единственная
команда — `0x0301` `ZDO_CONFIG`. [Подробнее](host-protocol.md#74-zdo-0x03xx-endpoint-2).

### 7.5 SECURITY (`0x04xx`, endpoint 2)

| ID | Имя | Назначение |
|---|---|---|
| `0x0401` | `SEC_GET_NETWORK_KEY` | Прочитать сетевой ключ |
| `0x0402` | `SEC_SET_TC_POLICY` | Политика TC (NCP: `UNSUPPORTED_COMMAND`) |
| `0x0403` | `SEC_ADD_INSTALL_CODE` | Ключ из install code (долговременно) |
| `0x0404` | `SEC_ADD_LINK_KEY` | Добавить link key (ключ канала) |
| `0x0405` | `SEC_REMOVE_LINK_KEY` | Удалить link key |
| `0x0406` | `SEC_ROTATE_NETWORK_KEY` | Смена сетевого ключа |
| `0x0407` | `SEC_GET_LINK_KEY` | Прочитать link key |
| `0x0408` | `SEC_GET_FRAME_COUNTERS` | Счётчики и лимиты |
| `0x0409` | `SEC_DERIVE_EZSP_KEY` | Хешированный TCLK EZSP для IEEE |
| `0x040A` | `SEC_LOCK_KEY_EXPORT` | Блокировка экспорта ключей ("LOCK") |
| `0x040B` | `SEC_SET_INSTALL_KEY` | Временный ключ допуска с TTL |
| `0x0480` | `EVT_LINK_KEY_UPDATED` | Ключ устройства изменился |
| `0x0481` | `EVT_KEY_FAILURE` | Ошибка ключа |
| `0x0482` | `EVT_NETWORK_KEY_SWITCHED` | Сетевой ключ переключён |
| `0x0483` | `EVT_FC_CHECKPOINT` | Резервирование счётчика зафиксировано |

Ключи допуска по install code (бит 27) живут только в RAM; окно «только
install code» — `NWK_PERMIT_JOIN` bit1 (коммерческое устройство — gate IK1).
Экспорт ключей включён по умолчанию. Хешированный TCLK EZSP — только для
миграции (N3, gate H5). Обмен ключами по умолчанию не обязателен (config
`0x000C`). Защищённый rejoin неизвестного устройства даёт лишь членство на
уровне сети. [Подробнее](host-protocol.md#75-security-0x04xx-endpoint-2).

### 7.6 TABLES (`0x05xx`, endpoint 3)

См. раздел 8.

### 7.7 BACKUP (`0x06xx`, endpoint 4)

См. раздел 9.

### 7.8 DIAG (`0x07xx`, endpoint 1)

| ID | Имя | Назначение |
|---|---|---|
| `0x0701` | `DIAG_GET_COUNTERS` | Счётчики групп |
| `0x0702` | `DIAG_RESET_COUNTERS` | Обнулить счётчики |
| `0x0703` | `DIAG_GET_NEIGHBORS` | Таблица соседей |
| `0x0704` | `DIAG_GET_ROUTES` | Таблица маршрутов |
| `0x0705` | `DIAG_GET_CHILDREN` | Дети NCP |
| `0x0706` | `DIAG_GET_SOURCE_ROUTES` | Source routes концентратора |

Группы счётчиков `0x01xx`–`0x08xx`: канал, MAC, NWK, APS, TC, таблицы,
очереди, GP. [Список](host-protocol.md#78-diag-0x07xx-endpoint-1).

### 7.9 FIRMWARE (`0x08xx`, endpoint 4)

| ID | Имя | Назначение |
|---|---|---|
| `0x0801` | `FW_BEGIN` | Начать загрузку образа |
| `0x0802` | `FW_WRITE` | Записать блок |
| `0x0803` | `FW_FINISH` | Проверить SHA-256 и подпись |
| `0x0804` | `FW_ACTIVATE` | Пробная загрузка |
| `0x0805` | `FW_CONFIRM` | Подтвердить образ |
| `0x0806` | `FW_ABORT` | Прервать |
| `0x0807` | `FW_GET_SLOTS` | Состояние слотов |

Запись идемпотентна; неподписанный образ — `ACCESS_DENIED`; без
`FW_CONFIRM` за пробное окно (10 мин) — откат; журналы NV не трогаются. У
ESP32-S31 `FW_*` пока `UNSUPPORTED_COMMAND`.

#### Путь через Gecko bootloader (NCP на EFR32MG24)

`FW_*` не реализован; хост входит в загрузчик (`SYS_RESET{mode 1}`),
загружает по XMODEM на 115 200 только GBL приложения с ZRHP-записью
(`tools/efr32-gbl`), отклоняя GBL загрузчика и Secure Engine, и сверяет
`build_id`. Журналы NV сохраняются, автоотката нет.
[Подробнее](host-protocol.md#gecko-bootloader-path-efr32mg24-ncps).

### 7.10 LOG (`0x09xx`, endpoint 5)

| ID | Имя | Назначение |
|---|---|---|
| `0x0901` | `LOG_CONFIG` | Уровень и модули |
| `0x0980` | `EVT_LOG_RECORD` | Запись UTF-8 ≤ 200 байт |
| `0x0981` | `EVT_LOG_DROPPED` | Потерянные записи |

Пересылка включается кредитом endpoint’у LOG; логи не отнимают ресурсы у
других endpoint’ов.

### 7.11 GREEN POWER (`0x0Axx`, endpoint 2)

NCP запускает GP combo: proxy, sink и (на H2) TempMaster
([Green Power](green-power.ru.md)); как координаторный NCP на железе не
проверено (gate H10). Один sink на сеть: 1 `NCP_SINK` (zigpy, встроенный
хаб) или 0 `HOST_SINK` (Go hub, zigbee-herdsman v1). `gpsSecurityLevel`
NCP — **0x00** (N1).

| ID | Имя | Назначение |
|---|---|---|
| `0x0A01` | `GP_SINK_CONFIG` | Режим и параметры sink |
| `0x0A02` | `GP_SET_SHARED_KEY` | Общий ключ GP |
| `0x0A03` | `GP_SINK_COMMISSIONING` | Режим ввода GPD |
| `0x0A04` | `GP_SINK_TABLE_READ` | Чтение Sink Table |
| `0x0A05` | `GP_SINK_TABLE_PUT` | Импорт в Sink Table |
| `0x0A06` | `GP_SINK_REMOVE` | Удалить GPD |
| `0x0A07` | `GP_PROXY_TABLE_READ` | Чтение Proxy Table |
| `0x0A08` | `GP_PAIRING_CONFIGURATION` | Pairing Configuration удалённому sink |
| `0x0A09` | `GP_SEND_PAIRING` | GP Pairing удалённым proxy |
| `0x0A0A` | `GP_TRANSLATION_UPDATE` | Обновить чужую Translation Table |
| `0x0A0B` | `GP_TRANSLATION_REQUEST` | Запросить чужую Translation Table |
| `0x0A0C` | `GP_REMOTE_SINK_TABLE_REQUEST` | Запросить чужую Sink Table |
| `0x0A0D` | `GP_REMOTE_PROXY_TABLE_REQUEST` | Запросить чужую Proxy Table |
| `0x0A80` | `EVT_GP_FRAME` | Принятый sink’ом кадр GPD |
| `0x0A81` | `EVT_GP_COMMISSIONING` | Режим ввода начат/завершён |
| `0x0A82` | `EVT_GP_COMMISSIONED` | GPD введён |
| `0x0A83` | `EVT_GP_COMMISSIONING_FAILED` | Ввод не удался |
| `0x0A84` | `EVT_GP_DECOMMISSIONED` | GPD выведен |
| `0x0A85` | `EVT_GP_REMOTE_STATUS` | Default Response удалённой стороны |
| `0x0A86` | `EVT_GP_REMOTE_SINK_TABLE` | Ответ: Sink Table |
| `0x0A87` | `EVT_GP_REMOTE_PROXY_TABLE` | Ответ: Proxy Table |
| `0x0A88` | `EVT_GP_REMOTE_TRANSLATION_TABLE` | Ответ: Translation Table |
| `0x0A89` | `EVT_GP_APP_DESCRIPTION` | Дескрипторы Application Description |

Удалённый провижининг (`0x0A08`–`0x0A0D`) двухфазный. В `NCP_SINK` zigpy
работает **теневым sink’ом**: GP-передачи zigpy поглощаются, NCP отклоняет
их `CONFLICT`. [Подробнее](host-protocol.md#711-green-power-0x0axx-endpoint-2).

---

## 8. Гибридный протокол таблиц

### 8.1 Принцип, автономный режим и автоматическая подкачка

NCP работает с **ограниченными кэшами**, хост хранит **полные таблицы**.
Потеря данных хоста может стоить доступности, но не безопасности: счётчики
(NWK и **глобальный APS**) живут только на NCP, хост даёт лишь нижние
границы, грязная запись не вытесняется. Режим выбирает NCP (решение 4):
**автономный** (по умолчанию, всё помещается в кэш — 256 на H2),
**подкачка** (кэш полон и хост установил `HOST_TABLES`) или отказ новому
устройству без `HOST_TABLES`.
[Подробнее](host-protocol.md#81-principle-standalone-mode-and-automatic-paging).

### 8.2 Подробное размещение

Кэши NCP: адреса (512), TC-устройства с ключами (256, в журнале), дети
(64, не подкачиваются), source routes (128). Полные копии — на хосте.
[Таблица](host-protocol.md#82-detailed-placement).

### 8.3 Модель кэша и инварианты

Запись несёт `rev`, `dirty`, `pinned`; вытесняются LRU чистые. **I1** —
любой используемый ключ всегда долговременен; **I2** — счётчики только ниже
сохранённого лимита и только растут; **I3** — входящий порог APS сохранён
до принятия кадра; **I4** — устаревший `rev` игнорируется, push в грязную
запись — `CONFLICT`; **I5** — `TBL_INVALIDATE` удаляет даже грязную запись.
[Подробнее](host-protocol.md#83-cache-model-and-invariants).

### 8.4 Счётчики кадров и ключи

Счётчики NWK и APS резервируются блоками `fc_stride = 0x400`, каждая
фиксация — `EVT_FC_CHECKPOINT`. Хост сохраняет хотя бы каждую восьмую точку
и передаёт в `NWK_INIT` `last_logged_limit + 9 × fc_stride`; NCP берёт
максимум. Хост не восстанавливает сеть, пока подключён старый адаптер.
[Подробнее](host-protocol.md#84-frame-counters-and-keys).

### 8.5 Команды TABLES (`0x05xx`, endpoint 3)

ID таблиц = типы записей (9.3): `0x05` DEVICE, `0x08` SOURCE_ROUTE, `0x09`
GP_PROXY, `0x0B` GP_SINK (только чтение), `0x0D` APS_GROUP (только чтение).

| ID | Имя | Направление | Назначение |
|---|---|---|---|
| `0x0501` | `TBL_LOOKUP` | NCP → хост | Найти запись по IEEE или NWK |
| `0x0502` | `TBL_WRITEBACK` | NCP → хост | Записать NEW/UPDATE/EVICT/DELETE; `SUCCESS` только после долговременной фиксации |
| `0x0503` | `TBL_PUSH` | хост → NCP | Загрузить записи (pin, force) |
| `0x0504` | `TBL_INVALIDATE` | хост → NCP | Удалить запись |
| `0x0505` | `TBL_SYNC` | хост → NCP | Сверка эпох и `rev`, повтор грязных writeback |
| `0x0506` | `TBL_READ` | хост → NCP | Постраничное чтение таблицы |
| `0x0507` | `TBL_STATS` | хост → NCP | Ёмкость, заполнение, промахи |
| `0x0580` | `EVT_TBL_EPOCH_CHANGED` | NCP → хост | Таблицы стёрты или заменены |
| `0x0581` | `EVT_TBL_PAGING` | NCP → хост | Подкачка включена/выключена |

`table_epoch` меняется при стирании или замене таблиц; хост со старым
снимком распознаётся по `host_max_rev < host_acked_rev`.
[Раскладки](host-protocol.md#85-tables-commands-0x05xx-endpoint-3).

### 8.6 Обработка промахов (только в режиме подкачки)

Незакэшированный ключ или адрес — `TBL_LOOKUP` с таймаутом; новый ключ —
`TBL_WRITEBACK` `NEW`; кэш из грязных записей — отказ подключению.
[Таблица](host-protocol.md#86-miss-handling-paging-mode-only).

### 8.7 Согласованность после перезагрузок

NCP восстанавливается из журналов, хост — через `TBL_SYNC`; стёртый NV или
новая эпоха — восстановление из бэкапа; прерванное восстановление
откатывается. [Таблица](host-protocol.md#87-consistency-after-reboots).

### 8.8 Обязанности хоста по хранению

Хост с `HOST_TABLES` фиксирует writeback долговременно до `SUCCESS`, ведёт
журнал контрольных точек и не блокирует TABLES. Биты `host_caps`: 0
`HOST_TABLES`, 1 `FC_CHECKPOINTS`, 2 `RETRY_CACHE`, 3 `GP_SHADOW`, 4
`CHILD_POLL_EVENTS`, 5 `ROUTE_RECORD_EVENTS`.

### 8.9 Бюджет ESP32-H2 NCP (решение 9)

RAM приложения H2 — 258 000 байт; измерено `.bss` 192 216 + `.data` 6 308,
на стек — 56 160 байт. `max_children = 64`, журналы NV — 136 КиБ, два
слота приложения на 2 и 4 МБ. Компактный уровень (CC2652P7) — см.
[CC26x2](../platform-guides/cc26x2.ru.md). Стековый gate — оценка по прямым
вызовам, а не измерение во время работы (измеренная закраска стека NCP
nRF52840 — в [руководстве по nRF](../platform-guides/nrf.ru.md)). [Подробнее](host-protocol.md#89-esp32-h2-ncp-budget-decision-9).

---

## 9. Бэкап, восстановление и Open Coordinator Backup

### 9.1 Цель совместимости

Хосты импортируют и экспортируют **OCB** (`metadata.format =
"zigpy/open-coordinator-backup"`, `version = 1`): адреса — big-endian hex,
ключи — в порядке байтов ключа. Импорт терпит отклонения Z2M (нет ведущих
нулей, нет TCLK со счётчиком) и других стеков.
[Таблица](host-protocol.md#91-compatibility-target).

### 9.2 Отображение полей (гибридное разделение)

Счётчики экспортируются как **долговременные лимиты**, маршруты
игнорируются, чужие `stack_specific` проходят без изменений; хосты ZRHP
пишут `stack_specific.zigbee_rs` (лимиты, эпоха, GP-таблицы, группы).
[Таблица](host-protocol.md#92-field-mapping-hybrid-split).

### 9.3 Записи (общие для BACKUP и TABLES)

TLV `u8 type, u16 len, value`: `0x01` `NODE` … `0x0D` `APS_GROUP`, `0xFF`
`END` (число записей + CRC-32C). `tx_counter` в `DEVICE` информационный.
[Раскладки](host-protocol.md#93-records-shared-by-backup-and-tables).

### 9.4 Команды восстановления (импорт)

| ID | Имя | Назначение |
|---|---|---|
| `0x0611` | `BKP_RESTORE_BEGIN` | Открыть область подготовки (флаги: смена IEEE, запуск сети; запасы счётчиков) |
| `0x0612` | `BKP_RESTORE_PUT` | Передать записи; последний PUT кончается `END` |
| `0x0613` | `BKP_RESTORE_COMMIT` | Атомарно применить; вернуть стартовые значения счётчиков |
| `0x0614` | `BKP_RESTORE_ABORT` | Отменить |

Прежняя сеть работает до `COMMIT`; `COMMIT` атомарен и вычисляет старт
счётчиков как максимум из бэкапа плюс запас (zigpy: 0 / 10 000; Go hub:
10 000 / 10 000; без счётчика TCLK — `aps_margin = 2²⁰`).
[Подробнее](host-protocol.md#94-restore-import-commands).

### 9.5 Команды экспорта

| ID | Имя | Назначение |
|---|---|---|
| `0x0601` | `BKP_EXPORT_BEGIN` | Начать экспорт |
| `0x0602` | `BKP_EXPORT_READ` | Прочитать порцию записей |
| `0x0603` | `BKP_EXPORT_END` | Завершить |

Нужна поднятая сеть; одна транзакция за раз; без ключей бэкап
**неполный**. [Подробнее](host-protocol.md#95-export-commands).

### 9.6 Миграция

#### EZSP (Home Assistant Connect ZBT-1) → zigbee-rs ESP32-H2

Прошить NCP, запустить миграцию в ZHA, **отключить ZBT-1**, выбрать радио
zigbee-rs. [Шаги](host-protocol.md#ezsp-home-assistant-connect-zbt-1--zigbee-rs-esp32-h2).

#### zigbee-rs → EZSP (ZBT-1)

Бэкап через zigpy, замена адаптера, запись bellows; ограничения — IEEE и
размер таблиц EZSP. [Подробнее](host-protocol.md#zigbee-rs--ezsp-zbt-1).

#### Другие источники

ZNP, deCONZ, ZBOSS, Z2M, встроенный хаб — [таблица](host-protocol.md#other-sources).

### 9.7 Вектор полного цикла

`ocb_roundtrip.json` и `ocb_z2m_import.json` — восстановление и повторный
экспорт с проверкой счётчиков и CRC. [Подробнее](host-protocol.md#97-round-trip-vector).

---

## 10. Модель производительности

### 10.1 Размеры сообщений и кадров

Отчёт ZCL как индикация — 49 байт (63 на проводе одним кадром, 50,2 в
пакете); ACK/NAK — 20 байт. [Таблица](host-protocol.md#101-message-and-frame-sizes).

### 10.2 Пропускная способность канала (в одну сторону, сообщений/с)

921 600 бод — 1 463 индикации/с без пакетирования и 1 835 с ним; 3 Мбод —
4 762 / 5 972; USJ в худшем случае — ≈ 1 016 / 1 274 (USJ на H2/C6 не
измерен). [Таблица](host-protocol.md#102-link-capacity-one-direction-messagess).

### 10.3 Узкое место — радио

Не больше **≈ 228 кадров/с на канал**; даже 460 800 бод дают более чем
трёхкратный запас. От ZRHP нужны низкая задержка при параллельных запросах,
поглощение всплесков, фоновые bulk-передачи и быстрая подкачка.
[Подробнее](host-protocol.md#103-the-radio-is-the-bottleneck).

### 10.4 Бюджет задержки (запрос хоста → NCP → первая передача)

«Принято» — ≈ 0,5–3 мс, confirm без APS ACK — ≈ 4–11 мс, с APS ACK через
2–4 хопа — 20–200 мс. [Таблица](host-protocol.md#104-latency-budget-host-request--ncp--first-transmission).

### 10.5 Как окно и пакетирование скрывают задержку хоста

Пропускная способность не зависит от RTT, пока `W × MTU ≥ rate × RTT`;
stop-and-wait ограничил бы хост 70–300 командами/с.

---

## 11. Первая цель: ESP32-H2 / ESP32-C6

### 11.1 Факты о USB-Serial-JTAG (USJ)

Один 64-байтный буфер на направление, только USB NAK; `RTS=1, DTR=0`
**сбрасывает чип**; блокирующий `write()` esp-hal может зависнуть.
[Подробнее](host-protocol.md#111-usb-serial-jtag-usj-facts).

### 11.2 Ограничения для NCP

Не блокировать стек на USB, отбрасывать остатки вывода ROM, логи только в
`LOG` (сборка падает при одновременном `esp-println` в jtag-serial),
кредиты вместо RTS/CTS. [Подробнее](host-protocol.md#112-constraints-these-impose-on-the-ncp).

### 11.3 Правила хоста для портов USJ

Открывать порт по VID/PID (предположительно `303a:1001`, не проверено —
gate H1) и серийному номеру; менять DTR/RTS одним ioctl; сброс по DTR/RTS
включён (решение 6): `(0,0) → (1,0) на ≥ 10 мс → (0,0)`.
[Подробнее](host-protocol.md#113-host-rules-for-usj-ports).

### 11.4 Вариант с UART (v1, решение 7)

C6 — до 3 Мбод с RTS/CTS, H2 — около 3 Мбод (gate H2); по умолчанию
921 600 с RTS/CTS; транспорт выбирается при сборке (`transport-usj`,
`transport-uart`).

### 11.5 Плата Espressif Thread Border Router / Zigbee Gateway

ESP32-S3 (хост) и ESP32-H2-MINI-1 (NCP), связанные UART, EN/BOOT и PTA.
RTS/CTS идут по перемычкам R19/R20 (решение N10): по умолчанию 921 600 с
RTS/CTS, допускается 2 000 000, запасной режим — 460 800 без управления
потоком. В замерах с RTS/CTS потерь не было. Обновление NCP — `FW_*` с
откатом A/B на H2; ROM-загрузчик — только ручное восстановление, без записи
`zbnv`. PTA по умолчанию выключен (N7), при сбое адаптера — fail closed
(gate PTA1). [Подробнее](host-protocol.md#115-espressif-thread-border-router--zigbee-gateway-board).

### 11.6 SONOFF Zigbee Bridge Pro Gen2 (ZBBridge-PR2)

S3 + H2 (2 МБ) с разводкой как у платы Thread BR, но RTS/CTS на свободных
линиях S3 GPIO15/16 ↔ H2 GPIO12/11 (N11); образ `zbbridge-pr2` стартует на
921 600 с RTS/CTS, хаб переключает на 2 000 000. С RTS/CTS ошибок линии в
замерах нет. [Подробнее](host-protocol.md#116-sonoff-zigbee-bridge-pro-gen2-zbbridge-pr2).

---

## 12. Интеграция с хостами

### 12.1 Радиобиблиотека zigpy (`zigpy-zrhp`, тип радио `zrhp`)

Методы `ControllerApplication` отображаются на команды ZRHP, события — на
`packet_received`, `handle_join`, `handle_leave`, `gp_packet_received`.
**Бесшовное возобновление** (решение 5) скрывает перезагрузку NCP:
обнаружение, удержание вызовов, переподключение, сверка с состоянием
zigpy, повтор конфигурации; `connection_lost` — только при неудачной
сверке. Хранилище — SQLite `zigbee_zrhp.db` рядом с `zigbee.db`.
[Подробнее](host-protocol.md#121-zigpy-radio-library-zigpy-zrhp-radio-type-zrhp).

#### 12.1.1 Замечания из библиотеки zigpy (предложения, 2026-11-20)

Z1–Z14; после `ncp-host-gaps` большинство исправлено или описано
(проверено на хосте), `SEC_SET_TC_POLICY` по-прежнему не реализован, Z14
не воспроизведено. [Таблица](host-protocol.md#1211-notes-from-the-zigpy-library-proposals-2026-11-20).

### 12.2 Адаптер Go hub (`adapter/zrhp`, адаптер №8)

Адаптера пока нет. Проект: отдельные горутины чтения и записи, карта
ожидания по `(msg_id, tid)`, GP в v1 — `HOST_SINK`; в хабе нужен запас
восстановления 10 000 (решение 13).
[Подробнее](host-protocol.md#122-go-hub-adapter-adapterzrhp-adapter-8).

### 12.3 Адаптер zigbee-herdsman / Zigbee2MQTT (решение 14)

`src/adapter/zrhp/` в сопровождаемом форке (N5); `start()` даёт
`"resumed"`, `"restored"` или `"reset"`; хранилище `zrhp_store.jsonl`; GP в
v1 — `HOST_SINK`. [Подробнее](host-protocol.md#123-zigbee-herdsman--zigbee2mqtt-adapter-decision-14).

#### 12.3.1 Замечания из адаптера zigbee-herdsman (предложения, 2026-11-20)

H1–H13; большая часть закрыта после `ncp-host-gaps` и `ncp-groups-h11`,
`NWK_PERMIT_JOIN` с целевым роутером не реализован.
[Таблица](host-protocol.md#1231-notes-from-the-zigbee-herdsman-adapter-proposals-2026-11-20).

### 12.4 Встроенный хаб (`faronov/zigbee-rs-hub`, ESP32-S3)

Автономный хост на S3 платы Thread BR: окно 8, `HOST_TABLES`, `NCP_SINK` с
хабом-тенью, PTA по Wi-Fi, без образов NCP на S3. Фактический статус — в
репозитории хаба. [Подробнее](host-protocol.md#124-embedded-hub-faronovzigbee-rs-hub-esp32-s3).

---

## 13. Безопасность канала с хостом

Канал и хост **доверенные** (как у EZSP, ZNP, ZBOSS, deCONZ); атака требует
физического доступа к USB/UART. ZRHP v1 защищает от искажений, устаревших
кадров и случайных разрушительных действий: экспорт ключей блокируется
`SEC_LOCK_KEY_EXPORT`, прошивки NCP подписаны, заводской сброс требует
слова подтверждения, восстановление атомарно, путь через ROM не трогает
`zbnv`. Незащищённые GPD (N1) можно подделать в радиусе действия. Ключи,
install codes и счётчики кадров не логируются. Аутентифицированный канал
(X25519 + AES-128-CCM, бит 13) зарезервирован, в v1 не входит.
[Подробнее](host-protocol.md#13-security-of-the-host-link).

---

## 14. План тестирования

### 14.1 Общие векторы (для всех реализаций)

`host-protocol-vectors/` (`crc32c.json`, `cobs.json`, `link_frames.json`,
`messages.json`, `arq_scenarios.json`, `ocb_roundtrip.json`,
`ocb_z2m_import.json`, `ezsp_hashed_tclk.json`); `generate.py --check` в CI.
[Таблица](host-protocol.md#141-shared-vectors-all-implementations).

### 14.2 Соответствие канального уровня и property-тесты (сначала эталон на Rust)

Трассы ARQ, граничные случаи, property-тесты (ровно одна доставка по
порядку, явный статус для недоставленного) и фаззинг парсеров.

### 14.3 Соответствие уровня сообщений и хостов (Rust, Go, Python)

Round-trip раскладок, векторы OCB из реальных файлов, тесты zigpy и
zigbee-herdsman против симулятора NCP.

### 14.4 Стенд с вводом помех (todo `coord-proto-bench`)

Помехи от BER 1e-7 до 1e-3, обрывы и паузы; критерии v1: ноль потерь без
статуса, ноль повторных доставок, p99 ZIGBEE < 20 мс при BER 1e-5 на
921 600 бод.

### 14.5 Симуляция (mcuemu)

Через модель nRF52840 (моделей ESP32-H2/C6 нет); это симуляция, не железо.

### 14.6 Аппаратные проверки (gates)

Ни один gate не записан как пройденный полностью; частично — H4, H6, H8 и
IK1 (подробности — в английском тексте).

| Gate | Что нужно доказать |
|---|---|
| H1 | Пропускная способность и задержка USJ на H2/C6, поведение без хоста, идентичность порта, DTR/RTS |
| H2 | Максимальная скорость UART H2 с RTS/CTS |
| H3 | 30+ реальных устройств через zigpy (HA) и Go hub со сниффером |
| H4 | Перезагрузка NCP под нагрузкой без повтора счётчиков; перезагрузка хоста без остановки сети |
| H5 | Хешированный TCLK против реального EmberZNet; миграция туда и обратно |
| H6 | Обновление NCP с пробной загрузкой, подтверждением, откатом и сохранением сети |
| H7 | 24 ч с помехами на UART 921 600 с RTS/CTS |
| H8 | UART платы Thread BR при записи flash обоими чипами (сторона хаба открыта), размер flash H2, восстановление через ROM |
| PTA1 | PER и задержка при нагрузке Wi-Fi, автовключение PTA, `coex_adapter_faults` = 0 |
| H10 | GP combo на NCP с zigpy-тенью, GPD уровня 0, двунаправленный GPD, Sink Table после перезагрузки и бэкапа |
| H11 | Z2M с 10+ реальными устройствами, бэкап → восстановление |
| H12 | Встроенный хаб: 2 000 устройств, подкачка, пропадание питания, откат образа NCP |
| IK1 | Устройство с напечатанным install code через `SEC_SET_INSTALL_KEY` |

[Подробнее](host-protocol.md#146-hardware-gates).

---

## 15. Работы по реализации и контрольные проверки

| Шаг | Работа | Зависит от | Уровень без железа |
|---|---|---|---|
| 1 | `zigbee-zrhp`: фрейминг, ARQ, кредиты, кодеки; `generate.py --check` в CI | спецификация | Хост, векторы, фаззинг, property-тесты |
| 2 | Рантайм: **глобальный исходящий счётчик APS** и миграция (8.4) | рантайм | Хост, включая миграцию и пропадание питания |
| 3 | Рантайм: события координатора, сквозной APS, очередь с confirm, source routes, правила ZDO | рантайм | Хост (`MockMac`) |
| 4 | Хранение: контрольные точки, IEEE, атомарное восстановление, экспорт, кэш TC, журнал детей, блокировка ключей | 2 | Хост с вводом сбоев журнала |
| 5 | Хешированный TCLK EZSP | 4 | Хост по векторам; железо — H5 |
| 6 | GP: `NCP_SINK`, `GP_*`, `R_GP_SINK`, `HOST_SINK` | GP sink | Хост с векторами zigpy |
| 7 | MAC/HAL: UART с UHCI DMA и RTS/CTS, USJ, ведомый PTA | — | Сборки; железо — H1, H2, H8, PTA1 |
| 8 | `apps/ncp-coordinator` | 1–6 | Хост против эталонного хоста |
| 9 | `products/esp32-zigbee-ncp`: раскладки, журналы, транспорты, подписанное обновление | 7, 8 | Сборки, post-link проверки, бюджет размера |
| 10 | Хосты: `zigpy-zrhp`, Go `adapter/zrhp`, форк zigbee-herdsman, `faronov/zigbee-rs-hub` | 1 | Хост против векторов и симулятора |
| 11 | Стенд помех (14.4), mcuemu (14.5) | 1, 8 | Симуляция |
| 12 | Gates H1–H8, H10–H12, PTA1 (14.6) | 9, 10 | Лаборатория, затем продуктовый путь |

Ничто не должно заявляться выше «проверено в лаборатории», пока не пройдены
H1–H4. Уровень каждого образа координатора — в
[Coordinator & Router](coordinator-router.ru.md).

---

## 16. Решения (2026-11-18) и новые открытые вопросы

Пользователь ответил на все 14 вопросов черновика от 2026-11-15 и добавил
два требования. [Полные таблицы](host-protocol.md#16-decisions-2026-11-18-and-new-open-questions).

| # | Решение |
|---:|---|
| 1 | Имя **ZRHP**; распределение endpoint’ов и ID сообщений (6.7) **окончательно** |
| 2 | **Один зарезервированный глобальный исходящий счётчик APS**, как в EmberZNet |
| 3 | **`KEY_EXPORT` включён по умолчанию**, `SEC_LOCK_KEY_EXPORT` блокирует до перезагрузки |
| 4 | Хранилище zigpy — **sidecar SQLite**; **автономный режим по умолчанию**, подкачка автоматически |
| 5 | Перезагрузка NCP в zigpy — **бесшовное возобновление** |
| 6 | Сброс по DTR/RTS USJ **остаётся включённым** |
| 7 | Транспорты **USJ и UART с RTS/CTS** с самого начала, UART по умолчанию **921 600** |
| 8 | **Хешированный TCLK EZSP в v1** с проверкой на реальном ZBT-1 |
| 9 | Ёмкости H2: кэш ключей **256**, кэш адресов **512**, `max_children` = 64 |
| 10 | **ZDO loopback исключён** из v1 |
| 11 | **GP combo sink на NCP** в v1 с правилами тени zigpy |
| 12 | Endpoint LOG несёт **текст UTF-8** |
| 13 | `FrameCounterRestoreMargin` Go hub **2 500 → 10 000** (изменение в репозитории Go) |
| 14 | **Адаптер zigbee-herdsman / Z2M входит в объём** |
| R1 | **Встроенный хост** с самого начала: `faronov/zigbee-rs-hub` на ESP32-S3 платы Thread BR |
| R2 | **Нет сетевого транспорта в ZRHP** (только USJ и UART) |

Ответы на дополнительные вопросы:

| # | Решение |
|---:|---|
| N1 | `gpsSecurityLevel` sink NCP = **0x00** (совместимо с zigpy) |
| N2 | Хук «sink on radio» и вся работа по zigpy — **в наших форках**; upstream — позже и с согласия пользователя |
| N3 | **Никаких производных TCLK** для новых сетей |
| N4 | UART платы BR: 460 800 без управления потоком (часть про UART заменена N10); обе таблицы разделов H2 сохраняются, размер определяется при работе |
| N5 | zigbee-herdsman — **сопровождаемый форк** |
| N6 | (исправлено 2026-11-18) Откат — **на H2**, слоты A/B; S3 образы NCP не хранит |
| N7 | PTA **выключен по умолчанию**, хаб включает его при активном Wi-Fi |
| N8 | **VID/PID Espressif сохраняются** |
| N9 | Flash S3: **определение 4/8 МБ при загрузке**, 8 МБ — продукт с A/B OTA, 4 МБ — раскладка для разработки |
| N10 | UART платы BR: **921 600 с RTS/CTS** на R19/R20 по умолчанию, допускается 2 000 000, запасной 460 800 |
| N11 | SONOFF ZBBridge-PR2: **RTS/CTS на свободных линиях**, старт 921 600 |

**Открытые вопросы.** Ни один не блокирует реализацию; остались аппаратные
факты, отслеживаемые как gates: VID/PID и серийный номер USJ (H1),
максимальная скорость UART H2 (H2), совпадение хешированного TCLK EZSP (H5),
UART платы BR при реальной записи flash (H8), PTA при нагрузке Wi-Fi (PTA1).

## 17. Ссылки

Полный список источников с URL (OCB, zigpy, bellows, zigpy-znp,
zigpy-deconz, zigpy-zboss, Silicon Labs UG101/UG100 и CPC, TI SWRA198,
deCONZ, Spinel, COBS, Koopman, RFC 6298, документация Espressif по
ESP32-H2/C6, USB-Serial-JTAG, плате Thread BR, esptool, esp-hal,
zigbee-herdsman, mcuemu и исходники zigbee-rs) — в
[английской версии](host-protocol.md#17-references).

Связанные страницы: [Green Power](green-power.ru.md),
[Coordinator & Router](coordinator-router.ru.md), [Безопасность](security.ru.md).
