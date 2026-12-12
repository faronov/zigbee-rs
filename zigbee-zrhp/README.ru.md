[English](README.md) | **Русский**
<!-- source: README.md sha256:6dad726426ee -->

# zigbee-zrhp

Общая реализация на Rust протокола **ZRHP v1** — протокола zigbee-rs между
хостом и сетевым сопроцессором (Network Co-Processor), специфицированного в
[`docs/book/src/advanced/host-protocol.md`](../docs/book/src/advanced/host-protocol.ru.md).
Она без изменений используется каждым образом ZRHP NCP (через
`apps/ncp-coordinator`), встроенным хабом `zigbee-rs-hub` (esp-idf-svc `std`)
и десктопными инструментами.

* `#![no_std]`, без выделения памяти, **без зависимостей**,
  `#![deny(unsafe_code)]`.
* Sans-IO и стиль опроса: вызывающий передаёт монотонное время в
  микросекундах и сам перемещает байты; зависимости от embassy/tokio нет.
* Фиксированный объём памяти, выбираемый через const generics.

Уровень проверки: **протестировано на хосте** (все JSON-векторы совпадают
побайтово, нормативные трассы ARQ, property-тесты линка, фаззинг).
Собирается для целевых платформ NCP. На железе работает в составе образов
NCP, проверенных в лаборатории (см.
[`apps/ncp-coordinator`](../apps/ncp-coordinator/README.ru.md#статус-на-железе));
ни одна аппаратная проверка спецификации не пройдена полностью.

## Слои

| Модуль | Спецификация | Что предоставляет |
|---|---|---|
| `crc` | 5.2 | CRC-32C (`Crc32c`, `crc32c`) |
| `cobs` | 5.1 | минимальные COBS `encode`/`Encoder`, `decode`/`decode_in_place`, ограниченный побайтовый `Accumulator<N>` |
| `frame` | 5.2–5.5 | `Header`, `FrameType`, `parse`, `encode_wire` (COBS + CRC сразу в буфер TX), `AckBody`, `ResetBody`, `RejectBody`, `session_epoch` |
| `link` | 5.5–5.13 | конечный автомат `Link<TXW, RXW, TS, RS>` (хранилища полезной нагрузки `Slots` или `Arena<B>`): рукопожатие/cookies/epoch, SR-ARQ (окно, SACK, вывод потерь по FIFO, `nbad`, RTO + Karn), упорядочивание и кредиты по эндпоинтам, приоритетный планировщик с защитой от голодания, keepalive, тайм-аут линка, счётчики |
| `queue` | 5.10 | трейт `TxSource`, `TxQueue<N>`, `EndpointQueues<N>` |
| `msg` | 6–7 | `MsgHeader`, `Batch` (атомарная проверка разбиения), `BatchWriter`, `Response<T>`, `ids`, `home_endpoint`, `TidAllocator`, типизированные тела всех команд и событий v1 в `msg::{system, network, data, security, tables, backup, diag, firmware, log, gp}` |
| `records` | 9.3–9.4 | TLV `Record` (NODE … GP_SINK, END), `StreamCrc`, `verify_stream`, `RestoreCounters` |
| `codec` | — | трейт `Wire`, `Reader`/`Writer`, `List` без копирования, `Bytes8`, `Bytes16`, `Rest` |

## API линка

```rust
use zigbee_zrhp::frame::{ResetReason, TX_BUFFER_LEN};
use zigbee_zrhp::link::{Arena, Link, LinkConfig, LinkEvent};
use zigbee_zrhp::msg::Batch;
use zigbee_zrhp::queue::EndpointQueues;

// 16 TX + 16 RX slots with a fixed 640-byte region each (22.5 KB):
// `Link::<16, 16>`. The ZRHP NCP shares 4 KiB among its TX slots and
// 1.25 KiB among its RX slots instead (7.4 KB). `new` is const, so the
// link can also live in a `static` (e.g. a StaticCell).
let mut link =
    Link::<16, 16, Arena<4096>, Arena<1280>>::new(LinkConfig::ncp(), rng_nonzero_u32());
let mut queues = EndpointQueues::<2048>::new();
let mut tx = [0u8; TX_BUFFER_LEN];

link.open(now_us(), ResetReason::PowerOn);
loop {
    // 1. Receive: feed bytes, drain events after every call.
    let mut off = 0;
    while off < rx.len() {
        off += link.push_rx(&rx[off..], now_us());
        while let Some(ev) = link.poll_event() {
            match ev {
                LinkEvent::Established(_) => { /* NCP: queue EVT_NCP_READY first */ }
                LinkEvent::Data { endpoint, payload } => {
                    match Batch::parse(payload) {
                        Ok(batch) => for m in batch.iter() { /* dispatch m */ },
                        Err(_) => { /* count msg_bad_batch, EVT_PROTOCOL_ERROR */ }
                    }
                }
                LinkEvent::TxFailed { payload, reason, .. } => { /* fail each message (LINK_RESET / LINK_REJECTED) */ }
                LinkEvent::PeerReset { .. } | LinkEvent::LinkDown | LinkEvent::LinkFailed => {}
            }
        }
    }
    // 2. Transmit: retransmissions, control frames, then scheduled DATA.
    while let Some(n) = link.poll_transmit(now_us(), &mut queues, &mut tx) {
        uart_write(&tx[..n]);
    }
    // 3. Sleep until new input or the next timer.
    wait_until(link.next_deadline());
}
```

`LinkConfig::{ncp, desktop_host, embedded_host}` содержат значения по
умолчанию из спецификации (окно 16 / 32 / 8, кредиты из 5.10, задержка ACK
1 мс, keepalive 500 мс, тайм-аут 3 с, начальный RTO 100 мс, максимальный
1 с, 10 повторных передач).

Доставленные полезные нагрузки `Data` заимствуют линк до следующего вызова на
нём: кадр, который можно доставить сразу при приходе, отдаётся прямо из
аккумулятора COBS (без копирования), а кадр, ожидавший более раннего, — из
своего слота приёма. При `auto_credit = true` (по умолчанию) кредит кадра
возвращается в этот момент; задайте `false` и вызывайте `release_credit`,
если потребитель удерживает кадры дольше.

Хранилища полезной нагрузки: `Slots<N>` (по умолчанию) держит по одной
области в 640 байт на слот, поэтому хранилище никогда не ограничивает окно.
`Arena<B>` делит `B` байт между слотами одного направления, выделяя память
по длине кадра (first fit, с уплотнением при фрагментации). Арене передачи
нужен хотя бы один полный кадр (640 Б); когда она заполнена, отправитель ждёт
подтверждений (это учитывается как блокировка окном). Арена приёма хранит
только кадры, пришедшие не по порядку, и может быть маленькой или пустой:
кадр, который не помещается, отбрасывается без записи (`rx_overflow`) и
передаётся собеседником повторно.

## API сообщений

```rust
use zigbee_zrhp::msg::{BatchWriter, Kind, network::NwkPermitJoin};
let mut buf = [0u8; 64];
let mut w = BatchWriter::new(&mut buf);
w.request(260, &NwkPermitJoin { duration_s: 254, target: 0xFFFC, flags: 1 })?;
// → 00 0501 0401 0400 fe fcff 01
```

Декодирование выполняется без копирования: `RawMessage::decode::<T>()` для
запросов и событий, `RawMessage::decode_response::<T>()` для
`Response { status, body: Option<T> }`. Лишние байты в конце игнорируются
(спецификация 6.6). Списки (`List<'a, T>`) — это либо представления
полученных байтов, либо заимствованные срезы для отправки.

## Тесты

```text
cargo test -p zigbee-zrhp
cargo clippy -p zigbee-zrhp --all-targets -- -D warnings
cargo build -p zigbee-zrhp --target riscv32imac-unknown-none-elf --release
python3 docs/book/src/advanced/host-protocol-vectors/generate.py --check
```
