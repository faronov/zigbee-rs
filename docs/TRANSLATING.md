**English** | [Русский](TRANSLATING.ru.md)

# Translating the documentation

The documentation is bilingual: English and Russian. English is the source
of truth; a Russian translation sits next to each English file.

## Scope and pairs

- In scope: every book page (`docs/book/src/**.md`), every `README.md` and
  this file. `docs/i18n-exclude.txt` lists what is deliberately not
  translated (the book's `SUMMARY.md`, vendored sources, raw lab captures).
  Changelogs and release notes are out of scope.
- `X.md` is English, `X.ru.md` its Russian pair in the same directory.
- First line of `X.md`: `**English** | [Русский](X.ru.md)`.
- First line of `X.ru.md`: `[English](X.md) | **Русский**`; second line:
  `<!-- source: X.md sha256:<first 12 hex digits of the SHA-256 of X.md> -->`,
  the English file the translation was made from.

## Changing English

1. Fix facts in the English file first. State only what the code, CI or
   recorded hardware evidence in the repository shows, and keep paths and
   headings stable: releases, issues and the web flasher link to them.
2. Update the Russian pair in the same change if you can. Then stamp it:
   `python3 tools/docs_i18n_check.py --stamp path/to/X.ru.md`.
3. If you cannot update the translation, leave its hash alone: CI reports it
   as a stale translation (a warning, not a failure).

## Writing a translation

- Translate everything, with the same headings in the same order, so
  anchors can be mapped by position. Pages over about 100 KB of normative or
  engineering detail (the ZRHP spec, Green Power, the bootloader, firmware
  sizes, the EFR32 guide) have a condensed translation instead, starting
  with `> Сокращённый перевод; нормативный текст — английская версия`,
  which links to the English sections for details.
- Code blocks, commands, file paths, API, type and message names, JSON and
  configuration keys and log lines stay as they are. Images are shared;
  translate their alt text.
- Links to a page or README that has a pair go to the `.ru.md`; other links
  stay. Keep the English `#anchor` while translating, then run
  `python3 tools/docs_i18n_check.py --fix-anchors path/to/X.ru.md`: it
  replaces it by the id of the translated heading at the same position.
- Style: natural technical Russian, short sentences, «вы» in instructions.
  Zigbee, Home Assistant, ZHA, Zigbee2MQTT, NCP, RCP, OTA stay in Latin
  script; coordinator → «координатор», router → «роутер», end device →
  «конечное устройство», sleepy end device → «спящее конечное устройство
  (SED)», firmware → «прошивка», flash → «прошить», backup → «бэкап
  (резервная копия)» on first use, join → «подключение», permit join →
  «разрешить подключение». UI labels stay as the UI shows them, in bold.
  Decimal comma and a non-breaking space before units in prose.
- Never publish lab or network identifiers in either language: channels of
  lab networks, PAN and extended PAN IDs, IEEE/MAC and NWK addresses, IPs,
  host names, serial numbers, USB port paths, frame counters, key hashes.

## Checks and the Russian book

```bash
python3 tools/docs_i18n_check.py      # pairs, header lines, hashes, links
mdbook build docs/book && python3 tools/book_ru.py build
```

The checker fails on a missing pair, a wrong header line, or a relative
link or anchor that does not resolve, and warns about stale translations.
`tools/book_ru.py` builds the Russian book into `docs/book/book/ru` from
the `.ru.md` files, with a `SUMMARY.md` generated from the English one
(chapter titles from each translation's first heading, part titles from
`PART_TITLES` in the script); the site publishes it under `/ru/`, next to
the English book, whose URLs do not change.

<!-- throwaway: CI skip-path check for #126, do not merge -->
