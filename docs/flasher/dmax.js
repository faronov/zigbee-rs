// SONOFF Dongle Max (Dongle-M; release board `sonoff-dongle-max`, firmware `zrh-donglem`): what its flash holds and
// what the web flasher may write there. Pure functions over flash bytes, no I/O; the only import is ./i18n.js for the
// words of plans and refusals (English or Russian; codes, actions, slots and writes never depend on them). index.html
// reads the chip with esptool-js and asks this module; tools/test_flasher_dmax.mjs feeds it images built from ESP-IDF's
// definitions. The rules are zigbee-rs-hub's docs/dongle-max.md ("Slots, installation and the way back", "No trial
// boot", "0.5.0 on SONOFF's EmberZNet NCP: boot loop").
//
// Formats (ESP-IDF v5.2.1, the version of SONOFF's bootloader):
//   partition table  esp_partition_info_t {u16 magic 0x50AA; u8 type; u8 subtype; u32 offset; u32 size;
//                    u8 label[16]; u32 flags}, 32 B each at 0x8000, then an MD5 entry (0xEBEB, 14 x 0xFF, the MD5 of
//                    the entries before it), 0xFF up to 0xC00 (esp_flash_partitions.h, gen_esp32part.py)
//   otadata          two 4 KiB sectors, each starting with esp_ota_select_entry_t {u32 ota_seq; u8 seq_label[20];
//                    u32 ota_state; u32 crc}, crc = esp_rom_crc32_le(UINT32_MAX, &ota_seq, 4)
//                    (bootloader_common_loader.c)
//   app image        esp_image_header_t (24 B), segments {u32 load_addr; u32 data_len; data}, a checksum byte
//                    (0xEF ^ every data byte) ending the next 16-byte boundary, then the SHA-256 of all of it when
//                    hash_appended (esp_image_format.c); esp_app_desc_t at the start of segment 0 (image offset 0x20)

import {t, num} from './i18n.js';

export const FLASH_BYTES = 0x1000000;
export const SECTOR = 0x1000;
export const TABLE = {offset: 0x8000, length: 0xC00};
// SONOFF's stock table (zigbee-rs-hub firmware/donglem/partitions.csv generates it byte for byte).
export const STOCK_LAYOUT = Object.freeze([
  {label: 'nvs', type: 0x01, subtype: 0x02, offset: 0x1C000, size: 0x40000},
  {label: 'otadata', type: 0x01, subtype: 0x00, offset: 0x5C000, size: 0x2000},
  {label: 'phy_init', type: 0x01, subtype: 0x01, offset: 0x5E000, size: 0x1000},
  {label: 'ota_0', type: 0x00, subtype: 0x10, offset: 0x60000, size: 0x600000},
  {label: 'ota_1', type: 0x00, subtype: 0x11, offset: 0x660000, size: 0x600000},
  {label: 'files', type: 0x01, subtype: 0x83, offset: 0xC60000, size: 0x3A0000},
]);
export const OTADATA = STOCK_LAYOUT[1];
export const SLOTS = [STOCK_LAYOUT[3], STOCK_LAYOUT[4]];
// Everything the flasher never writes, as the summary names it.
export const BOOTLOADER = {label: 'bootloader', offset: 0x1000, size: 0x7000};
export const OTA_STATE = Object.freeze({NEW: 0, PENDING_VERIFY: 1, VALID: 2, INVALID: 3, ABORTED: 4, UNDEFINED: 0xFFFFFFFF});
export const IMAGE_MAGIC = 0xE9;
export const APP_DESC_MAGIC = 0xABCD5432;
export const ESP32_CHIP_ID = 0;
export const HUB_PREFIX = 'zrh-donglem-';
export const SONOFF_PROJECT = 'Dongle-M';
export const DOCS = 'https://github.com/faronov/zigbee-rs-hub/blob/main/docs/dongle-max.md';

const u16 = (b, o) => b[o] | b[o + 1] << 8;
const u32 = (b, o) => (b[o] | b[o + 1] << 8 | b[o + 2] << 16 | b[o + 3] << 24) >>> 0;
const allFF = (b) => b.every((x) => x === 0xFF);
const hex = (n) => '0x' + n.toString(16).toUpperCase();
const toHex = (bytes) => Array.from(bytes, (x) => x.toString(16).padStart(2, '0')).join('');
const cstr = (b, o, n) => {
  const s = b.subarray(o, o + n);
  const end = s.indexOf(0);
  return new TextDecoder('latin1').decode(end < 0 ? s : s.subarray(0, end));
};
export const mib = (n) => t('unit.mib', {n: num(n / 1048576, n % 1048576 ? 2 : 0)});

// --- checksums ---------------------------------------------------------------------------------------------------

const CRC_TABLE = (() => {
  const t = new Uint32Array(256);
  for (let n = 0; n < 256; n++) {
    let c = n;
    for (let k = 0; k < 8; k++) c = c & 1 ? 0xEDB88320 ^ (c >>> 1) : c >>> 1;
    t[n] = c >>> 0;
  }
  return t;
})();

// esp_rom_crc32_le(crc, buf, len): zlib's CRC-32 continued from `crc` (zlib.crc32(buf, crc)).
export function crc32le(bytes, crc = 0xFFFFFFFF) {
  let c = ~crc >>> 0;
  for (let i = 0; i < bytes.length; i++) c = CRC_TABLE[(c ^ bytes[i]) & 0xFF] ^ (c >>> 8);
  return ~c >>> 0;
}

const MD5_K = Int32Array.from({length: 64}, (_, i) => Math.floor(Math.abs(Math.sin(i + 1)) * 2 ** 32) | 0);
const MD5_S = [7, 12, 17, 22, 5, 9, 14, 20, 4, 11, 16, 23, 6, 10, 15, 21];

// MD5 as lowercase hex (esptool's SPI_FLASH_MD5 answer): the flasher's check of what it read and wrote.
export function md5(bytes) {
  let a0 = 0x67452301, b0 = 0xEFCDAB89 | 0, c0 = 0x98BADCFE | 0, d0 = 0x10325476;
  const M = new Int32Array(16);
  const block = (buf, off) => {
    for (let i = 0; i < 16; i++, off += 4) M[i] = buf[off] | buf[off + 1] << 8 | buf[off + 2] << 16 | buf[off + 3] << 24;
    let a = a0, b = b0, c = c0, d = d0;
    for (let i = 0; i < 64; i++) {
      let f, g;
      if (i < 16) { f = (b & c) | (~b & d); g = i; }
      else if (i < 32) { f = (d & b) | (~d & c); g = (5 * i + 1) & 15; }
      else if (i < 48) { f = b ^ c ^ d; g = (3 * i + 5) & 15; }
      else { f = c ^ (b | ~d); g = (7 * i) & 15; }
      const x = (a + f + MD5_K[i] + M[g]) | 0;
      const s = MD5_S[(i >> 4) * 4 + (i & 3)];
      a = d; d = c; c = b;
      b = (b + ((x << s) | (x >>> (32 - s)))) | 0;
    }
    a0 = (a0 + a) | 0; b0 = (b0 + b) | 0; c0 = (c0 + c) | 0; d0 = (d0 + d) | 0;
  };
  const len = bytes.length;
  const full = len - (len % 64);
  for (let off = 0; off < full; off += 64) block(bytes, off);
  const tail = new Uint8Array(len - full < 56 ? 64 : 128);
  tail.set(bytes.subarray(full));
  tail[len - full] = 0x80;
  const lo = (len * 8) >>> 0, hi = Math.floor(len / 0x20000000) >>> 0;
  for (let i = 0; i < 4; i++) {
    tail[tail.length - 8 + i] = (lo >>> (8 * i)) & 0xFF;
    tail[tail.length - 4 + i] = (hi >>> (8 * i)) & 0xFF;
  }
  for (let off = 0; off < tail.length; off += 64) block(tail, off);
  const out = new Uint8Array(16);
  [a0, b0, c0, d0].forEach((w, i) => { for (let k = 0; k < 4; k++) out[i * 4 + k] = (w >>> (8 * k)) & 0xFF; });
  return toHex(out);
}

export async function sha256(bytes) {
  return new Uint8Array(await globalThis.crypto.subtle.digest('SHA-256', bytes));
}

// --- partition table -----------------------------------------------------------------------------------------------

export function parsePartitionTable(bytes) {
  const entries = [];
  const problems = [];
  let md5Entry = null;
  let off = 0;
  for (; off + 32 <= TABLE.length; off += 32) {
    const magic = u16(bytes, off);
    if (magic === 0x50AA) {
      entries.push({label: cstr(bytes, off + 12, 16), type: bytes[off + 2], subtype: bytes[off + 3],
        offset: u32(bytes, off + 4), size: u32(bytes, off + 8), flags: u32(bytes, off + 28)});
    } else if (magic === 0xEBEB) {
      const stored = toHex(bytes.subarray(off + 16, off + 32));
      md5Entry = {stored, computed: md5(bytes.subarray(0, off)), padOk: allFF(bytes.subarray(off + 2, off + 16))};
      off += 32;
      break;
    } else if (magic === 0xFFFF) {
      break;
    } else {
      problems.push(t('dm.unknown_entry', {magic: hex(magic), offset: hex(off)}));
      break;
    }
  }
  if (!md5Entry) problems.push(t('dm.no_md5'));
  else if (md5Entry.stored !== md5Entry.computed || !md5Entry.padOk) problems.push(t('dm.md5_mismatch'));
  if (!allFF(bytes.subarray(off, TABLE.length))) problems.push(t('dm.data_after_last'));
  return {entries, md5: md5Entry, problems};
}

// SONOFF's stock table, entry for entry (labels, types, offsets, sizes, no flags such as `encrypted`).
export function checkStockTable(bytes) {
  const table = parsePartitionTable(bytes);
  const problems = [...table.problems];
  const describe = (e) => t('dm.partition', {label: e.label, type: `${hex(e.type)}/${hex(e.subtype)}`, offset: hex(e.offset), size: hex(e.size)});
  if (table.entries.length !== STOCK_LAYOUT.length) {
    problems.push(t('dm.partition_count', {n: table.entries.length, stock: STOCK_LAYOUT.length}));
  }
  STOCK_LAYOUT.forEach((want, i) => {
    const got = table.entries[i];
    if (!got) return;
    if (got.label !== want.label || got.type !== want.type || got.subtype !== want.subtype || got.offset !== want.offset ||
        got.size !== want.size || got.flags !== 0) {
      problems.push(t(got.flags ? 'dm.partition_wrong_flags' : 'dm.partition_wrong', {i: i + 1, got: describe(got), flags: hex(got.flags), want: describe(want)}));
    }
  });
  return {ok: problems.length === 0, entries: table.entries, problems};
}

// --- otadata -----------------------------------------------------------------------------------------------------------

export function otadataEntry(seq, state = OTA_STATE.VALID) {
  const e = new Uint8Array(32).fill(0xFF);
  const dv = new DataView(e.buffer);
  dv.setUint32(0, seq >>> 0, true);
  dv.setUint32(24, state >>> 0, true);
  dv.setUint32(28, crc32le(e.subarray(0, 4)), true);
  return e;
}

export function otadataSector(seq, state = OTA_STATE.VALID) {
  const s = new Uint8Array(SECTOR).fill(0xFF);
  s.set(otadataEntry(seq, state));
  return s;
}

export function parseOtaEntry(b) {
  const seq = u32(b, 0), state = u32(b, 24), crc = u32(b, 28);
  const crcOk = crc === crc32le(b.subarray(0, 4));
  // bootloader_common_ota_select_invalid / _valid
  const invalid = seq === 0xFFFFFFFF || state === OTA_STATE.INVALID || state === OTA_STATE.ABORTED;
  return {seq, state, crc, crcOk, invalid, valid: !invalid && crcOk, blank: allFF(b.subarray(0, 32))};
}

// The slot SONOFF's bootloader selects (bootloader_utility_get_selected_boot_partition, no app rollback, no
// anti-rollback, two OTA slots, no factory app): both entries invalid -> ota_0; otherwise the valid entry with the
// highest seq (sector 0 on a tie) -> slot (seq - 1) % 2; no valid entry -> "will try all partitions", ota_0 first.
export function parseOtadata(bytes) {
  const sectors = [0, 1].map((i) => {
    const sector = bytes.subarray(i * SECTOR, (i + 1) * SECTOR);
    return {...parseOtaEntry(sector), sectorBlank: allFF(sector), index: i, offset: OTADATA.offset + i * SECTOR};
  });
  const [e0, e1] = sectors;
  let active = -1, slot = 0, rule;
  if (e0.invalid && e1.invalid) {
    rule = 'initial';
  } else {
    if (e0.valid && e1.valid) active = Math.max(e0.seq, e1.seq) === e0.seq ? 0 : 1;
    else if (e0.valid) active = 0;
    else if (e1.valid) active = 1;
    if (active < 0) rule = 'invalid';
    else { rule = 'entry'; slot = ((sectors[active].seq - 1) >>> 0) % 2; }
  }
  // The state both install routes are made for: SONOFF's seq 1 in sector 0 (its application in ota_0), sector 1 blank.
  const stock = e0.valid && e0.seq === 1 && e1.sectorBlank;
  return {sectors, active, slot, rule, stock};
}

// The release's otadata-ota1 part: one 4 KiB sector with a valid seq 2 entry (selects ota_1), nothing else.
export function checkReleaseOtadata(bytes) {
  const problems = [];
  if (!bytes || bytes.length !== SECTOR) return {ok: false, problems: [t('dm.otadata_size', {size: bytes ? bytes.length : 0})]};
  const e = parseOtaEntry(bytes);
  if (!e.valid) problems.push(t('dm.entry_invalid'));
  if (e.seq !== 2) problems.push(t('dm.seq_not_2', {seq: e.seq}));
  if (!allFF(bytes.subarray(32))) problems.push(t('dm.data_after_entry'));
  return {ok: problems.length === 0, entry: e, problems};
}

// --- application images ------------------------------------------------------------------------------------------------

export function parseAppDesc(b) {
  if (b.length < 256 || u32(b, 0) !== APP_DESC_MAGIC) return null;
  return {secureVersion: u32(b, 4), version: cstr(b, 0x10, 32), project: cstr(b, 0x30, 32), time: cstr(b, 0x50, 16),
    date: cstr(b, 0x60, 16), idf: cstr(b, 0x70, 32), elfSha256: toHex(b.subarray(0x90, 0xB0))};
}

// esp_image_header_t, the segments, the checksum byte and the appended SHA-256's place (not yet checked: verifyImage).
export function parseImage(bytes, maxLength = bytes.length) {
  if (bytes.length >= 32 && allFF(bytes.subarray(0, 32))) return {blank: true, problems: []};
  if (bytes.length < 24 || bytes[0] !== IMAGE_MAGIC) return {blank: false, problems: [t('dm.no_image')]};
  const header = {segments: bytes[1], spiMode: bytes[2], spiSpeed: bytes[3] & 0xF, spiSize: bytes[3] >> 4,
    entry: u32(bytes, 4), chipId: u16(bytes, 12), minRev: bytes[14], minRevFull: u16(bytes, 15),
    maxRevFull: u16(bytes, 17), hashAppended: bytes[23] === 1};
  const image = {blank: false, header, problems: [], segments: []};
  // esp_app_desc_t opens segment 0 (the DROM segment), right after the two headers.
  if (bytes.length >= 32 + 256 && u32(bytes, 28) >= 256) image.appDesc = parseAppDesc(bytes.subarray(32, 32 + 256));
  if (header.segments === 0 || header.segments > 16) {
    image.problems.push(t('dm.segments', {n: header.segments}));
    return image;
  }
  const limit = Math.min(bytes.length, maxLength);
  let pos = 24, checksum = 0xEF;
  for (let i = 0; i < header.segments; i++) {
    if (pos + 8 > limit) { image.problems.push(t('dm.truncated_header')); return image; }
    const loadAddr = u32(bytes, pos), length = u32(bytes, pos + 4);
    pos += 8;
    if (length % 4 || pos + length > limit) {
      image.problems.push(length % 4 ? t('dm.unaligned', {i, length: hex(length)}) : t('dm.truncated_data'));
      return image;
    }
    for (let k = pos; k < pos + length; k++) checksum ^= bytes[k];
    image.segments.push({loadAddr, length});
    pos += length;
  }
  const checksumEnd = (pos + 1 + 15) & ~15;
  image.length = checksumEnd + (header.hashAppended ? 32 : 0);
  if (image.length > limit) { image.problems.push(t('dm.too_long', {size: image.length, limit})); return image; }
  image.checksumOk = bytes[checksumEnd - 1] === checksum;
  if (!image.checksumOk) image.problems.push(t('dm.checksum'));
  image.hashedLength = checksumEnd;
  return image;
}

// The image as SONOFF's bootloader checks it before it boots it (process_checksum, verify_simple_hash).
export async function verifyImage(bytes, maxLength = bytes.length) {
  const image = parseImage(bytes, maxLength);
  if (image.blank || image.length === undefined) return {...image, valid: false};
  if (image.header.hashAppended) {
    const digest = await sha256(bytes.subarray(0, image.hashedLength));
    image.hashOk = toHex(digest) === toHex(bytes.subarray(image.hashedLength, image.hashedLength + 32));
    if (!image.hashOk) image.problems.push(t('dm.sha256'));
  }
  if (image.header.chipId !== ESP32_CHIP_ID) image.problems.push(t('dm.chip_id', {id: image.header.chipId}));
  return {...image, valid: image.problems.length === 0};
}

// What an app image is: `hub` (zrh-donglem), `sonoff` (SONOFF's application, project Dongle-M), `blank`, `other`.
export function kindOf(image) {
  if (image.blank) return 'blank';
  const desc = image.appDesc;
  if (!desc || image.header?.chipId !== ESP32_CHIP_ID) return 'other';
  if (desc.version.startsWith(HUB_PREFIX)) return 'hub';
  if (desc.project === SONOFF_PROJECT) return 'sonoff';
  return 'other';
}

// Whether the chip's revision (major from esptool-js; the minor is not read) is in the image's range for certain
// (bootloader_common_check_chip_validity): true, false, or null when it depends on the minor revision.
export function chipRevisionFits(header, major) {
  if (!Number.isInteger(major)) return null;
  const lo = major * 100, hi = major * 100 + 99;
  const max = header.maxRevFull;
  const maxSet = max !== 0 && max !== 0xFFFF;
  if (hi < header.minRevFull || (maxSet && lo > max)) return false;
  if (lo >= header.minRevFull && (!maxSet || hi <= max)) return true;
  return null;
}

export const versionOf = (appVersion) => (appVersion || '').startsWith(HUB_PREFIX) ? appVersion.slice(HUB_PREFIX.length) : appVersion;

// -1, 0, 1 by major.minor.patch; null if either is not a version.
export function compareVersions(a, b) {
  const parse = (v) => /^(\d+)\.(\d+)\.(\d+)/.exec(v || '');
  const x = parse(a), y = parse(b);
  if (!x || !y) return null;
  for (let i = 1; i <= 3; i++) if (Number(x[i]) !== Number(y[i])) return Number(x[i]) < Number(y[i]) ? -1 : 1;
  return 0;
}

// --- the whole flash, the release ------------------------------------------------------------------------------------

// What the page reads of each app slot without a backup (the expert mode): esp_app_desc_t is at image offset 0x20.
export const SLOT_HEAD = 0x1000;
// The data partitions of SONOFF's layout: a full install erases each one the chip's old table did not have as it is.
export const DATA_REGIONS = Object.freeze([STOCK_LAYOUT[0], STOCK_LAYOUT[2], STOCK_LAYOUT[5]]);
const ERASE_WHAT = {nvs: 'dm.write_erase_nvs', phy_init: 'dm.write_erase_phy', files: 'dm.write_erase_files'};
// esp_image_header_t spi_size of the ESP32: 0 = 1 MB, 1 = 2 MB, 2 = 4 MB, 3 = 8 MB, 4 = 16 MB.
const SPI_SIZE_BYTES = [1, 2, 4, 8, 16].map((n) => n * 1048576);

// An app slot. `partial`: only its first SLOT_HEAD bytes were read (no backup): its kind comes from esp_app_desc_t,
// its validity is unknown (null) unless it holds no ESP image at all.
export async function analyzeSlot(bytes, slot, partial = false) {
  if (partial) {
    const image = parseImage(bytes, slot.size);
    const unknown = !image.blank && !!image.header;
    return {...image, problems: unknown ? [] : image.problems, valid: unknown ? null : false, partial: true,
      slot: slot.label, offset: slot.offset, kind: kindOf(image)};
  }
  const image = await verifyImage(bytes, slot.size);
  return {...image, slot: slot.label, offset: slot.offset, kind: kindOf(image)};
}

// The second-stage bootloader at 0x1000 (an ESP32 image of at most 28 KiB) and the flash size its header was built for.
export async function analyzeBootloader(bytes) {
  const image = await verifyImage(bytes, BOOTLOADER.size);
  return {...image, flashBytes: image.header ? SPI_SIZE_BYTES[image.header.spiSize] ?? 0 : 0};
}

// Everything the decision needs: the table, otadata, the bootloader and both app slots (whole, from the verified
// backup; or `partial`, their heads only, in the expert mode without a backup).
export async function analyzeRegions({table, otadata, bootloader = null, slots, partial = false}) {
  const parsed = parsePartitionTable(table);
  // `valid`: entries and a matching MD5 entry, what ESP-IDF's bootloader needs to use it (data after it does not matter).
  const tableInfo = {...checkStockTable(table), sha256: toHex(await sha256(table)),
    valid: parsed.entries.length > 0 && !!parsed.md5 && parsed.md5.stored === parsed.md5.computed};
  const analyzed = [];
  for (let i = 0; i < SLOTS.length; i++) analyzed.push(await analyzeSlot(slots[i], SLOTS[i], partial));
  return {table: tableInfo, otadata: parseOtadata(otadata), slots: analyzed,
    bootloader: bootloader ? await analyzeBootloader(bootloader) : null, partial};
}

// The same from a whole-flash read (the verified backup).
export async function analyzeFlash(flash) {
  if (!(flash instanceof Uint8Array) || flash.length !== FLASH_BYTES) throw new Error(t('dm.not_whole_flash', {size: flash?.length}));
  return analyzeRegions({
    table: flash.subarray(TABLE.offset, TABLE.offset + TABLE.length),
    otadata: flash.subarray(OTADATA.offset, OTADATA.offset + OTADATA.size),
    bootloader: flash.subarray(BOOTLOADER.offset, BOOTLOADER.offset + BOOTLOADER.size),
    slots: SLOTS.map((s) => flash.subarray(s.offset, s.offset + s.size)),
  });
}

// SONOFF's stock table as gen_esp32part.py writes it (labels zero-padded, the MD5 entry, 0xFF up to 0xC00): what a
// full install writes at 0x8000, checked against the release's stock_partition_table SHA-256 first.
export function stockTable() {
  const out = new Uint8Array(TABLE.length).fill(0xFF);
  const dv = new DataView(out.buffer);
  let off = 0;
  for (const p of STOCK_LAYOUT) {
    out.fill(0, off, off + 32);
    dv.setUint16(off, 0x50AA, true);
    out[off + 2] = p.type;
    out[off + 3] = p.subtype;
    dv.setUint32(off + 4, p.offset, true);
    dv.setUint32(off + 8, p.size, true);
    out.set(new TextEncoder().encode(p.label), off + 12);
    off += 32;
  }
  const digest = md5(out.subarray(0, off));
  out[off] = 0xEB;
  out[off + 1] = 0xEB;
  for (let i = 0; i < 16; i++) out[off + 16 + i] = parseInt(digest.slice(2 * i, 2 * i + 2), 16);
  return out;
}

// The release's parts: the app (a valid zrh-donglem ESP32 image that fits a slot), the otadata-ota1 sector and, when
// the release has one, the bootloader (a full install writes it; without one it keeps the chip's).
export async function analyzeRelease({app, otadata, tableSha256 = null, bootloader = null}) {
  const image = await verifyImage(app, SLOTS[1].size);
  const kind = kindOf(image);
  const problems = [...image.problems];
  if (kind !== 'hub') problems.push(t('dm.not_hub_version', {version: JSON.stringify(image.appDesc?.version ?? null), prefix: HUB_PREFIX}));
  if (app.length > SLOTS[1].size) problems.push(t('dm.larger_than_slot'));
  const table = stockTable();
  let boot = null;
  if (bootloader) {
    boot = {...await analyzeBootloader(bootloader), bytes: bootloader};
    if (bootloader.length > BOOTLOADER.size) boot = {...boot, valid: false, problems: [...boot.problems, t('dm.too_long', {size: bootloader.length, limit: BOOTLOADER.size})]};
  }
  return {app, image, kind, ok: problems.length === 0, problems, otadata: otadata ?? null,
    otadataCheck: otadata ? checkReleaseOtadata(otadata) : {ok: false, problems: [t('dm.missing')]}, tableSha256,
    stockTable: table, stockTableOk: !tableSha256 || toHex(await sha256(table)) === tableSha256, bootloader: boot};
}

const slotName = (i) => SLOTS[i].label;
const describeImage = (img) => img.blank ? t('dm.empty') : img.appDesc
  ? t(img.valid === false ? 'dm.image_damaged' : img.partial ? 'dm.image_head' : 'dm.image', {what: t(img.kind === 'sonoff' ? 'dm.kind_sonoff' : img.kind === 'hub' ? 'dm.kind_hub' : 'dm.kind_other'),
    project: img.appDesc.project, version: img.appDesc.version, problems: img.problems.join(', ')})
  : img.partial && img.header ? t('dm.image_no_desc') : t('dm.no_application', {problems: img.problems.join(', ')});
export {describeImage};

export const describeBootloader = (b) => !b ? t('dm.not_read') : b.blank ? t('dm.empty')
  : b.valid ? t('dm.boot_image', {size: b.flashBytes ? mib(b.flashBytes) : '?'})
  : t('dm.boot_damaged', {problems: b.problems.join(', ')});

// What stays, by region (`generic`: the full install, where the bootloader is the chip's, not necessarily SONOFF's).
const KEPT = (writes, generic = false) => {
  const written = new Set(writes.flatMap((w) => w.region === 'otadata' ? ['otadata0', 'otadata1'] : [w.region]));
  const keep = (region, line) => written.has(region) ? [] : [line()];
  return [
    ...keep('bootloader', () => t(generic ? 'dm.kept_bootloader_chip' : 'dm.kept_bootloader', {offset: hex(BOOTLOADER.offset)})),
    ...keep('table', () => t('dm.kept_table', {offset: hex(TABLE.offset)})),
    ...keep('nvs', () => t('dm.kept_nvs', {offset: hex(STOCK_LAYOUT[0].offset)})),
    ...[0, 1].flatMap((i) => keep(`otadata${i}`, () => t('dm.kept_otadata', {i, offset: hex(OTADATA.offset + i * SECTOR)}))),
    ...keep('phy_init', () => t('dm.kept_phy', {offset: hex(STOCK_LAYOUT[2].offset)})),
    ...[0, 1].flatMap((i) => keep(slotName(i), () => t('dm.kept_slot', {slot: slotName(i), offset: hex(SLOTS[i].offset)}))),
    ...keep('files', () => t('dm.kept_files', {offset: hex(STOCK_LAYOUT[5].offset)})),
  ];
};

// The ESP32's eFuse BLK0 read registers the page reads before anything else (ESP-IDF esp_efuse_table.csv, esptool's
// ESP32ROM): word 0 holds FLASH_CRYPT_CNT (bits 20..26), word 6 ABS_DONE_0 (bit 4, secure boot v1) and ABS_DONE_1
// (bit 5, secure boot v2).
export const EFUSE_BLK0_RDATA0 = 0x3FF5A000;
export const EFUSE_BLK0_RDATA6 = 0x3FF5A018;

// Flash encryption is on while FLASH_CRYPT_CNT has an odd number of bits set (an even, non-zero count: it was
// turned off again); secure boot once ABS_DONE_0 or ABS_DONE_1 is burnt.
export function efuseSecurity({rdata0, rdata6}) {
  const flashCryptCnt = (rdata0 >>> 20) & 0x7F;
  let ones = 0;
  for (let v = flashCryptCnt; v; v >>= 1) ones += v & 1;
  return {flashCryptCnt, flashEncryption: ones % 2 === 1, secureBootV1: (rdata6 & 0x10) !== 0, secureBootV2: (rdata6 & 0x20) !== 0};
}

// The chip itself, before anything is read: an ESP32 with 16 MiB flash (esptool-js CHIP_NAME, the flash ID's size),
// neither flash encryption nor secure boot (`security`: efuseSecurity() of its eFuses). With encryption on, the
// flash reads as ciphertext and every write here is plaintext (the table, the bootloader, the app would be garbage
// at the next boot; a release-mode unit cannot be reflashed over USB); with secure boot the bootloader refuses
// the hub's unsigned images (or an unsigned bootloader).
export function checkChip(chip) {
  if (chip.name !== 'ESP32') {
    return {code: 'chip', title: t('dm.wrong_chip', {chip: chip.name}), detail: t('dm.wrong_chip_detail')};
  }
  if (chip.flashBytes !== FLASH_BYTES) {
    return {code: 'flash-size', title: chip.flashBytes ? t('dm.wrong_flash', {size: mib(chip.flashBytes)}) : t('dm.unreadable_flash'),
      detail: t('dm.wrong_flash_detail')};
  }
  const sec = chip.security;
  if (!sec) return {code: 'security', title: t('dm.efuse_unread'), detail: t('dm.efuse_unread_detail')};
  if (sec.flashEncryption) {
    return {code: 'flash-encryption', title: t('dm.flash_encryption', {cnt: hex(sec.flashCryptCnt)}), detail: t('dm.flash_encryption_detail')};
  }
  if (sec.secureBootV1 || sec.secureBootV2) {
    return {code: 'secure-boot', title: t('dm.secure_boot', {version: sec.secureBootV2 ? 'v2' : 'v1'}), detail: t('dm.secure_boot_detail')};
  }
  return null;
}

// Refusals that come from the dongle itself, not from the chosen release: no other version would be accepted.
export const DEVICE_REFUSALS = new Set(['chip', 'flash-size', 'security', 'flash-encryption', 'secure-boot', 'otadata']);

// Why the page must not reset the dongle into its application now (leaving the flow, a refusal, Disconnect), or
// null when it may. The bootloader rejects a slot whose image is not valid and starts the other one, and SONOFF's
// application there reformats the hub's data in files. So the dongle stays in its ROM loader while a write the page
// started has not completed and been verified, and, before any write, while the slot otadata selects holds no
// valid image or otadata selects none (`flash`: analyzeFlash() or analyzeRegions() of what was read; unknown before
// that). On another table than SONOFF's, otadata at 0x5C000 means nothing: the dongle ran before, it may run again.
export function resetHazard({writeStarted = false, writeCompleted = false, flash = null} = {}) {
  if (writeCompleted) return null;
  if (writeStarted) return t('dm.hazard_write');
  if (!flash || !flash.table.ok) return null;
  if (flash.otadata.active < 0) return t('dm.hazard_no_slot');
  const image = flash.slots[flash.otadata.slot];
  return image.valid !== false ? null : t('dm.selected_holds', {slot: slotName(flash.otadata.slot), image: describeImage(image)});
}

export const mayResetToApp = (state) => resetHazard(state) === null;

const freshOtadata = (slot) => {
  const bytes = new Uint8Array(OTADATA.size).fill(0xFF);
  bytes.set(otadataSector(1));
  if (slot === 1) bytes.set(otadataSector(2), SECTOR);
  return bytes;
};

// What to write, or why not. `chip`: {name (esptool-js CHIP_NAME), flashBytes (from the flash ID), revMajor}.
// Returns {action: 'update' | 'install' | 'refuse', code, title, detail, slot, writes, keeps, notes, ...}; a refusal
// has `device: true` when it comes from the dongle's state (DEVICE_REFUSALS).
//   hub-slot       the slot that boots holds the hub: the app into that slot (otadata stays);
//   first-install  SONOFF's firmware boots from ota_0 with the stock otadata: the app into ota_1, then the release's
//                  otadata sector 1;
//   other-slot     any other state of SONOFF's table: the app into the slot that does not boot, then the next otadata
//                  entry in the sector that does not hold the active one (both sectors fresh when none is valid);
//   relayout       another table (or none, or one not byte-identical to SONOFF's): the full install, SONOFF's
//                  layout, the hub in ota_0 (otadata fresh), the data regions the old table did not have as they are
//                  erased, the release's bootloader if it has one (else the chip's, which must be a valid image), the
//                  table last.
// Every write is an app slot, otadata, a data region erased, the bootloader or the table (checkWrite).
export function decide({chip, flash, release}) {
  const refuse = (code, title, detail) => ({action: 'refuse', code, device: DEVICE_REFUSALS.has(code), title, detail,
    writes: [], keeps: [], notes: []});
  const wrongChip = checkChip(chip);
  if (wrongChip) return refuse(wrongChip.code, wrongChip.title, wrongChip.detail);
  if (!release.ok) return refuse('release', t('dm.refuse_release'), release.problems.join('; '));
  const fits = chipRevisionFits(release.image.header, chip.revMajor);
  if (fits !== true) {
    const rev = (n) => `v${Math.floor(n / 100)}.${n % 100}`;
    const {minRevFull, maxRevFull} = release.image.header;
    const range = maxRevFull && maxRevFull !== 0xFFFF ? t('dm.rev_range', {min: rev(minRevFull), max: rev(maxRevFull)}) : t('dm.rev_or_later', {min: rev(minRevFull)});
    return refuse('chip-revision', t(fits === null ? 'dm.refuse_rev_minor' : 'dm.refuse_rev', {range, rev: chip.revMajor ?? '?'}),
      t('dm.refuse_rev_detail'));
  }
  if (!flash.table.ok || (release.tableSha256 && flash.table.sha256 !== release.tableSha256)) return relayout(flash, release, refuse);
  const o = flash.otadata;
  if (o.active < 0) return otherSlot(flash, release, refuse);
  const slot = o.slot;
  const image = flash.slots[slot];
  const other = flash.slots[1 - slot];
  const installed = image.appDesc?.version ?? null;
  const base = {slot, bootSlot: slotName(slot), installed, releaseVersion: release.image.appDesc.version};
  if (image.kind === 'hub') {
    const writes = [{region: slotName(slot), label: slotName(slot), role: 'app', offset: SLOTS[slot].offset, length: release.app.length,
      what: t('dm.write_update', {version: release.image.appDesc.version, slot: slotName(slot), installed})}];
    const notes = [];
    if (image.valid === false) notes.push(t('dm.note_damaged', {slot: slotName(slot), problems: image.problems.join(', '), other: slotName(1 - slot), image: describeImage(other)}));
    const cmp = compareVersions(versionOf(installed), versionOf(release.image.appDesc.version));
    if (cmp === 1) {
      notes.push(t('dm.note_downgrade', {from: installed, to: release.image.appDesc.version}) +
        (compareVersions(versionOf(release.image.appDesc.version), '0.5.0') < 0 ? ' ' + t('dm.note_downgrade_04') : ''));
    }
    if (other.kind === 'sonoff') notes.push(t('dm.note_sonoff_other', {slot: slotName(1 - slot)}));
    return {...base, action: 'update', code: 'hub-slot', writes, keeps: KEPT(writes), notes, downgrade: cmp === 1,
      title: t('dm.update_title', {slot: slotName(slot)}),
      detail: t('dm.update_detail', {slot: slotName(slot), sector: o.active, seq: o.sectors[o.active].seq, image: describeImage(image)})};
  }
  if (image.kind === 'sonoff' && image.valid !== false && slot === 0 && o.stock) {
    if (!release.otadataCheck.ok) return refuse('release', t('dm.refuse_release_otadata'), release.otadataCheck.problems.join('; '));
    const writes = [
      {region: 'ota_1', label: 'ota_1', role: 'app', offset: SLOTS[1].offset, length: release.app.length,
        what: t('dm.write_app_ota1', {version: release.image.appDesc.version, image: describeImage(other)})},
      {region: 'otadata1', label: t('dm.label_otadata1'), role: 'otadata_ota1', offset: OTADATA.offset + SECTOR, length: SECTOR,
        what: t('dm.write_otadata1')},
    ];
    return {...base, slot: 1, action: 'install', code: 'first-install', writes, keeps: KEPT(writes),
      notes: [t('dm.note_stock_stays'), t('dm.note_no_trial')],
      title: t('dm.install_title'),
      detail: t('dm.install_detail', {image: describeImage(image)})};
  }
  return otherSlot(flash, release, refuse);
}

// SONOFF's table in a state neither guided route is made for (SONOFF's own update in ota_1, stock confirm, another
// application, no valid otadata entry): the hub goes into the slot that does not boot; otadata selects it only
// after the app is verified, so an interrupted write leaves the running firmware starting.
function otherSlot(flash, release, refuse) {
  const o = flash.otadata;
  const version = release.image.appDesc.version;
  // The slot the bootloader actually starts: the one otadata selects, unless its image is not valid (then the
  // other one); with no valid entry ota_0 first. The hub goes into the other slot, so an interrupted write leaves
  // the running firmware starting.
  const usable = (i) => flash.slots[i].valid !== false;
  let running, otadata = null;
  if (o.active >= 0) {
    running = usable(o.slot) ? o.slot : 1 - o.slot;
    if (running === o.slot) {
      const seq = o.sectors[o.active].seq;
      if (seq >= 0xFFFFFFFE) return refuse('otadata', t('dm.refuse_otadata_seq', {seq}), t('dm.refuse_otadata_seq_detail'));
      const sector = 1 - o.active;
      otadata = {region: `otadata${sector}`, label: t('dm.label_otadata_sector', {i: sector}), role: 'otadata_sector',
        offset: OTADATA.offset + sector * SECTOR, length: SECTOR, bytes: otadataSector(seq + 1),
        what: t('dm.write_otadata_next', {seq: seq + 1, slot: slotName(1 - running)})};
    }
    // Otherwise otadata already selects the slot written (its image is not valid now): it stays as it is.
  } else {
    running = usable(0) ? 0 : 1;
    const target = 1 - running;
    otadata = {region: 'otadata', label: 'otadata', role: 'otadata', offset: OTADATA.offset, length: OTADATA.size,
      bytes: freshOtadata(target), what: t(target ? 'dm.write_otadata_fresh1' : 'dm.write_otadata_fresh0')};
  }
  const slot = 1 - running;
  const target = flash.slots[slot];
  const writes = [
    {region: slotName(slot), label: slotName(slot), role: 'app', offset: SLOTS[slot].offset, length: release.app.length,
      what: t('dm.write_app_slot', {version, slot: slotName(slot), image: describeImage(target)})},
    ...(otadata ? [otadata] : []),
  ];
  const notes = [t('dm.note_other_slot', {slot: slotName(slot)})];
  if (flash.slots[running].kind === 'sonoff') notes.push(t('dm.note_sonoff_other', {slot: slotName(running)}));
  notes.push(t('dm.note_no_trial'));
  const boot = o.active < 0 ? t('dm.other_no_entry')
    : running === o.slot ? t('dm.other_boots', {slot: slotName(running), image: describeImage(flash.slots[running])})
    : t('dm.other_falls_back', {selected: slotName(o.slot), image: describeImage(flash.slots[o.slot]), slot: slotName(running)});
  return {slot, bootSlot: slotName(running), installed: target.appDesc?.version ?? null, releaseVersion: version,
    action: 'install', code: 'other-slot', writes, keeps: KEPT(writes), notes,
    title: t('dm.other_title', {slot: slotName(slot)}),
    detail: t('dm.other_detail', {s0: describeEntry(o.sectors[0]), s1: describeEntry(o.sectors[1]), boot, slot: slotName(slot),
      image: describeImage(target)})};
}

// Another table than SONOFF's at 0x8000 (another firmware's layout, SONOFF's newer one, an erased chip): the full
// install of SONOFF's layout, which the hub is built for.
function relayout(flash, release, refuse) {
  const version = release.image.appDesc.version;
  if (!release.stockTableOk) return refuse('release', t('dm.refuse_stock_table'), t('dm.refuse_stock_table_detail', {want: release.tableSha256}));
  const rel = release.bootloader;
  if (rel && !rel.valid) return refuse('release', t('dm.refuse_release_bootloader'), rel.problems.join('; '));
  if (!rel && !flash.bootloader?.valid) {
    return refuse('bootloader', t('dm.refuse_bootloader'), t('dm.refuse_bootloader_detail', {image: describeBootloader(flash.bootloader)}));
  }
  // Entries that parse are compared even when the table is damaged: a region it had as it is keeps its data.
  const old = flash.table.entries;
  const same = (r) => old.some((e) => e.label === r.label && e.type === r.type && e.subtype === r.subtype &&
    e.offset === r.offset && e.size === r.size && !e.flags);
  const writes = [
    {region: 'ota_0', label: 'ota_0', role: 'app', offset: SLOTS[0].offset, length: release.app.length,
      what: t('dm.write_app_relayout', {version})},
    ...DATA_REGIONS.filter((r) => !same(r)).map((r) => ({region: r.label, label: t('dm.label_erase', {label: r.label}),
      role: 'erase', erase: true, offset: r.offset, length: r.size, what: t(ERASE_WHAT[r.label])})),
    {region: 'otadata', label: 'otadata', role: 'otadata', offset: OTADATA.offset, length: OTADATA.size,
      bytes: freshOtadata(0), what: t('dm.write_otadata_fresh0')},
    ...(rel ? [{region: 'bootloader', label: t('dm.label_bootloader'), role: 'bootloader', offset: BOOTLOADER.offset,
      length: rel.bytes.length, bytes: rel.bytes, what: t('dm.write_bootloader', {size: mib(rel.flashBytes)})}] : []),
    {region: 'table', label: t('dm.label_table'), role: 'table', offset: TABLE.offset, length: TABLE.length,
      bytes: release.stockTable, what: t('dm.write_table')},
  ];
  const notes = [];
  if (!rel) {
    notes.push(t('dm.note_keep_bootloader', {image: describeBootloader(flash.bootloader)}));
    if (flash.bootloader.flashBytes && flash.bootloader.flashBytes < FLASH_BYTES) {
      notes.push(t('dm.note_bootloader_small', {size: mib(flash.bootloader.flashBytes)}));
    }
    if (!flash.table.valid) notes.push(t('dm.note_no_table'));
  }
  notes.push(t('dm.note_relayout_back'), t('dm.note_no_trial'));
  const problems = flash.table.ok ? [t('dm.refuse_table_bytes_detail', {got: flash.table.sha256, want: release.tableSha256})]
    : flash.table.problems;
  return {slot: 0, bootSlot: null, installed: null, releaseVersion: version, action: 'install', code: 'relayout', writes,
    keeps: KEPT(writes, true), notes, title: t('dm.relayout_title'), detail: t('dm.relayout_detail', {problems: problems.join('; ')})};
}

export function describeEntry(e) {
  if (e.sectorBlank) return t('dm.entry_blank');
  if (e.blank) return t('dm.entry_other');
  const states = {0: 'NEW', 1: 'PENDING_VERIFY', 2: 'VALID', 3: 'INVALID', 4: 'ABORTED', 4294967295: 'UNDEFINED'};
  return t(e.valid ? 'dm.entry_valid' : 'dm.entry_invalid_seq', {seq: e.seq, state: states[e.state] ?? hex(e.state),
    crc: t(e.crcOk ? 'dm.crc_ok' : 'dm.crc_wrong'), slot: slotName(((e.seq - 1) >>> 0) % 2)});
}

// The only regions a write may touch: a whole app slot, an otadata sector or both, a data region of SONOFF's layout
// (erased), the bootloader region, the partition table. A write is erased in 4 KiB sectors from its offset up, so
// its rounded-up end must stay inside the region.
export function checkWrite(write) {
  const end = write.offset + Math.ceil(write.length / SECTOR) * SECTOR;
  const inside = (r) => write.offset === r.offset && end <= r.offset + r.size;
  const exact = (r) => write.offset === r.offset && write.length === r.size;
  const sector = (i) => write.offset === OTADATA.offset + i * SECTOR && write.length === SECTOR;
  const ok = write.length > 0 && (
    (write.role === 'app' && SLOTS.some(inside)) ||
    (write.role === 'otadata_ota1' && sector(1)) ||
    (write.role === 'otadata_sector' && (sector(0) || sector(1))) ||
    (write.role === 'otadata' && exact(OTADATA)) ||
    (write.role === 'erase' && write.erase === true && DATA_REGIONS.some(exact)) ||
    (write.role === 'bootloader' && inside(BOOTLOADER)) ||
    (write.role === 'table' && exact({offset: TABLE.offset, size: TABLE.length})));
  if (!ok) throw new Error(t('dm.refuse_write', {size: write.length, offset: hex(write.offset), role: write.role}));
  return true;
}

// The bytes a write puts there: its own (generated otadata, the table, the bootloader) or the release part `data`
// holds for its role; none for an erase.
export const writeBytes = (write, data) => write.erase ? null : write.bytes ?? data[write.role];

// The flash after the plan's writes (a copy): the page checks what the bootloader will then start.
export function applyWrites(flash, writes, data) {
  const out = flash.slice();
  for (const w of writes) {
    checkWrite(w);
    const end = w.offset + Math.ceil(w.length / SECTOR) * SECTOR;
    out.fill(0xFF, w.offset, end);
    if (!w.erase) out.set(writeBytes(w, data), w.offset);
  }
  return out;
}

// After the writes: SONOFF's table, and the slot otadata selects holds the release's app, valid (and a full install
// leaves a valid bootloader).
export async function expectedAfter(flash, plan, data) {
  const after = await analyzeFlash(applyWrites(flash, plan.writes, data));
  const otadata = after.otadata;
  const image = otadata.active < 0 ? null : after.slots[otadata.slot];
  const ok = !!image && after.table.ok && otadata.slot === plan.slot && image.valid && image.appDesc?.version === plan.releaseVersion &&
    (plan.code !== 'relayout' || !!after.bootloader?.valid);
  return {ok, otadata, image, table: after.table};
}

// Without a backup (the expert mode) the page reads the table and otadata back after the writes instead: SONOFF's
// table, otadata selecting the slot written (each write was checked against the chip's MD5 already).
export function checkReadBack({table, otadata}, plan) {
  const problems = [];
  const stock = checkStockTable(table);
  if (!stock.ok) problems.push(t('dm.after_table', {problems: stock.problems.join('; ')}));
  const o = parseOtadata(otadata);
  if (o.active < 0 || o.slot !== plan.slot) {
    problems.push(t('dm.after_otadata', {got: o.active < 0 ? t('dmax.nothing') : slotName(o.slot), want: slotName(plan.slot)}));
  }
  return {ok: problems.length === 0, problems, otadata: o};
}
