// SONOFF Dongle Max (Dongle-M; release board `sonoff-dongle-max`, firmware `zrh-donglem`): what its flash holds and
// what the web flasher may write there. Pure functions over flash bytes, no I/O and no dependencies: index.html reads
// the chip with esptool-js and asks this module; tools/test_flasher_dmax.mjs feeds it images built from ESP-IDF's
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
export const mib = (n) => `${(n / 1048576).toFixed(n % 1048576 ? 2 : 0)} MiB`;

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
      problems.push(`unknown entry ${hex(magic)} at table offset ${hex(off)}`);
      break;
    }
  }
  if (!md5Entry) problems.push('no MD5 entry');
  else if (md5Entry.stored !== md5Entry.computed || !md5Entry.padOk) problems.push('its MD5 does not match its entries');
  if (!allFF(bytes.subarray(off, TABLE.length))) problems.push('data after the last entry');
  return {entries, md5: md5Entry, problems};
}

// SONOFF's stock table, entry for entry (labels, types, offsets, sizes, no flags such as `encrypted`).
export function checkStockTable(bytes) {
  const table = parsePartitionTable(bytes);
  const problems = [...table.problems];
  const describe = (e) => `${e.label} (type ${hex(e.type)}/${hex(e.subtype)}) at ${hex(e.offset)}, ${hex(e.size)} B`;
  if (table.entries.length !== STOCK_LAYOUT.length) {
    problems.push(`${table.entries.length} partitions, SONOFF's table has ${STOCK_LAYOUT.length}`);
  }
  STOCK_LAYOUT.forEach((want, i) => {
    const got = table.entries[i];
    if (!got) return;
    if (got.label !== want.label || got.type !== want.type || got.subtype !== want.subtype || got.offset !== want.offset ||
        got.size !== want.size || got.flags !== 0) {
      problems.push(`partition ${i + 1} is ${describe(got)}${got.flags ? ` with flags ${hex(got.flags)}` : ''}, expected ${describe(want)}`);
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
  if (!bytes || bytes.length !== SECTOR) return {ok: false, problems: [`${bytes ? bytes.length : 0} B, expected one 4 KiB sector`]};
  const e = parseOtaEntry(bytes);
  if (!e.valid) problems.push('its entry is not valid (CRC or state)');
  if (e.seq !== 2) problems.push(`its seq is ${e.seq}, expected 2`);
  if (!allFF(bytes.subarray(32))) problems.push('data after the entry');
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
  if (bytes.length < 24 || bytes[0] !== IMAGE_MAGIC) return {blank: false, problems: ['no ESP image (magic byte)']};
  const header = {segments: bytes[1], spiMode: bytes[2], spiSpeed: bytes[3] & 0xF, spiSize: bytes[3] >> 4,
    entry: u32(bytes, 4), chipId: u16(bytes, 12), minRev: bytes[14], minRevFull: u16(bytes, 15),
    maxRevFull: u16(bytes, 17), hashAppended: bytes[23] === 1};
  const image = {blank: false, header, problems: [], segments: []};
  // esp_app_desc_t opens segment 0 (the DROM segment), right after the two headers.
  if (bytes.length >= 32 + 256 && u32(bytes, 28) >= 256) image.appDesc = parseAppDesc(bytes.subarray(32, 32 + 256));
  if (header.segments === 0 || header.segments > 16) {
    image.problems.push(`${header.segments} segments`);
    return image;
  }
  const limit = Math.min(bytes.length, maxLength);
  let pos = 24, checksum = 0xEF;
  for (let i = 0; i < header.segments; i++) {
    if (pos + 8 > limit) { image.problems.push('truncated (segment header)'); return image; }
    const loadAddr = u32(bytes, pos), length = u32(bytes, pos + 4);
    pos += 8;
    if (length % 4 || pos + length > limit) {
      image.problems.push(length % 4 ? `segment ${i} length ${hex(length)} not word-aligned` : 'truncated (segment data)');
      return image;
    }
    for (let k = pos; k < pos + length; k++) checksum ^= bytes[k];
    image.segments.push({loadAddr, length});
    pos += length;
  }
  const checksumEnd = (pos + 1 + 15) & ~15;
  image.length = checksumEnd + (header.hashAppended ? 32 : 0);
  if (image.length > limit) { image.problems.push(`${image.length} B, more than the ${limit} B it may take`); return image; }
  image.checksumOk = bytes[checksumEnd - 1] === checksum;
  if (!image.checksumOk) image.problems.push('checksum mismatch');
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
    if (!image.hashOk) image.problems.push('SHA-256 mismatch');
  }
  if (image.header.chipId !== ESP32_CHIP_ID) image.problems.push(`for chip id ${image.header.chipId}, not the ESP32`);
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

export async function analyzeSlot(flash, slot) {
  const image = await verifyImage(flash.subarray(slot.offset, slot.offset + slot.size), slot.size);
  return {...image, slot: slot.label, offset: slot.offset, kind: kindOf(image)};
}

// Everything the decision needs, from a whole-flash read (the verified backup).
export async function analyzeFlash(flash) {
  if (!(flash instanceof Uint8Array) || flash.length !== FLASH_BYTES) throw new Error(`expected the whole 16 MiB flash, got ${flash?.length} B`);
  const tableBytes = flash.subarray(TABLE.offset, TABLE.offset + TABLE.length);
  const table = {...checkStockTable(tableBytes), sha256: toHex(await sha256(tableBytes))};
  const otadata = parseOtadata(flash.subarray(OTADATA.offset, OTADATA.offset + OTADATA.size));
  const slots = [];
  for (const slot of SLOTS) slots.push(await analyzeSlot(flash, slot));
  return {table, otadata, slots};
}

// The release's two parts: the app (a valid zrh-donglem ESP32 image that fits a slot) and the otadata-ota1 sector.
export async function analyzeRelease({app, otadata, tableSha256 = null}) {
  const image = await verifyImage(app, SLOTS[1].size);
  const kind = kindOf(image);
  const problems = [...image.problems];
  if (kind !== 'hub') problems.push(`its version is ${JSON.stringify(image.appDesc?.version ?? null)}, not ${HUB_PREFIX}…`);
  if (app.length > SLOTS[1].size) problems.push('larger than an app slot');
  return {app, image, kind, ok: problems.length === 0, problems, otadata: otadata ?? null,
    otadataCheck: otadata ? checkReleaseOtadata(otadata) : {ok: false, problems: ['missing']}, tableSha256};
}

const slotName = (i) => SLOTS[i].label;
const describeImage = (img) => img.blank ? 'empty' : img.appDesc
  ? `${img.kind === 'sonoff' ? "SONOFF's application" : img.kind === 'hub' ? 'the hub' : 'another application'} ` +
    `${img.appDesc.project} ${img.appDesc.version}${img.valid ? '' : ' (damaged: ' + img.problems.join(', ') + ')'}`
  : `no application (${img.problems.join(', ')})`;
export {describeImage};

const KEPT = (writes) => {
  const written = new Set(writes.map((w) => w.region));
  return [
    `bootloader at ${hex(BOOTLOADER.offset)} (SONOFF's ESP-IDF v5.2.1 second stage)`,
    `partition table at ${hex(TABLE.offset)}`,
    `nvs at ${hex(STOCK_LAYOUT[0].offset)} (SONOFF's settings and credentials, the hub's namespace zrh)`,
    ...[0, 1].filter((i) => !written.has(`otadata${i}`)).map((i) => `otadata sector ${i} at ${hex(OTADATA.offset + i * SECTOR)}`),
    `phy_init at ${hex(STOCK_LAYOUT[2].offset)}`,
    ...[0, 1].filter((i) => !written.has(slotName(i))).map((i) => `${slotName(i)} at ${hex(SLOTS[i].offset)}`),
    `files at ${hex(STOCK_LAYOUT[5].offset)} (SONOFF's LittleFS, or the hub's data once claimed)`,
  ];
};

// The chip itself, before anything is read: an ESP32 with 16 MiB flash (esptool-js CHIP_NAME, the flash ID's size).
export function checkChip(chip) {
  if (chip.name !== 'ESP32') {
    return {code: 'chip', title: `This is an ${chip.name}, not the Dongle Max's ESP32.`,
      detail: 'Pick the dongle\'s port (CP2102N, "SONOFF Dongle Max MG24"): nothing is written.'};
  }
  if (chip.flashBytes !== FLASH_BYTES) {
    return {code: 'flash-size', title: `The chip reports ${chip.flashBytes ? mib(chip.flashBytes) : 'an unreadable'} flash, the Dongle Max has 16 MiB.`,
      detail: 'This is not a SONOFF Dongle Max, or its flash cannot be read reliably: nothing is written.'};
  }
  return null;
}

// Refusals that come from the dongle itself, not from the chosen release: no other version would be accepted.
export const DEVICE_REFUSALS = new Set(['chip', 'flash-size', 'partition-table', 'otadata', 'sonoff-state', 'unrecognised']);

// Why the page must not reset the dongle into its application now (leaving the flow, a refusal, Disconnect), or
// null when it may. The bootloader rejects a slot whose image is not valid and starts the other one, and SONOFF's
// application there reformats the hub's data in files. So the dongle stays in its ROM loader while a write the page
// started has not completed and been verified, and, before any write, while the slot otadata selects holds no
// valid image or otadata selects none (`flash`: analyzeFlash() of the backup; unknown before the backup).
export function resetHazard({writeStarted = false, writeCompleted = false, flash = null} = {}) {
  if (writeCompleted) return null;
  if (writeStarted) return 'a write the page started has not completed: its region may hold a partly written image';
  if (!flash) return null;
  if (flash.otadata.active < 0) return 'otadata selects no slot';
  const image = flash.slots[flash.otadata.slot];
  return image.valid ? null : `${slotName(flash.otadata.slot)}, the slot otadata selects, holds ${describeImage(image)}`;
}

export const mayResetToApp = (state) => resetHazard(state) === null;

// What to write, or why not. `chip`: {name (esptool-js CHIP_NAME), flashBytes (from the flash ID), revMajor}.
// Returns {action: 'update' | 'install' | 'refuse', code, title, detail, slot, writes, keeps, notes, ...}; a refusal
// has `device: true` when it comes from the dongle's state (DEVICE_REFUSALS).
// Writes are only ever an app into ota_0/ota_1 and, for the first install, otadata sector 1; nothing is erased
// beyond the 4 KiB sectors a write covers.
export function decide({chip, flash, release}) {
  const refuse = (code, title, detail) => ({action: 'refuse', code, device: DEVICE_REFUSALS.has(code), title, detail,
    writes: [], keeps: [], notes: []});
  const wrongChip = checkChip(chip);
  if (wrongChip) return refuse(wrongChip.code, wrongChip.title, wrongChip.detail);
  if (!flash.table.ok) {
    return refuse('partition-table', "The partition table at 0x8000 is not SONOFF's stock table.",
      `${flash.table.problems.join('; ')}. The hub only installs on SONOFF's unchanged table (nvs 0x1C000, otadata 0x5C000, ` +
      'phy_init 0x5E000, ota_0 0x60000, ota_1 0x660000, files 0xC60000): nothing is written.');
  }
  if (release.tableSha256 && flash.table.sha256 !== release.tableSha256) {
    return refuse('partition-table', "The partition table at 0x8000 is not byte-identical to SONOFF's stock table.",
      `Its SHA-256 is ${flash.table.sha256}, the release expects ${release.tableSha256}: nothing is written.`);
  }
  if (!release.ok) return refuse('release', 'The release\'s app image cannot be installed.', release.problems.join('; '));
  const fits = chipRevisionFits(release.image.header, chip.revMajor);
  if (fits !== true) {
    const rev = (n) => `v${Math.floor(n / 100)}.${n % 100}`;
    const {minRevFull, maxRevFull} = release.image.header;
    const range = `${rev(minRevFull)}${maxRevFull && maxRevFull !== 0xFFFF ? ` to ${rev(maxRevFull)}` : ' or later'}`;
    return refuse('chip-revision', `The image needs ESP32 revision ${range}; the chip is revision v${chip.revMajor ?? '?'}${fits === null ? '.x (minor revision unknown)' : ''}.`,
      'SONOFF\'s bootloader would refuse the image and start the other slot: nothing is written.');
  }
  const o = flash.otadata;
  if (o.active < 0) {
    return refuse('otadata', 'otadata (0x5C000) holds no valid entry.',
      `Sector 0: ${describeEntry(o.sectors[0])}; sector 1: ${describeEntry(o.sectors[1])}. The bootloader then tries ota_0 and ota_1 in turn; ` +
      'neither install route of docs/dongle-max.md is made for this state: nothing is written.');
  }
  const slot = o.slot;
  const image = flash.slots[slot];
  const other = flash.slots[1 - slot];
  const installed = image.appDesc?.version ?? null;
  const base = {slot, bootSlot: slotName(slot), installed, releaseVersion: release.image.appDesc.version};
  if (image.kind === 'hub') {
    const writes = [{region: slotName(slot), label: slotName(slot), role: 'app', offset: SLOTS[slot].offset, length: release.app.length,
      what: `the release's app (${release.image.appDesc.version}) into ${slotName(slot)}, the slot that boots, replacing ${installed}`}];
    const notes = [];
    if (!image.valid) notes.push(`The image in ${slotName(slot)} is damaged (${image.problems.join(', ')}): the bootloader starts ${slotName(1 - slot)} instead (${describeImage(other)}). Writing the release's app into ${slotName(slot)} makes it boot again.`);
    const cmp = compareVersions(versionOf(installed), versionOf(release.image.appDesc.version));
    if (cmp === 1) {
      notes.push(`Downgrade: ${installed} → ${release.image.appDesc.version}.` +
        (compareVersions(versionOf(release.image.appDesc.version), '0.5.0') < 0
          ? ' Downgrading to 0.4.x after the store\'s journal has extended (hub/system store.journal_extended) requires erasing the store.' : ''));
    }
    if (other.kind === 'sonoff') {
      notes.push(`${slotName(1 - slot)} still holds SONOFF's application. If this write is interrupted, the bootloader starts it, and SONOFF's firmware reformats the hub's data in files: then do not unplug, install again (the backup holds files as it is now).`);
    }
    return {...base, action: 'update', code: 'hub-slot', writes, keeps: KEPT(writes), notes, downgrade: cmp === 1,
      title: `Update: the hub runs from ${slotName(slot)}; the release's app goes into that slot, otadata stays as it is.`,
      detail: `otadata selects ${slotName(slot)} (sector ${o.active}, seq ${o.sectors[o.active].seq}), which holds ${describeImage(image)}. ` +
        'The same write recovers a hub that restarts at every boot (0.5.0 on SONOFF\'s EmberZNet NCP: "stack overflow in task main").'};
  }
  if (image.kind === 'sonoff' && image.valid) {
    if (slot === 0 && o.stock) {
      if (!release.otadataCheck.ok) return refuse('release', 'The release\'s otadata-ota1 part cannot be used.', release.otadataCheck.problems.join('; '));
      const writes = [
        {region: 'ota_1', label: 'ota_1', role: 'app', offset: SLOTS[1].offset, length: release.app.length,
          what: `the release's app (${release.image.appDesc.version}) into ota_1 (now ${describeImage(other)}), verified before the next step`},
        {region: 'otadata1', label: 'otadata sector 1', role: 'otadata_ota1', offset: OTADATA.offset + SECTOR, length: SECTOR,
          what: "the release's otadata sector 1 (seq 2, VALID): the bootloader then starts ota_1"},
      ];
      return {...base, slot: 1, action: 'install', code: 'first-install', writes, keeps: KEPT(writes),
        notes: ["SONOFF's application stays in ota_0. Back to it: the console command stock confirm, or this backup's otadata sector 1 (0x5D000, 4 KiB) written back.",
          'No trial boot: an image that starts and then fails is not reverted; the way back is USB (this page, or the backup).'],
        title: "First install: SONOFF's firmware runs from ota_0 with the stock otadata; the hub goes into ota_1.",
        detail: `otadata sector 0 holds SONOFF's seq 1 (ota_0: ${describeImage(image)}), sector 1 is blank. ` +
          'The app is written and verified first; only then the otadata sector that selects it.'};
    }
    return refuse('sonoff-state', `SONOFF's application runs from ${slotName(slot)}, but otadata is not the stock state the install is made for.`,
      `otadata: sector 0 ${describeEntry(o.sectors[0])}, sector 1 ${describeEntry(o.sectors[1])}; ${slotName(slot)} holds ${describeImage(image)}, ` +
      `${slotName(1 - slot)} holds ${describeImage(other)}. After SONOFF's own updater moved its application to ota_1, a write to ota_1 ` +
      'would overwrite the running application; after stock confirm or a hub self-update (seq 3 and up) the release\'s seq 2 sector is never ' +
      'booted. docs/dongle-max.md: flash nothing; go back to the stock slots first (SONOFF Dongle Flasher, or the backup\'s otadata).');
  }
  return refuse('unrecognised', `${slotName(slot)}, the slot otadata selects, holds ${describeImage(image)}.`,
    `Neither the hub (${HUB_PREFIX}…) nor SONOFF's application (project ${SONOFF_PROJECT}) in a state this page knows: nothing is written.`);
}

export function describeEntry(e) {
  if (e.sectorBlank) return 'blank';
  if (e.blank) return 'no entry (other data in the sector)';
  const states = {0: 'NEW', 1: 'PENDING_VERIFY', 2: 'VALID', 3: 'INVALID', 4: 'ABORTED', 4294967295: 'UNDEFINED'};
  return `seq ${e.seq} (${states[e.state] ?? hex(e.state)}, CRC ${e.crcOk ? 'ok' : 'wrong'}${e.valid ? `, selects ${slotName(((e.seq - 1) >>> 0) % 2)}` : ', not valid'})`;
}

// The only regions a write may touch: a whole app slot, or otadata sector 1 (the first install). A write is
// erased in 4 KiB sectors from its offset up, so its rounded-up end must stay inside the region.
export function checkWrite(write) {
  const end = write.offset + Math.ceil(write.length / SECTOR) * SECTOR;
  const inside = (r) => write.offset === r.offset && end <= r.offset + r.size;
  const ok = write.length > 0 && (
    (write.role === 'app' && SLOTS.some(inside)) ||
    (write.role === 'otadata_ota1' && write.length === SECTOR && write.offset === OTADATA.offset + SECTOR));
  if (!ok) throw new Error(`refusing to write ${write.length} B at ${hex(write.offset)} (${write.role}): outside an app slot and otadata sector 1`);
  return true;
}

// The flash after the plan's writes (a copy): the page checks what the bootloader will then start.
export function applyWrites(flash, writes, data) {
  const out = flash.slice();
  for (const w of writes) {
    checkWrite(w);
    const bytes = data[w.role];
    const end = w.offset + Math.ceil(w.length / SECTOR) * SECTOR;
    out.fill(0xFF, w.offset, end);
    out.set(bytes, w.offset);
  }
  return out;
}

// After the writes: the slot otadata selects must hold the release's app, valid.
export async function expectedAfter(flash, plan, data) {
  const after = applyWrites(flash, plan.writes, data);
  const otadata = parseOtadata(after.subarray(OTADATA.offset, OTADATA.offset + OTADATA.size));
  const image = otadata.active < 0 ? null : await analyzeSlot(after, SLOTS[otadata.slot]);
  const ok = !!image && otadata.slot === plan.slot && image.valid && image.appDesc?.version === plan.releaseVersion;
  return {ok, otadata, image};
}
