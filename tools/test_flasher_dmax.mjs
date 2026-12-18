// node --test tools/test_flasher_dmax.mjs
// The SONOFF Dongle Max flow of the web flasher (docs/flasher/dmax.js): the flash states of
// zigbee-rs-hub docs/dongle-max.md, built from ESP-IDF's formats (no data of any real dongle).
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {createHash, webcrypto} from 'node:crypto';
import * as dmax from '../docs/flasher/dmax.js';
import {setLang} from '../docs/flasher/i18n.js';

globalThis.crypto ??= webcrypto;

const sha256hex = (b) => createHash('sha256').update(b).digest('hex');
const le32 = (n) => { const b = new Uint8Array(4); new DataView(b.buffer).setUint32(0, n >>> 0, true); return b; };
const le16 = (n) => new Uint8Array([n & 0xFF, n >> 8]);
const concat = (...parts) => {
  const out = new Uint8Array(parts.reduce((n, p) => n + p.length, 0));
  let o = 0;
  for (const p of parts) { out.set(p, o); o += p.length; }
  return out;
};
const text = (s, n) => { const b = new Uint8Array(n); b.set(new TextEncoder().encode(s).subarray(0, n)); return b; };
const filler = (n, seed) => Uint8Array.from({length: n}, (_, i) => (i * 131 + seed * 17 + (i >> 7)) & 0xFF);

// gen_esp32part.py: 32-byte entries, the MD5 entry, 0xFF up to 0xC00.
function partitionTable(rows) {
  const entries = rows.map((r) => concat(new Uint8Array([0xAA, 0x50, r.type, r.subtype]), le32(r.offset), le32(r.size),
    text(r.label, 16), le32(r.flags ?? 0)));
  const body = concat(...entries);
  const md5 = createHash('md5').update(body).digest();
  const table = new Uint8Array(0xC00).fill(0xFF);
  table.set(concat(body, new Uint8Array([0xEB, 0xEB]), new Uint8Array(14).fill(0xFF), md5));
  return table;
}
const STOCK_TABLE = partitionTable(dmax.STOCK_LAYOUT);
// The release manifests' stock_partition_table.sha256 (zigbee-rs-hub tools/release-images.py).
const STOCK_TABLE_SHA256 = '639d27a0418b260e0242fa6d4c93514bf5273c2ffd22f6229066ebac21f3ca66';

// esp_image_header_t + a DROM segment opening with esp_app_desc_t + an IROM segment, checksum, SHA-256.
function appImage({version, project = 'libespidf', idf = 'v5.5.1', minRev = 300, maxRev = 399, chipId = 0, size = 0}) {
  const desc = concat(le32(dmax.APP_DESC_MAGIC), le32(0), new Uint8Array(8), text(version, 32), text(project, 32),
    text('12:00:00', 16), text('Dec  5 2026', 16), text(idf, 32), new Uint8Array(32), new Uint8Array(80));
  const seg0 = concat(desc, filler(256, 1));
  const seg1 = filler(1024 + size, 2);
  const header = concat(new Uint8Array([0xE9, 2, 0x02, 0x40]), le32(0x40081000), new Uint8Array([0xEE, 0, 0, 0]),
    le16(chipId), new Uint8Array([Math.floor(minRev / 100)]), le16(minRev), le16(maxRev), new Uint8Array(4), new Uint8Array([1]));
  const body = concat(header, le32(0x3F400020), le32(seg0.length), seg0, le32(0x400D0020), le32(seg1.length), seg1);
  let checksum = 0xEF;
  for (const b of [seg0, seg1]) for (const x of b) checksum ^= x;
  const padded = new Uint8Array((body.length + 1 + 15) & ~15);
  padded.set(body);
  padded[padded.length - 1] = checksum;
  return concat(padded, createHash('sha256').update(padded).digest());
}

const SONOFF = appImage({version: '1.0.7', project: 'Dongle-M', idf: 'v5.2.1'});
const SONOFF_NEWER = appImage({version: '1.0.8', project: 'Dongle-M', idf: 'v5.2.1'});
const hub = (v) => appImage({version: `zrh-donglem-${v}`});
const RELEASE_APP = hub('0.6.0');
const RELEASE_OTADATA = dmax.otadataSector(2);
const BLANK = new Uint8Array(dmax.SECTOR).fill(0xFF);
// eFuse BLK0 words 0 and 6 of a unit without flash encryption or secure boot (the lab unit reads 0 in those fields).
const PLAIN = dmax.efuseSecurity({rdata0: 0, rdata6: 0});
const CHIP = {name: 'ESP32', flashBytes: dmax.FLASH_BYTES, revMajor: 3, security: PLAIN};
// A second-stage bootloader stand-in: an ESP32 image (header, segments, checksum, SHA-256) for 16 MB (spi_size 4).
const BOOT = appImage({version: 'bootloader', project: 'bootloader'});
const boot4mb = () => { const b = appImage({version: 'bootloader', project: 'bootloader'}); b[3] = 0x20; return rehash(b); };
// The image's checksum stays (it covers segment data only); its appended SHA-256 is computed again.
function rehash(image) {
  const body = image.subarray(0, image.length - 32);
  return concat(body, createHash('sha256').update(body).digest());
}

function flash({table = STOCK_TABLE, otadata = [dmax.otadataSector(1), BLANK], ota0 = SONOFF, ota1 = null, bootloader = BOOT}) {
  const f = new Uint8Array(dmax.FLASH_BYTES).fill(0xFF);
  if (bootloader) f.set(bootloader, dmax.BOOTLOADER.offset);
  f.set(table, dmax.TABLE.offset);
  f.set(otadata[0], dmax.OTADATA.offset);
  f.set(otadata[1], dmax.OTADATA.offset + dmax.SECTOR);
  if (ota0) f.set(ota0, dmax.SLOTS[0].offset);
  if (ota1) f.set(ota1, dmax.SLOTS[1].offset);
  return f;
}

async function plan(state, {chip = CHIP, app = RELEASE_APP, otadata = RELEASE_OTADATA, tableSha256 = STOCK_TABLE_SHA256, bootloader = null} = {}) {
  const release = await dmax.analyzeRelease({app, otadata, tableSha256, bootloader});
  const result = dmax.decide({chip, flash: await dmax.analyzeFlash(state), release});
  return result;
}

const DATA = {app: RELEASE_APP, otadata_ota1: RELEASE_OTADATA};
const writesOf = (p) => p.writes.map((w) => [w.role, w.offset, w.length]);

test('primitives agree with ESP-IDF and the released files', () => {
  // Sector 0 of SONOFF's stock otadata: seq 1, CRC 0x4743989A (esp_rom_crc32_le(UINT32_MAX, &seq, 4)).
  assert.equal(dmax.crc32le(le32(1)), 0x4743989A);
  // The release's otadata-ota1 part (hub-v0.6.0, zrh-donglem-0.6.0-otadata-ota1.bin) is seq 2, VALID.
  assert.equal(sha256hex(dmax.otadataSector(2)), '27d37171903e36378b7298a5917998c7282bb21a270484860a7e83f41a00a214');
  assert.equal(sha256hex(STOCK_TABLE), STOCK_TABLE_SHA256);
  // What a full install writes at 0x8000: the release's stock_partition_table, byte for byte.
  assert.equal(sha256hex(dmax.stockTable()), STOCK_TABLE_SHA256);
  for (const n of [0, 1, 55, 56, 63, 64, 65, 119, 120, 1 << 20]) {
    const data = filler(n, n);
    assert.equal(dmax.md5(data), createHash('md5').update(data).digest('hex'), `md5 of ${n} B`);
  }
});

test('otadata selects the slot the way the bootloader does', () => {
  const two = (a, b) => concat(a, b);
  assert.deepEqual(pick(dmax.parseOtadata(two(dmax.otadataSector(1), BLANK))), {active: 0, slot: 0, rule: 'entry', stock: true});
  assert.deepEqual(pick(dmax.parseOtadata(two(dmax.otadataSector(1), RELEASE_OTADATA))), {active: 1, slot: 1, rule: 'entry', stock: false});
  assert.deepEqual(pick(dmax.parseOtadata(two(dmax.otadataSector(3, dmax.OTA_STATE.UNDEFINED), RELEASE_OTADATA))), {active: 0, slot: 0, rule: 'entry', stock: false});
  // Equal seq: sector 0 wins. INVALID/ABORTED entries and bad CRCs are not valid; both blank: ota_0 ("initial").
  assert.equal(dmax.parseOtadata(two(dmax.otadataSector(2), dmax.otadataSector(2))).active, 0);
  assert.equal(dmax.parseOtadata(two(dmax.otadataSector(1), dmax.otadataSector(2, dmax.OTA_STATE.ABORTED))).slot, 0);
  assert.deepEqual(pick(dmax.parseOtadata(two(dmax.otadataSector(1), dmax.otadataSector(2, dmax.OTA_STATE.INVALID)))),
    {active: 0, slot: 0, rule: 'entry', stock: false});
  assert.equal(dmax.parseOtadata(two(dmax.otadataSector(2, dmax.OTA_STATE.INVALID), BLANK)).rule, 'initial');
  assert.deepEqual(pick(dmax.parseOtadata(two(BLANK, BLANK))), {active: -1, slot: 0, rule: 'initial', stock: false});
  const badCrc = dmax.otadataSector(1);
  badCrc[28] ^= 1;
  assert.deepEqual(pick(dmax.parseOtadata(two(badCrc, BLANK))), {active: -1, slot: 0, rule: 'invalid', stock: false});
});
const pick = ({active, slot, rule, stock}) => ({active, slot, rule, stock});

test('stock unit: the app into ota_1 first, then otadata sector 1', async () => {
  const state = flash({});
  const p = await plan(state);
  assert.equal(p.action, 'install');
  assert.equal(p.slot, 1);
  assert.deepEqual(writesOf(p), [['app', 0x660000, RELEASE_APP.length], ['otadata_ota1', 0x5D000, 0x1000]]);
  assert.ok(p.keeps.some((k) => k.startsWith('otadata sector 0')) && p.keeps.some((k) => k.startsWith('ota_0')));
  assert.ok(!p.keeps.some((k) => k.startsWith('ota_1') || k.startsWith('otadata sector 1')));
  const after = await dmax.expectedAfter(state, p, DATA);
  assert.ok(after.ok);
  assert.equal(after.image.appDesc.version, 'zrh-donglem-0.6.0');
  // Only the two regions changed.
  const changed = dmax.applyWrites(state, p.writes, DATA);
  assert.deepEqual(changed.subarray(0, 0x5D000), state.subarray(0, 0x5D000));
  assert.deepEqual(changed.subarray(0x5E000, 0x660000), state.subarray(0x5E000, 0x660000));
  assert.deepEqual(changed.subarray(0xC60000), state.subarray(0xC60000));
});

test('hub in ota_1 after a USB install (seq 2 = the release\'s sector): the app into ota_1, otadata untouched', async () => {
  for (const installed of ['0.4.4', '0.5.0']) {
    const p = await plan(flash({otadata: [dmax.otadataSector(1), RELEASE_OTADATA], ota1: hub(installed)}));
    assert.equal(p.action, 'update', installed);
    assert.equal(p.slot, 1);
    assert.equal(p.installed, `zrh-donglem-${installed}`);
    assert.deepEqual(writesOf(p), [['app', 0x660000, RELEASE_APP.length]]);
    // SONOFF's application stays in ota_0: an interrupted write would hand the region to it.
    assert.ok(p.notes.some((n) => n.includes('reformats')));
    assert.equal(p.downgrade, false);
  }
});

test('hub in ota_0 after a self-update (seq 3 and up): the app into ota_0', async () => {
  const otadata = [dmax.otadataSector(3, dmax.OTA_STATE.UNDEFINED), RELEASE_OTADATA];
  const state = flash({otadata, ota0: hub('0.4.4'), ota1: hub('0.4.3')});
  const p = await plan(state);
  assert.equal(p.action, 'update');
  assert.equal(p.slot, 0);
  assert.deepEqual(writesOf(p), [['app', 0x60000, RELEASE_APP.length]]);
  assert.ok(!p.notes.some((n) => n.includes('reformats')));
  assert.ok((await dmax.expectedAfter(state, p, DATA)).ok);
  // seq 4 (a second self-update) selects ota_1 again.
  const p4 = await plan(flash({otadata: [dmax.otadataSector(3), dmax.otadataSector(4)], ota0: hub('0.4.3'), ota1: hub('0.4.4')}));
  assert.deepEqual([p4.action, p4.slot, p4.installed], ['update', 1, 'zrh-donglem-0.4.4']);
});

test('0.5.0 boot-loop unit (hub 0.5.0 in ota_0, booting from ota_0): 0.6.0 into ota_0, no otadata write', async () => {
  const state = flash({otadata: [dmax.otadataSector(3, dmax.OTA_STATE.UNDEFINED), RELEASE_OTADATA], ota0: hub('0.5.0'), ota1: hub('0.4.4')});
  const p = await plan(state);
  assert.deepEqual([p.action, p.code, p.slot, p.installed], ['update', 'hub-slot', 0, 'zrh-donglem-0.5.0']);
  assert.deepEqual(writesOf(p), [['app', 0x60000, RELEASE_APP.length]]);
  assert.match(p.detail, /stack overflow in task main/);
  const after = dmax.applyWrites(state, p.writes, DATA);
  assert.deepEqual(after.subarray(dmax.OTADATA.offset, dmax.OTADATA.offset + dmax.OTADATA.size),
    state.subarray(dmax.OTADATA.offset, dmax.OTADATA.offset + dmax.OTADATA.size));
  // The hub written into ota_0 by hand over the stock otadata (the recovery's own route): ota_0 again.
  const byHand = await plan(flash({ota0: hub('0.5.0')}));
  assert.deepEqual([byHand.action, byHand.slot], ['update', 0]);
});

test('a downgrade is allowed with a warning; a damaged hub image in the selected slot is rewritten', async () => {
  const older = await dmax.analyzeRelease({app: hub('0.4.4'), otadata: RELEASE_OTADATA, tableSha256: STOCK_TABLE_SHA256});
  const state = await dmax.analyzeFlash(flash({otadata: [dmax.otadataSector(1), RELEASE_OTADATA], ota1: hub('0.6.0')}));
  const p = dmax.decide({chip: CHIP, flash: state, release: older});
  assert.deepEqual([p.action, p.downgrade], ['update', true]);
  assert.ok(p.notes.some((n) => n.includes('requires erasing the store')));
  const damaged = hub('0.6.0');
  damaged[damaged.length - 40] ^= 0xFF;
  const d = await plan(flash({otadata: [dmax.otadataSector(1), RELEASE_OTADATA], ota1: damaged}));
  assert.deepEqual([d.action, d.slot], ['update', 1]);
  assert.ok(d.notes.some((n) => n.includes('damaged')));
});

test("SONOFF's own update in ota_1: the hub into ota_0, then otadata sector 0 with the next seq", async () => {
  // Its confirmed entry is byte-identical to the release's sector: only the image in ota_1 tells them apart.
  const state = flash({otadata: [dmax.otadataSector(1), RELEASE_OTADATA], ota1: SONOFF_NEWER});
  const p = await plan(state);
  assert.deepEqual([p.action, p.code, p.slot, p.bootSlot], ['install', 'other-slot', 0, 'ota_1']);
  assert.deepEqual(writesOf(p), [['app', 0x60000, RELEASE_APP.length], ['otadata_sector', 0x5C000, 0x1000]]);
  assert.equal(p.writes[1].bytes.length, dmax.SECTOR);
  assert.equal(dmax.parseOtaEntry(p.writes[1].bytes).seq, 3);
  // SONOFF's running application in ota_1 stays; an interrupted write would hand files to it.
  assert.ok(p.keeps.some((k) => k.startsWith('ota_1')) && p.notes.some((n) => n.includes('reformats')));
  const after = await dmax.expectedAfter(state, p, DATA);
  assert.ok(after.ok);
  assert.equal(after.otadata.slot, 0);
});

test('seq 3 in sector 0 with sector 1 blank is not the stock state; the first-install writes would not boot the hub there', async () => {
  const state = flash({otadata: [dmax.otadataSector(3), BLANK]});
  const p = await plan(state);
  // The next seq (4) in sector 1 selects ota_1; the release's seq 2 sector would not.
  assert.deepEqual([p.action, p.code, p.slot], ['install', 'other-slot', 1]);
  assert.deepEqual(writesOf(p), [['app', 0x660000, RELEASE_APP.length], ['otadata_sector', 0x5D000, 0x1000]]);
  assert.equal(dmax.parseOtaEntry(p.writes[1].bytes).seq, 4);
  assert.ok((await dmax.expectedAfter(state, p, DATA)).ok);
  // The stock unit's plan applied to it: seq 3 (ota_0) still outranks the release's seq 2, SONOFF's app keeps booting.
  const stock = await plan(flash({}));
  const after = await dmax.expectedAfter(state, stock, DATA);
  assert.equal(after.ok, false);
  assert.equal(after.otadata.slot, 0);
  // And a plan whose data are not the release's app: not what the bootloader would then start.
  assert.equal((await dmax.expectedAfter(flash({}), stock, {...DATA, app: hub('0.5.0')})).ok, false);
});

test('the dongle is reset into its application only when the bootloader would start a valid image', async () => {
  // Never after a write that started and did not complete; always after one that completed.
  assert.equal(dmax.resetHazard({}), null);
  assert.match(dmax.resetHazard({writeStarted: true}), /has not completed/);
  assert.equal(dmax.mayResetToApp({writeStarted: true}), false);
  assert.equal(dmax.mayResetToApp({writeStarted: true, writeCompleted: true}), true);
  const analysis = async (f) => dmax.analyzeFlash(f);
  assert.equal(dmax.resetHazard({flash: await analysis(flash({}))}), null);
  assert.match(dmax.resetHazard({writeStarted: true, flash: await analysis(flash({}))}), /has not completed/);
  // Nothing written yet, but the slot otadata selects holds no valid image (a write cut short earlier) or none is
  // selected: a restart would start the other slot.
  const cut = RELEASE_APP.slice(0, RELEASE_APP.length >> 1);
  for (const f of [flash({otadata: [dmax.otadataSector(1), RELEASE_OTADATA], ota1: cut}),
    flash({otadata: [dmax.otadataSector(1), RELEASE_OTADATA]}), flash({otadata: [BLANK, BLANK]})]) {
    assert.equal(dmax.mayResetToApp({flash: await analysis(f)}), false);
  }
  // Refusals from the dongle's state end the session; those of the chosen release do not.
  assert.equal((await plan(flash({}), {chip: {...CHIP, revMajor: 1}})).device, false);
  assert.equal((await plan(flash({}), {app: SONOFF})).device, false);
  const last = await plan(flash({otadata: [dmax.otadataSector(0xFFFFFFFE), BLANK], ota1: SONOFF}));
  assert.deepEqual([last.action, last.code, last.device], ['refuse', 'otadata', true]);
  // Another table: otadata at 0x5C000 is not otadata there; the dongle ran before and may be restarted.
  assert.equal(dmax.mayResetToApp({flash: await analysis(flash({table: new Uint8Array(0xC00).fill(0xFF), otadata: [BLANK, BLANK]}))}), true);
});

test('SONOFF back in ota_0 after stock confirm (seq 3): the hub into ota_1 again, seq 4 in sector 1', async () => {
  const state = flash({otadata: [dmax.otadataSector(3, dmax.OTA_STATE.UNDEFINED), RELEASE_OTADATA], ota1: hub('0.6.0')});
  const p = await plan(state);
  assert.deepEqual([p.action, p.code, p.slot, p.installed], ['install', 'other-slot', 1, 'zrh-donglem-0.6.0']);
  assert.deepEqual(writesOf(p), [['app', 0x660000, RELEASE_APP.length], ['otadata_sector', 0x5D000, 0x1000]]);
  assert.ok((await dmax.expectedAfter(state, p, DATA)).ok);
  // SONOFF in ota_0 with seq 1, but sector 1 not blank (an aborted update's entry): seq 2 over the aborted entry.
  const aborted = flash({otadata: [dmax.otadataSector(1), dmax.otadataSector(2, dmax.OTA_STATE.ABORTED)]});
  const a = await plan(aborted);
  assert.deepEqual([a.action, a.code, a.slot], ['install', 'other-slot', 1]);
  assert.deepEqual(a.writes[1].bytes, RELEASE_OTADATA);
  assert.ok((await dmax.expectedAfter(aborted, a, DATA)).ok);
});

test('corrupted or blank otadata: both sectors written fresh, the hub into ota_1 (or over a hub in ota_0)', async () => {
  const badCrc = dmax.otadataSector(1);
  badCrc[30] ^= 0x10;
  const garbage = filler(dmax.SECTOR, 9);
  for (const otadata of [[badCrc, BLANK], [BLANK, BLANK], [garbage, garbage]]) {
    const state = flash({otadata});
    const p = await plan(state);
    assert.deepEqual([p.action, p.code, p.slot], ['install', 'other-slot', 1]);
    assert.deepEqual(writesOf(p), [['app', 0x660000, RELEASE_APP.length], ['otadata', 0x5C000, 0x2000]]);
    assert.ok((await dmax.expectedAfter(state, p, DATA)).ok);
  }
  // The bootloader tries ota_0 first: a valid image there (here a hub) keeps running until ota_1 is verified.
  const hubThere = flash({otadata: [BLANK, BLANK], ota0: hub('0.5.0')});
  const p = await plan(hubThere);
  assert.deepEqual([p.slot, p.bootSlot], [1, 'ota_0']);
  assert.deepEqual(writesOf(p), [['app', 0x660000, RELEASE_APP.length], ['otadata', 0x5C000, 0x2000]]);
  assert.ok((await dmax.expectedAfter(hubThere, p, DATA)).ok);
  // Nothing valid in ota_0, SONOFF's application in ota_1 runs: the hub goes into ota_0.
  const onlyOta1 = flash({otadata: [BLANK, BLANK], ota0: null, ota1: SONOFF});
  const q = await plan(onlyOta1);
  assert.deepEqual([q.slot, q.bootSlot], [0, 'ota_1']);
  assert.deepEqual(writesOf(q), [['app', 0x60000, RELEASE_APP.length], ['otadata', 0x5C000, 0x2000]]);
  assert.ok((await dmax.expectedAfter(onlyOta1, q, DATA)).ok);
});

test('otadata selects a slot whose image is not valid: the bootloader runs the other one, which stays', async () => {
  // SONOFF's update in ota_1 damaged: the bootloader starts ota_0. The hub goes into ota_1, which otadata already
  // selects; an interrupted write leaves ota_1 invalid and ota_0 running, as now.
  const damaged = SONOFF_NEWER.slice();
  damaged[600] ^= 1;
  const state = flash({otadata: [dmax.otadataSector(1), RELEASE_OTADATA], ota1: damaged});
  const p = await plan(state);
  assert.deepEqual([p.action, p.code, p.slot, p.bootSlot], ['install', 'other-slot', 1, 'ota_0']);
  assert.deepEqual(writesOf(p), [['app', 0x660000, RELEASE_APP.length]]);
  assert.ok(p.keeps.some((k) => k.startsWith('ota_0')));
  assert.match(p.detail, /starts ota_0 instead/);
  assert.ok((await dmax.expectedAfter(state, p, DATA)).ok);
  // Cut short: the selected slot is still not valid, the running one untouched.
  const half = RELEASE_APP.length >> 1;
  const cut = dmax.applyWrites(state, [{...p.writes[0], length: half}], {app: RELEASE_APP.subarray(0, half)});
  const a = await dmax.analyzeFlash(cut);
  assert.deepEqual([a.otadata.slot, a.slots[1].valid, a.slots[0].valid], [1, false, true]);
});

test('another partition table: the full install of SONOFF\'s layout, erasing only what the old table did not have', async () => {
  const rows = dmax.STOCK_LAYOUT.map((r) => ({...r}));
  const shifted = rows.map((r) => r.label === 'ota_1' ? {...r, offset: 0x670000} : r);
  const encrypted = rows.map((r) => r.label === 'nvs' ? {...r, flags: 1} : r);
  const factory = [rows[0], {label: 'phy_init', type: 1, subtype: 1, offset: 0x5E000, size: 0x1000},
    {label: 'factory', type: 0, subtype: 0, offset: 0x60000, size: 0x100000}];
  // Another firmware's layout (nvs at 0x9000, apps from 0x10000, a SPIFFS) over SONOFF's regions.
  const other = [{label: 'nvs', type: 1, subtype: 2, offset: 0x9000, size: 0x5000}, {label: 'otadata', type: 1, subtype: 0, offset: 0xE000, size: 0x2000},
    {label: 'app0', type: 0, subtype: 0x10, offset: 0x10000, size: 0x300000}, {label: 'app1', type: 0, subtype: 0x11, offset: 0x310000, size: 0x300000},
    {label: 'spiffs', type: 1, subtype: 0x82, offset: 0x610000, size: 0x9F0000}];
  const badMd5 = STOCK_TABLE.slice();
  badMd5[0xD0] ^= 1;
  const trailing = STOCK_TABLE.slice();
  trailing[0xBFF] = 0;
  const cases = [
    [partitionTable(shifted), []], [partitionTable(encrypted), ['nvs']], [partitionTable(factory), ['files']],
    [partitionTable(other), ['nvs', 'phy_init', 'files']], [badMd5, [], true],
    [new Uint8Array(0xC00).fill(0xFF), ['nvs', 'phy_init', 'files'], true],
    // The layout parses as stock but the bytes differ from the release's table: the same regions, nothing erased.
    [trailing, []],
  ];
  for (const [table, erased, noTable = false] of cases) {
    // The old firmware's otadata and slots mean nothing there; the hub goes into ota_0 whatever they hold.
    const state = flash({table, otadata: [filler(dmax.SECTOR, 4), BLANK], ota0: filler(0x8000, 5)});
    const p = await plan(state);
    assert.deepEqual([p.action, p.code, p.slot], ['install', 'relayout', 0], JSON.stringify(erased));
    const regions = DMAX_REGIONS(erased);
    assert.deepEqual(writesOf(p), [['app', 0x60000, RELEASE_APP.length], ...regions, ['otadata', 0x5C000, 0x2000], ['table', 0x8000, 0xC00]]);
    assert.ok(p.keeps.some((k) => k.startsWith('bootloader')));
    const after = await dmax.expectedAfter(state, p, DATA);
    assert.ok(after.ok, JSON.stringify(erased));
    const written = dmax.applyWrites(state, p.writes, DATA);
    assert.equal(sha256hex(written.subarray(0x8000, 0x8C00)), STOCK_TABLE_SHA256);
    // What it neither writes nor erases stays: the bootloader, ota_1, and the data regions the old table had.
    assert.deepEqual(written.subarray(0x1000, 0x8000), state.subarray(0x1000, 0x8000));
    assert.deepEqual(written.subarray(0x660000, 0xC60000), state.subarray(0x660000, 0xC60000));
    if (!erased.includes('files')) assert.deepEqual(written.subarray(0xC60000), state.subarray(0xC60000));
    assert.equal(p.notes.some((n) => n.includes('not a valid partition table')), noTable);
  }
  const sha = await plan(flash({}), {tableSha256: '0'.repeat(64)});
  assert.deepEqual([sha.action, sha.code], ['refuse', 'release']);
});
const DMAX_REGIONS = (labels) => dmax.DATA_REGIONS.filter((r) => labels.includes(r.label)).map((r) => ['erase', r.offset, r.size]);

test('a full install keeps a valid bootloader, writes the release\'s when it has one, and refuses without either', async () => {
  const table = new Uint8Array(0xC00).fill(0xFF);
  const none = await plan(flash({table, bootloader: null}));
  assert.deepEqual([none.action, none.code, none.device], ['refuse', 'bootloader', false]);
  const damaged = BOOT.slice();
  damaged[100] ^= 1;
  assert.equal((await plan(flash({table, bootloader: damaged}))).code, 'bootloader');
  // The release's bootloader goes in before the table; the chip's damaged one is then no obstacle.
  const state = flash({table, bootloader: damaged});
  const withBoot = await plan(state, {bootloader: boot4mb()});
  assert.equal(withBoot.code, 'relayout');
  assert.deepEqual(writesOf(withBoot).slice(-2), [['bootloader', 0x1000, BOOT.length], ['table', 0x8000, 0xC00]]);
  assert.ok(!withBoot.keeps.some((k) => k.startsWith('bootloader')));
  assert.ok((await dmax.expectedAfter(state, withBoot, DATA)).ok);
  assert.equal((await plan(flash({table}), {bootloader: damaged})).code, 'release');
  // A bootloader built for a smaller flash starts ota_0 only: said, not refused.
  const small = await plan(flash({table, bootloader: boot4mb()}));
  assert.equal(small.code, 'relayout');
  assert.ok(small.notes.some((n) => n.includes('4 MiB')));
});

test('without a backup (expert mode): the same decisions from the regions read, and the read-back check', async () => {
  const regions = (f) => dmax.analyzeRegions({table: f.subarray(0x8000, 0x8C00), otadata: f.subarray(0x5C000, 0x5E000),
    bootloader: f.subarray(0x1000, 0x8000), slots: dmax.SLOTS.map((s) => f.subarray(s.offset, s.offset + dmax.SLOT_HEAD)), partial: true});
  const release = await dmax.analyzeRelease({app: RELEASE_APP, otadata: RELEASE_OTADATA, tableSha256: STOCK_TABLE_SHA256});
  const states = [flash({}), flash({otadata: [dmax.otadataSector(1), RELEASE_OTADATA], ota1: hub('0.5.0')}),
    flash({otadata: [dmax.otadataSector(1), RELEASE_OTADATA], ota1: SONOFF_NEWER}), flash({otadata: [BLANK, BLANK]}),
    flash({table: new Uint8Array(0xC00).fill(0xFF)})];
  for (const state of states) {
    const full = dmax.decide({chip: CHIP, flash: await dmax.analyzeFlash(state), release});
    const head = dmax.decide({chip: CHIP, flash: await regions(state), release});
    assert.deepEqual([head.action, head.code, head.slot, writesOf(head)], [full.action, full.code, full.slot, writesOf(full)]);
    // The flash as written, read back: SONOFF's table, otadata selecting the slot written.
    const after = dmax.applyWrites(state, head.writes, DATA);
    assert.ok(dmax.checkReadBack({table: after.subarray(0x8000, 0x8C00), otadata: after.subarray(0x5C000, 0x5E000)}, head).ok);
  }
  // A head only: the image is not verified (null), so the restart rule does not hold the dongle for it.
  const cut = RELEASE_APP.slice(0, RELEASE_APP.length >> 1);
  const a = await regions(flash({otadata: [dmax.otadataSector(1), RELEASE_OTADATA], ota1: cut}));
  assert.equal(a.slots[1].valid, null);
  assert.equal(dmax.mayResetToApp({flash: a}), true);
  assert.equal((await regions(flash({}))).slots[1].valid, false);
  const p = dmax.decide({chip: CHIP, flash: await regions(flash({})), release});
  const back = dmax.checkReadBack({table: STOCK_TABLE, otadata: concat(dmax.otadataSector(1), BLANK)}, p);
  assert.deepEqual([back.ok, back.problems.length], [false, 1]);
  assert.equal(dmax.checkReadBack({table: new Uint8Array(0xC00).fill(0xFF), otadata: concat(dmax.otadataSector(1), RELEASE_OTADATA)}, p).ok, false);
});

test('flash encryption or secure boot (eFuse BLK0) is refused before anything else, with or without a backup', async () => {
  // FLASH_CRYPT_CNT bits 20..26 of word 0: odd popcount = on; ABS_DONE_0/1 bits 4/5 of word 6. Other bits around.
  const dec = (rdata0, rdata6) => dmax.efuseSecurity({rdata0, rdata6});
  assert.deepEqual(dec(0x000FFFFF, 0xFFFFFFCF), {flashCryptCnt: 0, flashEncryption: false, secureBootV1: false, secureBootV2: false});
  assert.equal(dec(1 << 20, 0).flashEncryption, true);
  assert.equal(dec(0x7F << 20, 0).flashEncryption, true);
  assert.equal(dec(0x03 << 20, 0).flashEncryption, false);  // turned on, then off again
  assert.equal(dec(0x07 << 20 | 0x80000000, 0).flashCryptCnt, 7);
  assert.deepEqual([dec(0, 0x10).secureBootV1, dec(0, 0x10).secureBootV2, dec(0, 0x20).secureBootV2], [true, false, true]);
  const states = [flash({}), flash({table: new Uint8Array(0xC00).fill(0xFF)})];
  const regions = (f) => dmax.analyzeRegions({table: f.subarray(0x8000, 0x8C00), otadata: f.subarray(0x5C000, 0x5E000),
    bootloader: f.subarray(0x1000, 0x8000), slots: dmax.SLOTS.map((s) => f.subarray(s.offset, s.offset + dmax.SLOT_HEAD)), partial: true});
  const release = await dmax.analyzeRelease({app: RELEASE_APP, otadata: RELEASE_OTADATA, tableSha256: STOCK_TABLE_SHA256});
  for (const [security, code] of [[dec(1 << 20, 0), 'flash-encryption'], [dec(0x15 << 20, 0), 'flash-encryption'],
    [dec(0, 0x10), 'secure-boot'], [dec(0, 0x20), 'secure-boot'], [undefined, 'security']]) {
    const chip = {...CHIP, security};
    assert.equal(dmax.checkChip(chip).code, code);
    for (const state of states) {
      for (const analysis of [await dmax.analyzeFlash(state), await regions(state)]) {
        const p = dmax.decide({chip, flash: analysis, release});
        assert.deepEqual([p.action, p.code, p.device, p.writes], ['refuse', code, true, []]);
      }
    }
  }
  assert.equal(dmax.checkChip({...CHIP, security: dec(0x03 << 20, 0)}), null);
});

test('the wrong chip, flash size or chip revision is refused', async () => {
  const state = flash({});
  for (const [chip, code] of [[{...CHIP, flashBytes: 8 << 20}, 'flash-size'], [{...CHIP, flashBytes: 0}, 'flash-size'],
    [{...CHIP, name: 'ESP32-S3'}, 'chip'], [{...CHIP, revMajor: 1}, 'chip-revision'], [{...CHIP, revMajor: null}, 'chip-revision']]) {
    const p = await plan(state, {chip});
    assert.deepEqual([p.action, p.code, p.writes], ['refuse', code, []]);
  }
  await assert.rejects(dmax.analyzeFlash(new Uint8Array(8 << 20)), /16 MiB/);
});

test('another application in the selected slot stays; the hub goes into the other slot', async () => {
  const state = flash({ota0: appImage({version: '2024.6.0', project: 'esphome'})});
  const p = await plan(state);
  assert.deepEqual([p.action, p.code, p.slot], ['install', 'other-slot', 1]);
  assert.deepEqual(writesOf(p), [['app', 0x660000, RELEASE_APP.length], ['otadata_sector', 0x5D000, 0x1000]]);
  assert.ok((await dmax.expectedAfter(state, p, DATA)).ok);
  // Nothing valid in the selected slot (blank, no image, damaged): the hub goes there, otadata already selects it.
  const damagedSonoff = SONOFF.slice();
  damagedSonoff[600] ^= 1;
  for (const ota0 of [null, filler(4096, 3), damagedSonoff]) {
    const s = flash({ota0});
    const q = await plan(s);
    assert.deepEqual([q.action, q.code, q.slot], ['install', 'other-slot', 0]);
    assert.deepEqual(writesOf(q), [['app', 0x60000, RELEASE_APP.length]]);
    assert.ok((await dmax.expectedAfter(s, q, DATA)).ok);
  }
});

test('a release app or otadata part that does not fit the flow is refused', async () => {
  for (const app of [SONOFF, appImage({version: 'zrh-donglem-0.6.0', chipId: 9}), RELEASE_APP.slice(0, -1),
    (() => { const a = RELEASE_APP.slice(); a[100] ^= 1; return a; })()]) {
    assert.equal((await plan(flash({}), {app})).code, 'release');
  }
  // The first install needs the release's seq 2 sector; an update does not write it.
  for (const otadata of [dmax.otadataSector(3), dmax.otadataSector(2).slice(0, 2048), null]) {
    assert.equal((await plan(flash({}), {otadata})).code, 'release');
    const update = await plan(flash({otadata: [dmax.otadataSector(1), RELEASE_OTADATA], ota1: hub('0.5.0')}), {otadata});
    assert.equal(update.action, 'update');
  }
});

test('writes outside the regions of SONOFF\'s layout the flow writes are refused', () => {
  const ok = [{role: 'app', offset: 0x60000, length: 0x600000}, {role: 'app', offset: 0x660000, length: 1},
    {role: 'otadata_ota1', offset: 0x5D000, length: 0x1000}, {role: 'otadata_sector', offset: 0x5C000, length: 0x1000},
    {role: 'otadata', offset: 0x5C000, length: 0x2000}, {role: 'table', offset: 0x8000, length: 0xC00},
    {role: 'bootloader', offset: 0x1000, length: 0x7000}, {role: 'erase', erase: true, offset: 0xC60000, length: 0x3A0000},
    {role: 'erase', erase: true, offset: 0x1C000, length: 0x40000}, {role: 'erase', erase: true, offset: 0x5E000, length: 0x1000}];
  for (const w of ok) assert.ok(dmax.checkWrite(w));
  const bad = [{role: 'app', offset: 0x1000, length: 0x100}, {role: 'app', offset: 0x8000, length: 0xC00},
    {role: 'app', offset: 0x1C000, length: 0x1000}, {role: 'otadata_ota1', offset: 0x5C000, length: 0x1000},
    {role: 'otadata_ota1', offset: 0x5D000, length: 0x2000}, {role: 'app', offset: 0x5E000, length: 0x1000},
    {role: 'app', offset: 0x660000, length: 0x600001}, {role: 'app', offset: 0xC60000, length: 0x1000},
    {role: 'app', offset: 0x61000, length: 0x1000}, {role: 'app', offset: 0x60000, length: 0},
    {role: 'otadata_sector', offset: 0x5E000, length: 0x1000}, {role: 'otadata', offset: 0x5C000, length: 0x1000},
    {role: 'table', offset: 0x8000, length: 0x1000}, {role: 'table', offset: 0x9000, length: 0xC00},
    {role: 'bootloader', offset: 0x1000, length: 0x7001}, {role: 'bootloader', offset: 0x0, length: 0x1000},
    {role: 'erase', erase: true, offset: 0xC60000, length: 0x1000}, {role: 'erase', offset: 0x1C000, length: 0x40000},
    {role: 'erase', erase: true, offset: 0x60000, length: 0x600000}];
  for (const w of bad) assert.throws(() => dmax.checkWrite(w), /refusing to write/, JSON.stringify(w));
});

// The words follow the page's language (docs/flasher/i18n.js); the decision must not. Every state above, planned in
// English and in Russian: the same action, code, slot and writes, every text translated and filled.
test('the same decisions in Russian, in Russian words', async () => {
  const damaged = hub('0.6.0');
  damaged[damaged.length - 40] ^= 0xFF;
  const cases = [
    [flash({})],
    [flash({otadata: [dmax.otadataSector(1), RELEASE_OTADATA], ota1: hub('0.5.0')})],
    [flash({otadata: [dmax.otadataSector(3, dmax.OTA_STATE.UNDEFINED), RELEASE_OTADATA], ota0: hub('0.5.0'), ota1: hub('0.4.4')})],
    [flash({otadata: [dmax.otadataSector(1), RELEASE_OTADATA], ota1: damaged})],
    [flash({otadata: [dmax.otadataSector(1), RELEASE_OTADATA], ota1: SONOFF_NEWER})],
    [flash({otadata: [dmax.otadataSector(3), BLANK]})],
    [flash({otadata: [BLANK, BLANK]})],
    [flash({otadata: [dmax.otadataSector(0xFFFFFFFE), BLANK], ota1: SONOFF})],
    [flash({otadata: [dmax.otadataSector(1), RELEASE_OTADATA], ota1: SONOFF_NEWER.map((x, i) => i === 600 ? x ^ 1 : x)})],
    [flash({table: new Uint8Array(0xC00).fill(0xFF)})],
    [flash({table: new Uint8Array(0xC00).fill(0xFF), bootloader: null})],
    [flash({table: new Uint8Array(0xC00).fill(0xFF), bootloader: boot4mb()})],
    [flash({}), {tableSha256: '0'.repeat(64)}],
    [flash({}), {chip: {...CHIP, name: 'ESP32-S3'}}],
    [flash({}), {chip: {...CHIP, flashBytes: 0}}],
    [flash({}), {chip: {...CHIP, revMajor: null}}],
    [flash({}), {chip: {...CHIP, security: dmax.efuseSecurity({rdata0: 1 << 20, rdata6: 0})}}],
    [flash({}), {chip: {...CHIP, security: dmax.efuseSecurity({rdata0: 0, rdata6: 0x20})}}],
    [flash({}), {chip: {...CHIP, security: undefined}}],
    [flash({}), {app: SONOFF}],
    [flash({ota0: appImage({version: '2024.6.0', project: 'esphome'})})],
  ];
  const decision = (p) => ({action: p.action, code: p.code, device: p.device, slot: p.slot, downgrade: p.downgrade,
    writes: p.writes.map((w) => [w.region, w.role, w.offset, w.length]), keeps: p.keeps.length, notes: p.notes.length});
  const words = (p) => [p.title, p.detail, ...p.keeps, ...p.notes, ...p.writes.flatMap((w) => [w.what, w.label])];
  try {
    for (const [state, opts] of cases) {
      setLang('en');
      const en = await plan(state, opts);
      const enReset = dmax.mayResetToApp({flash: await dmax.analyzeFlash(state)});
      setLang('ru');
      const ru = await plan(state, opts);
      assert.deepEqual(decision(ru), decision(en), en.title);
      assert.equal(dmax.mayResetToApp({flash: await dmax.analyzeFlash(state)}), enReset);
      assert.notEqual(ru.title, en.title);
      assert.match(ru.title, /[А-Яа-яЁё]/, ru.title);
      for (const w of words(ru)) assert.doesNotMatch(w, /\{\w+\}/, `unfilled placeholder: ${w}`);
    }
    setLang('ru');
    assert.throws(() => dmax.checkWrite({role: 'app', offset: 0x1000, length: 0x100}), /отклонена/);
    assert.match(dmax.resetHazard({writeStarted: true}), /не завершена/);
  } finally {
    setLang('en');
  }
});
