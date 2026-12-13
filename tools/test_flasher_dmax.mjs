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
const CHIP = {name: 'ESP32', flashBytes: dmax.FLASH_BYTES, revMajor: 3};

function flash({table = STOCK_TABLE, otadata = [dmax.otadataSector(1), BLANK], ota0 = SONOFF, ota1 = null}) {
  const f = new Uint8Array(dmax.FLASH_BYTES).fill(0xFF);
  f.set(table, dmax.TABLE.offset);
  f.set(otadata[0], dmax.OTADATA.offset);
  f.set(otadata[1], dmax.OTADATA.offset + dmax.SECTOR);
  if (ota0) f.set(ota0, dmax.SLOTS[0].offset);
  if (ota1) f.set(ota1, dmax.SLOTS[1].offset);
  return f;
}

async function plan(state, {chip = CHIP, app = RELEASE_APP, otadata = RELEASE_OTADATA, tableSha256 = STOCK_TABLE_SHA256} = {}) {
  const release = await dmax.analyzeRelease({app, otadata, tableSha256});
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

test("SONOFF's own update in ota_1 is refused", async () => {
  // Its confirmed entry is byte-identical to the release's sector: only the image in ota_1 tells them apart.
  const p = await plan(flash({otadata: [dmax.otadataSector(1), RELEASE_OTADATA], ota1: SONOFF_NEWER}));
  assert.deepEqual([p.action, p.code, p.writes], ['refuse', 'sonoff-state', []]);
  assert.match(p.detail, /flash nothing/);
});

test('seq 3 in sector 0 with sector 1 blank is not the stock state; the first-install writes would not boot the hub there', async () => {
  const state = flash({otadata: [dmax.otadataSector(3), BLANK]});
  const p = await plan(state);
  assert.deepEqual([p.action, p.code, p.device], ['refuse', 'sonoff-state', true]);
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
  assert.equal((await plan(flash({otadata: [BLANK, BLANK]}))).device, true);
});

test('SONOFF back in ota_0 after stock confirm (seq 3) is refused', async () => {
  const p = await plan(flash({otadata: [dmax.otadataSector(3, dmax.OTA_STATE.UNDEFINED), RELEASE_OTADATA], ota1: hub('0.6.0')}));
  assert.deepEqual([p.action, p.code], ['refuse', 'sonoff-state']);
  // SONOFF in ota_0 with seq 1, but sector 1 not blank (an aborted update's entry): not the stock state either.
  const aborted = await plan(flash({otadata: [dmax.otadataSector(1), dmax.otadataSector(2, dmax.OTA_STATE.ABORTED)]}));
  assert.deepEqual([aborted.action, aborted.code], ['refuse', 'sonoff-state']);
});

test('corrupted or blank otadata is refused', async () => {
  const badCrc = dmax.otadataSector(1);
  badCrc[30] ^= 0x10;
  const garbage = filler(dmax.SECTOR, 9);
  for (const otadata of [[badCrc, BLANK], [BLANK, BLANK], [garbage, garbage]]) {
    const p = await plan(flash({otadata}));
    assert.deepEqual([p.action, p.code], ['refuse', 'otadata']);
  }
});

test('a partition table other than SONOFF\'s stock one is refused', async () => {
  const rows = dmax.STOCK_LAYOUT.map((r) => ({...r}));
  const shifted = rows.map((r) => r.label === 'ota_1' ? {...r, offset: 0x670000} : r);
  const encrypted = rows.map((r) => r.label === 'nvs' ? {...r, flags: 1} : r);
  const factory = [rows[0], {label: 'phy_init', type: 1, subtype: 1, offset: 0x5E000, size: 0x1000},
    {label: 'factory', type: 0, subtype: 0, offset: 0x60000, size: 0x100000}];
  const badMd5 = STOCK_TABLE.slice();
  badMd5[0xD0] ^= 1;
  for (const table of [partitionTable(shifted), partitionTable(encrypted), partitionTable(factory), badMd5, new Uint8Array(0xC00).fill(0xFF)]) {
    const p = await plan(flash({table}));
    assert.deepEqual([p.action, p.code], ['refuse', 'partition-table']);
  }
  // The layout parses as stock but the bytes differ from the release's table (here: trailing data).
  const trailing = STOCK_TABLE.slice();
  trailing[0xBFF] = 0;
  assert.equal((await plan(flash({table: trailing}))).code, 'partition-table');
  const sha = await plan(flash({}), {tableSha256: '0'.repeat(64)});
  assert.deepEqual([sha.action, sha.code], ['refuse', 'partition-table']);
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

test('an unrecognised application in the selected slot is refused', async () => {
  for (const ota0 of [appImage({version: '2024.6.0', project: 'esphome'}), null, filler(4096, 3)]) {
    const p = await plan(flash({ota0}));
    assert.deepEqual([p.action, p.code], ['refuse', 'unrecognised']);
  }
  const damagedSonoff = SONOFF.slice();
  damagedSonoff[600] ^= 1;
  assert.equal((await plan(flash({ota0: damagedSonoff}))).code, 'unrecognised');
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

test('writes outside an app slot or otadata sector 1 are refused', () => {
  const ok = [{role: 'app', offset: 0x60000, length: 0x600000}, {role: 'app', offset: 0x660000, length: 1},
    {role: 'otadata_ota1', offset: 0x5D000, length: 0x1000}];
  for (const w of ok) assert.ok(dmax.checkWrite(w));
  const bad = [{role: 'app', offset: 0x1000, length: 0x100}, {role: 'app', offset: 0x8000, length: 0xC00},
    {role: 'app', offset: 0x1C000, length: 0x1000}, {role: 'otadata_ota1', offset: 0x5C000, length: 0x1000},
    {role: 'otadata_ota1', offset: 0x5D000, length: 0x2000}, {role: 'app', offset: 0x5E000, length: 0x1000},
    {role: 'app', offset: 0x660000, length: 0x600001}, {role: 'app', offset: 0xC60000, length: 0x1000},
    {role: 'app', offset: 0x61000, length: 0x1000}, {role: 'app', offset: 0x60000, length: 0}];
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
    [flash({table: new Uint8Array(0xC00).fill(0xFF)})],
    [flash({}), {tableSha256: '0'.repeat(64)}],
    [flash({}), {chip: {...CHIP, name: 'ESP32-S3'}}],
    [flash({}), {chip: {...CHIP, flashBytes: 0}}],
    [flash({}), {chip: {...CHIP, revMajor: null}}],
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
