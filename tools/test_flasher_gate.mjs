// node --test tools/test_flasher_gate.mjs
// The web flasher's untested-hardware gate (docs/flasher/gate.js), and that docs/flasher/index.html applies it to
// both install paths: ESP Web Tools and the SONOFF Dongle Max flow (`"guided": "dongle-max"`), in both languages.
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {needsConfirmation, confirmationKey, confirmed, signatureBlock, installBlock} from '../docs/flasher/gate.js';
import {STRINGS, setLang, t, th} from '../docs/flasher/i18n.js';

const page = readFileSync(new URL('../docs/flasher/index.html', import.meta.url), 'utf8');
const v060 = {tag: 'hub-v0.6.0'};
const v070 = {tag: 'hub-v0.7.0'};

test('the release says whether a unit ran the image', () => {
  assert.equal(needsConfirmation({id: 'avatto-gw90', hardware_tested: false}), true);
  assert.equal(needsConfirmation({id: 'avatto-gw90', hardware_tested: false, experimental: false}), true);
  assert.equal(needsConfirmation({id: 'thread-br-s3-hub-8mb', hardware_tested: true}), false);
  // A tested board's experimental image (an edition) is no hardware question.
  assert.equal(needsConfirmation({id: 'sonoff-zbbridge-pr2-matter', hardware_tested: true, experimental: true}), false);
});

test('a release without the field asks for its experimental entries only', () => {
  // zigbee-rs-hub v0.6.0: hmg01-plus and hmg01-plus-znp are experimental, web-installable, without the field.
  assert.equal(needsConfirmation({id: 'hmg01-plus', experimental: true, web_install: true}), true);
  assert.equal(needsConfirmation({id: 'hmg01-plus-znp', experimental: true, web_install: true}), true);
  assert.equal(needsConfirmation({id: 'thread-br-s3-hub-8mb'}), false);
  assert.equal(needsConfirmation({id: 'thread-br-s3-hub-8mb', experimental: false}), false);
});

test('one confirmation covers one board in one release', () => {
  const gw90 = {id: 'avatto-gw90', hardware_tested: false};
  const gw03 = {id: 'eachen-zb-gw03', hardware_tested: false};
  const key = confirmationKey(v060, gw90);
  assert.equal(key, 'hub-v0.6.0/avatto-gw90');
  assert.equal(confirmed(v060, gw90, null), false);
  assert.equal(confirmed(v060, gw90, key), true);
  assert.equal(confirmed(v070, gw90, key), false, 'another release asks again');
  assert.equal(confirmed(v060, gw03, key), false, 'another board asks again');
  assert.equal(confirmed(v060, {id: 'thread-br-s3-hub-8mb', hardware_tested: true}, null), true);
});

test('the page gates the ESP Web Tools install with the module', () => {
  assert.match(page, /import \{needsConfirmation, confirmationKey, confirmed, signatureBlock, installBlock\} from '\.\/gate\.js';/);
  assert.match(page, /const untested = needsConfirmation\(board\);/);
  assert.match(page, /const blocked = installBlock\(\{release, board, check, before: chosen\.blocked, untestedOk\}\);/);
  // The block is a key: the button shows its words, ESP Web Tools' click handler only asks whether there is one.
  assert.match(page, /button\.dataset\.blocked = blocked \|\| '';\n\s*\$\('install-label'\)\.disabled = !!blocked;/);
  assert.match(page, /\$\('install-label'\)\.textContent = blocked \? t\(blocked\) :/);
  // The confirmation records the shown board's key, never only its id.
  assert.match(page, /untestedOk = \$\('untested-ok'\)\.checked \? shownKey : null;/);
  assert.doesNotMatch(page, /untestedOk === board\.id|untestedOk !== board\.id/);
});

test('the Dongle Max flow asks for the same confirmation and refuses to write without it', () => {
  // Its own box in its card (the ESP Web Tools box is hidden for a board this page does not install that way).
  assert.match(page, /<div id="dmax-untested-box" class="hidden danger"/);
  assert.match(page, /<input type="checkbox" id="dmax-untested-ok">/);
  assert.match(page, /const untested = needsConfirmation\(board\);\n\s*\$\('dmax-untested-box'\)\.classList\.toggle\('hidden', !\(guided && untested\)\);/);
  // Set before the early return of boards this page does not install with ESP Web Tools (the Dongle Max is one).
  const render = page.slice(page.indexOf('  function render() {'));
  assert.ok(render.indexOf("$('dmax-untested-box')") < render.indexOf('    if (manual) {'));
  // The install button stays disabled, and the install itself returns, until it is ticked.
  const buttons = page.slice(page.indexOf('function dmaxButtons()'), page.indexOf('async function dmaxConnect('));
  assert.match(buttons, /const gate = !!D\.plan && confirmed\(D\.plan\.release, D\.plan\.board, untestedOk\);/);
  assert.match(buttons, /\$\('dmax-install'\)\.disabled = !ready \|\| D\.busy \|\| !gate \|\| !\$\('dmax-confirm'\)\.checked;/);
  const install = page.slice(page.indexOf('async function dmaxInstall()'));
  assert.match(install.slice(0, 400), /\|\| !confirmed\(P\.release, P\.board, untestedOk\)\) return;/);
  // Both checkboxes are one confirmation.
  assert.match(page, /\$\('dmax-untested-ok'\)\.addEventListener\('change', \(\) => \{ untestedOk = \$\('dmax-untested-ok'\)\.checked \? shownKey : null; render\(\); \}\);/);
});

// What installBlock() sees: the release, the board, the browser's signature check, a size group's own block and the
// confirmation ticked. Every combination, in English and in Russian.
const BOARDS = [{id: 'avatto-gw90', hardware_tested: false}, {id: 'hmg01-plus', experimental: true},
  {id: 'thread-br-s3-hub-8mb', hardware_tested: true}, {id: 'thread-br-s3-hub-8mb'}];
const CHECKS = [null, {pending: true}, {ok: false, key: 'sig.bad_signature'}, {ok: true, key: 'sig.verified_here', params: {key: 'k'}}];
const BEFORE = [null, 'blocked.read_flash_first', 'blocked.none_fits'];
function blocks() {
  const out = [];
  for (const board of BOARDS) {
    for (const check of CHECKS) {
      for (const before of BEFORE) {
        for (const ticked of [null, confirmationKey(v060, board), confirmationKey(v070, board)]) {
          out.push(installBlock({release: v060, board, check, before, untestedOk: ticked}));
        }
      }
    }
  }
  return out;
}

test('the ESP Web Tools install is blocked by the size group first, then the signature, then the confirmation', () => {
  const gw90 = BOARDS[0];
  const key = confirmationKey(v060, gw90);
  assert.equal(installBlock({release: v060, board: gw90, before: 'blocked.none_fits', check: {pending: true}}), 'blocked.none_fits');
  assert.equal(installBlock({release: v060, board: gw90, check: {pending: true}, untestedOk: key}), 'blocked.checking_signature');
  assert.equal(installBlock({release: v060, board: gw90, check: {ok: false, key: 'sig.not_listed'}, untestedOk: key}), 'blocked.signature_failed');
  assert.equal(installBlock({release: v060, board: gw90, check: {ok: true, key: 'sig.no_ed25519'}}), 'blocked.confirm_untested');
  assert.equal(installBlock({release: v070, board: gw90, untestedOk: key}), 'blocked.confirm_untested', 'another release asks again');
  assert.equal(installBlock({release: v060, board: gw90, check: {ok: true, key: 'sig.no_ed25519'}, untestedOk: key}), null);
  assert.equal(installBlock({release: v060, board: BOARDS[2]}), null);
  assert.equal(signatureBlock(null), null);
  assert.equal(signatureBlock({ok: true, key: 'sig.no_ed25519'}), null);
});

test('the gates decide the same in Russian, and every word they show is translated', () => {
  try {
    setLang('en');
    const en = blocks();
    const enWords = en.map((k) => k && t(k));
    setLang('ru');
    const ru = blocks();
    assert.deepEqual(ru, en);
    // The page's words for every block, both confirmation boxes and the untested badge: present in Russian (t()
    // throws on a key missing from both tables), not the English text, and filled.
    const keys = [...new Set(ru.filter(Boolean)), 'blocked.not_here', 'gate.untested_ok', 'sig.bad_signature', 'sig.verified_here'];
    for (const key of keys) {
      assert.ok(key in STRINGS.ru, `${key} has no Russian string`);
      assert.notEqual(t(key, {key: 'k'}), STRINGS.en[key].replace('{key}', 'k'), key);
      assert.match(t(key, {key: 'k'}), /[А-Яа-яЁё]/, key);
    }
    for (const key of ['gate.untested_html', 'info.untested_html', 'dmax.save_now_html', 'dmax.intro_html']) {
      assert.ok(key in STRINGS.ru, key);
      assert.match(th(key), /[А-Яа-яЁё]/, key);
    }
    assert.deepEqual(ru.map((k) => k && t(k)).map(Boolean), enWords.map(Boolean));
    // The decision functions never read words: a board or check with Russian text decides as before.
    assert.equal(confirmed(v060, {id: 'avatto-gw90', hardware_tested: false, hardware_status: 'не проверено'}, null), false);
    assert.throws(() => t('blocked.no_such_key'), /no string/);
  } finally {
    setLang('en');
  }
});

test('the Dongle Max flow gates its install the same way in either language', () => {
  // The install button and dmaxInstall read only state (D.plan, the saved backup, the ticked boxes), never words.
  const buttons = page.slice(page.indexOf('function dmaxButtons()'), page.indexOf('async function dmaxConnect('));
  const gate = buttons.slice(buttons.indexOf('const gate ='), buttons.indexOf("$('dmax-install').textContent"));
  assert.doesNotMatch(gate, /\bt\(|\bth\(|textContent|innerHTML/);
  // How the backup was saved is a state ({how, name}); the words come from it, never the reverse.
  assert.doesNotMatch(page, /s\.saved\??\.startsWith|saved\.includes\(/);
  assert.match(page, /s\.saved = \{how: 'file', name: file\.name\};/);
  assert.match(page, /if \(s\?\.backup && s\.saved\?\.how !== 'file'\) s\.saved = \$\('dmax-saved-tick'\)\.checked \? \{how: 'download', name: s\.fileName\} : null;/);
});
