// node --test tools/test_flasher_gate.mjs
// The web flasher's untested-hardware gate (docs/flasher/gate.js), and that docs/flasher/index.html applies it to
// both install paths: ESP Web Tools and the SONOFF Dongle Max flow (`"guided": "dongle-max"`).
import {test} from 'node:test';
import assert from 'node:assert/strict';
import {readFileSync} from 'node:fs';
import {needsConfirmation, confirmationKey, confirmed} from '../docs/flasher/gate.js';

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
  assert.match(page, /import \{needsConfirmation, confirmationKey, confirmed\} from '\.\/gate\.js';/);
  assert.match(page, /const untested = needsConfirmation\(board\);/);
  assert.match(page, /if \(!blocked && !confirmed\(release, board, untestedOk\)\) blocked = 'Confirm the untested board above to install';/);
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
