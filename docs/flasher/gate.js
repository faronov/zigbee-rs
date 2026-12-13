// The web flasher's untested-hardware gate (zigbee-rs-hub RFC 0001, decision Q2): which release entries install only
// after the user confirms, and what one confirmation covers. Pure functions, no DOM: index.html asks them for both of
// its install paths (ESP Web Tools and the SONOFF Dongle Max flow); tools/test_flasher_gate.mjs tests them, in English
// and in Russian.

// Whether this release's board entry installs only after the untested-hardware confirmation:
// - `hardware_tested: false`: the release says no unit of the board has run the image;
// - no `hardware_tested` (releases before the field, e.g. zigbee-rs-hub v0.6.0) on an `experimental` entry: nothing
//   says a unit ran it, so the page asks too. A release without the field that is not experimental installs as before.
export function needsConfirmation(board) {
  if (board.hardware_tested === false) return true;
  if (board.hardware_tested === undefined) return board.experimental === true;
  return false;
}

// What one confirmation covers: this board in this release. Another board, or another release of the same board,
// asks again.
export function confirmationKey(release, board) {
  return `${release.tag}/${board.id}`;
}

// Whether the entry may be installed now, given the key of the confirmation the user ticked (or null).
export function confirmed(release, board, ticked) {
  return !needsConfirmation(board) || ticked === confirmationKey(release, board);
}

// Why the browser's signature check blocks an install now, as a string key (index.html shows its words), or null.
// `check`: index.html's {pending} or {ok, key, params}; none when the release is not signed.
export function signatureBlock(check) {
  if (check?.pending) return 'blocked.checking_signature';
  if (check && !check.ok) return 'blocked.signature_failed';
  return null;
}

// Why the ESP Web Tools install is blocked now, as a string key, or null when it may start. `before`: the page's own
// block found first (a size group without a detection, or without a fitting image). Then the signature check, then
// the untested-hardware confirmation. Keys, not words: the decision is the same in every language.
export function installBlock({release, board, check = null, before = null, untestedOk = null}) {
  return before || signatureBlock(check) || (confirmed(release, board, untestedOk) ? null : 'blocked.confirm_untested');
}
