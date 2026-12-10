// The web flasher's untested-hardware gate (zigbee-rs-hub RFC 0001, decision Q2): which release entries install only
// after the user confirms, and what one confirmation covers. Pure functions, no DOM: index.html asks them for both of
// its install paths (ESP Web Tools and the SONOFF Dongle Max flow); tools/test_flasher_gate.mjs tests them.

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
