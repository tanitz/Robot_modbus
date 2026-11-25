// pages/lib/mock_fixtures.b1.js - OWNER: UI implementer B1 (called by mock_fixtures.js).
//
// B1's pages (monitor, jog, io, registers, log, connection) need no stubs:
// the shell's mock (js/mock/, implementer A) implements every command they
// send - jog.joint.start / jog.cart.start with sessions and the 300 ms
// deadman, move.joints / move.pose / move.bend, io.set_output,
// monitor.registers, motionlog.*, settings.*, plc.connect / disconnect.
//
// A handler registered here would REPLACE the mock's own (docs/WEB.md 7) and
// hide the shell's real simulation, so this file deliberately registers
// nothing. The stubs of the first draft (written while the skeleton mock
// answered `not_implemented`) were removed once the mock implemented them.
export default function fixturesB1(mock) {
  if (!mock || typeof mock.register !== 'function') {
    throw new Error('mock_fixtures.b1.js: called without the mock control object');
  }
}
