// pages/lib/mock_fixtures.js - FROZEN (integrator): calls the two owners' files mock_fixtures.b1.js / .b2.js.
// Loaded by the mock backend (mock mode only) right after it started. Use it
// to stub the commands of the page you are working on until the mock (A)
// implements them, and to put the simulated core into the state you need:
//
//   (example ends)

import fixturesB1 from './mock_fixtures.b1.js';
import fixturesB2 from './mock_fixtures.b2.js';

export default function fixtures(mock) {
  fixturesB1(mock);
  fixturesB2(mock);
}
