#include "square_landing_gate.h"
#include <cassert>
#include <iostream>
#include <limits>

int main() {
  SquareLandingGate gate;
  gate.begin_takeoff(10.0);
  gate.observe(10.1, 169, 3, 16);
  gate.request();
  for (int i=0; i<20; ++i) { gate.request(); assert(!gate.consume(10.2)); }
  assert(!gate.sent());                         // climb request remains pending
  gate.observe(10.3, 169, 3, 32);
  assert(gate.consume(10.3));                   // one send on flying transition
  for (int i=0; i<20; ++i) { gate.request(); assert(!gate.consume(10.4)); }
  gate.observe(10.5, 169, 3, 32);
  assert(!gate.consume(10.5));                  // new heartbeats cannot resend

  gate.begin_takeoff(20.0); gate.request();
  gate.observe(19.9, 169, 3, 32); assert(!gate.consume(20.1)); // old heartbeat
  gate.observe(20.1, 169, 3, 32); assert(!gate.consume(20.1)); // stale AUTO phase
  gate.observe(20.2, 169, 3, 16);
  gate.observe(20.3, 169, 3, 32);
  assert(!gate.consume(22.4));                  // heartbeat lost
  assert(!gate.consume(20.2));                  // backwards wall clock
  gate.observe(22.5, 169, 3, 32); assert(gate.consume(22.5));

  gate.clear(); gate.request();
  gate.observe(30.0, 8, 3, 32); assert(!gate.consume(30.0));  // ground
  gate.observe(30.1, 169, 2, 32); assert(!gate.consume(30.1)); // other mode
  gate.observe(30.2, 169, 3, 0); assert(!gate.consume(30.2));  // non-flight state
  gate.observe(30.3, 169, 3, 32); assert(gate.consume(30.3));  // attach while airborne
  assert(!gate.consume(std::numeric_limits<double>::quiet_NaN()));

  gate.begin_takeoff(40.0);
  gate.observe(40.1, 169, 3, 16); gate.observe(40.2, 169, 3, 32);
  assert(!gate.consume(40.2));                  // no unsolicited landing
  gate.request(); assert(gate.consume(40.3));  // normal route completion
  gate.clear(); assert(!gate.requested() && !gate.sent());
  std::cout << "PASS: deferred climb landing, one-shot dispatch, duplicate sources, "
               "freshness, mode, flight epochs and normal completion\n";
}
