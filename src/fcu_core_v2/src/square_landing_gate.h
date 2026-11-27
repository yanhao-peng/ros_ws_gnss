#pragma once

#include <cmath>
#include <cstdint>

// Vendor NAV_LAND is accepted only in STATE_FLYING and toggles the desired
// landing state. Keep one request per takeoff, deferred until fresh AUTO
// flight telemetry follows the takeoff phase. Never retry on transport doubt.
class SquareLandingGate {
 public:
  void clear() { *this = SquareLandingGate(); }
  void begin_takeoff(double now) { clear(); tracked_takeoff_ = true; takeoff_at_ = now; }
  void request() { requested_ = true; }
  bool requested() const { return requested_; }
  bool sent() const { return sent_; }

  void observe(double receipt, std::uint8_t base, std::uint32_t custom,
               std::uint8_t status) {
    if (!std::isfinite(receipt) || (tracked_takeoff_ && receipt <= takeoff_at_)) return;
    receipt_ = receipt; base_ = base; custom_ = custom; status_ = status;
    have_heartbeat_ = true;
    if ((base & 0x80) && custom == 3 && (status >> 4) == 1) saw_takeoff_ = true;
  }

  bool consume(double now) {
    if (!requested_ || sent_ || !have_heartbeat_ || !std::isfinite(now)
        || now < receipt_ || now-receipt_ > 2.0 || !(base_ & 0x80)
        || custom_ != 3 || (status_ >> 4) != 2
        || (tracked_takeoff_ && !saw_takeoff_)) return false;
    sent_ = true;
    return true;
  }

 private:
  bool requested_ = false, sent_ = false, tracked_takeoff_ = false;
  bool saw_takeoff_ = false, have_heartbeat_ = false;
  double takeoff_at_ = 0.0, receipt_ = 0.0;
  std::uint8_t base_ = 0, status_ = 0;
  std::uint32_t custom_ = 0;
};
