// Optional automatic acknowledgement of the safety gate. SIMULATION ONLY.
//
// By design the gate starts latched and after every fault only a human acknowledgement releases it
// (SAFETY.md, R6). In a simulator, where nothing can be hurt, this gets in the way: a paused simulation
// makes the lidar stale, latches the gate, and the acknowledgement must be typed again.
//
// This helper decides WHEN the node should call its own acknowledgement. It does not decide WHETHER the
// acknowledgement is accepted: that stays in gate_core step() (inputs healthy and command zero), exactly
// as for the service call. gate_core is not modified.
//
// It is off unless delay_s is above zero. The inputs must have been healthy, and the gate latched,
// continuously for delay_s seconds (real time) before it fires, so a flapping input does not release
// the gate.
//
// Never use it on a physical robot: it removes the human from the restart after a fault.
#pragma once

#include <optional>

namespace evr_safety
{

class AutoAck
{
public:
  explicit AutoAck(double delay_s = 0.0) : delay_s_(delay_s) {}

  double delay_s() const { return delay_s_; }

  // False for 0, negative and NaN.
  bool enabled() const { return delay_s_ > 0.0; }

  // True when the node should acknowledge now. `now` is a monotonic time in seconds.
  bool due(double now, bool healthy, bool latched)
  {
    if (!enabled()) {
      return false;
    }
    if (!(healthy && latched)) {
      since_.reset();
      return false;
    }
    if (!since_) {
      since_ = now;
      return false;
    }
    if (now - *since_ >= delay_s_) {
      since_.reset();  // after a refusal the wait starts again
      return true;
    }
    return false;
  }

private:
  double delay_s_;
  std::optional<double> since_;
};

}  // namespace evr_safety
