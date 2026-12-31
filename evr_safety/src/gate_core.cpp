#include "evr_safety/gate_core.hpp"

#include <algorithm>
#include <cmath>

namespace evr_safety
{
namespace
{

const Vec3 kZero{0.0, 0.0, 0.0};

// nullptr if fresh, "MISSING" if never received, "STALE" if too old.
const char * stale(double now, const std::optional<double> & rx, double timeout)
{
  if (!rx) {
    return "MISSING";
  }
  if (now - *rx > timeout) {
    return "STALE";
  }
  return nullptr;
}

double clamp(double v, double limit) {return std::max(-limit, std::min(limit, v));}

}  // namespace

std::vector<std::string> health_faults(const Params & p, const Inputs & i)
{
  std::vector<std::string> faults;
  struct Item
  {
    const char * name;
    const std::optional<double> * rx;
    double timeout;
  };
  const Item items[] = {
    {"LIDAR", &i.lidar_rx, p.lidar_timeout_s},
    {"ODOM", &i.odom_rx, p.odom_timeout_s},
    {"TF", &i.tf_rx, p.tf_timeout_s},
  };
  for (const auto & it : items) {
    if (const char * why = stale(i.now, *it.rx, it.timeout)) {
      faults.push_back(std::string(it.name) + "_" + why);
    }
  }
  if (!i.tf_ok) {
    faults.push_back("TF_INVALID");
  }
  if (!(std::isfinite(i.cmd[0]) && std::isfinite(i.cmd[1]) && std::isfinite(i.cmd[2]))) {
    faults.push_back("CMD_NONFINITE");
  }
  return faults;
}

std::pair<State, Output> step(const Params & p, const State & state, const Inputs & i)
{
  State s = state;
  const auto faults = health_faults(p, i);
  const char * cmd_state = stale(i.now, i.cmd_rx, p.cmd_timeout_s);  // nullptr, MISSING or STALE
  std::optional<std::string> ack_result;

  // 1. A fault latches the stop, and an acknowledgement is refused.
  if (!faults.empty()) {
    if (i.ack) {
      ack_result = "rejected:UNHEALTHY";
    }
    return {State{true, faults}, Output{Level::ERROR, faults, kZero, ack_result}};
  }

  // 2. Already latched and everything is healthy: only a valid acknowledgement releases.
  if (s.latched) {
    if (i.ack) {
      const bool cmd_is_zero =
        cmd_state != nullptr ||
        (std::fabs(i.cmd[0]) <= p.zero_eps && std::fabs(i.cmd[1]) <= p.zero_eps &&
        std::fabs(i.cmd[2]) <= p.zero_eps);
      if (cmd_is_zero) {
        ack_result = "accepted";
        s = State{false, {}};  // continue with the normal evaluation
      } else {
        ack_result = "rejected:COMMAND_NOT_ZERO";
      }
    }
    if (s.latched) {
      const std::vector<std::string> reasons{"AWAITING_ACK"};
      return {State{true, reasons}, Output{Level::ERROR, reasons, kZero, ack_result}};
    }
  }

  // 3. Released: the gate filters the command.
  if (cmd_state != nullptr) {
    const std::vector<std::string> reasons{std::string("CMD_") + cmd_state};
    return {State{false, reasons}, Output{Level::WARN, reasons, kZero, ack_result}};
  }

  const double vx = i.cmd[0], vy = i.cmd[1], wz = i.cmd[2];
  const Vec3 out{clamp(vx, p.max_linear), clamp(vy, p.max_linear), clamp(wz, p.max_angular)};
  if (out[0] != vx || out[1] != vy || out[2] != wz) {
    const std::vector<std::string> reasons{"SPEED_CLAMPED"};
    return {State{false, reasons}, Output{Level::WARN, reasons, out, ack_result}};
  }
  return {State{false, {}}, Output{Level::OK, {}, out, ack_result}};
}

}  // namespace evr_safety
