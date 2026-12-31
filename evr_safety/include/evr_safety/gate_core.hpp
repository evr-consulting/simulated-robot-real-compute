// Core of the safety gate: a pure function, no ROS.
//
// step(params, state, inputs) reads no clock and has no side effect: same inputs, same outputs.
// This is what makes it testable without a robot, and replayable from a log.
//
// Rules (see SAFETY.md):
//   - LATCHED stop (level ERROR): point cloud, odometry or /tf missing or stale,
//     parent -> child transform not found, non-finite command;
//   - starts latched; released by an explicit acknowledgement, only if the inputs
//     are healthy and the command is zero;
//   - command missing or stale: zero output, NOT latched, automatic resume (level WARN);
//   - speed above the ceiling: clamped (level WARN).
//
// All instants (now, *_rx) come from the same clock, chosen by the caller
// (the node uses a monotonic clock, independent of /clock).
#pragma once

#include <array>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace evr_safety
{

enum class Level { OK = 0, WARN = 1, ERROR = 2 };

using Vec3 = std::array<double, 3>;  // (vx, vy, wz)

struct Params
{
  double lidar_timeout_s = 1.0;
  double odom_timeout_s = 0.5;
  double tf_timeout_s = 0.5;
  double cmd_timeout_s = 0.5;
  double max_linear = 0.5;   // m/s, applied to vx and vy
  double max_angular = 1.0;  // rad/s
  double zero_eps = 0.01;    // "zero command" threshold used by the acknowledgement
};

struct State
{
  bool latched = true;  // starts latched
  std::vector<std::string> reasons{"STARTUP"};

  bool operator==(const State & o) const { return latched == o.latched && reasons == o.reasons; }
};

struct Inputs
{
  double now = 0.0;
  std::optional<double> lidar_rx;  // instant of the last reception, empty = never
  std::optional<double> odom_rx;
  std::optional<double> tf_rx;
  bool tf_ok = false;  // the parent -> child transform is resolved
  std::optional<double> cmd_rx;
  Vec3 cmd{0.0, 0.0, 0.0};
  bool ack = false;
};

struct Output
{
  Level level = Level::OK;
  std::vector<std::string> reasons;
  Vec3 cmd_out{0.0, 0.0, 0.0};          // (vx, vy, wz) to publish
  std::optional<std::string> ack_result;  // empty, "accepted" or "rejected:<reason>"

  bool operator==(const Output & o) const
  {
    return level == o.level && reasons == o.reasons && cmd_out == o.cmd_out &&
           ack_result == o.ack_result;
  }
};

// Faults that latch the stop (in the order LIDAR, ODOM, TF, TF_INVALID, CMD_NONFINITE).
std::vector<std::string> health_faults(const Params & p, const Inputs & i);

std::pair<State, Output> step(const Params & p, const State & s, const Inputs & i);

}  // namespace evr_safety
