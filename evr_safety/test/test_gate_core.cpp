// Tests of the gate core (T1 to T6 of SAFETY.md). No ROS needed.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "evr_safety/gate_core.hpp"

using evr_safety::Inputs;
using evr_safety::Level;
using evr_safety::Output;
using evr_safety::Params;
using evr_safety::State;
using evr_safety::Vec3;
using evr_safety::step;
using Reasons = std::vector<std::string>;

namespace
{

const Params P{};
const Vec3 ZERO{0.0, 0.0, 0.0};

bool has(const Output & out, const std::string & reason)
{
  for (const auto & r : out.reasons) {
    if (r == reason) {
      return true;
    }
  }
  return false;
}

// Healthy inputs at instant `now` (everything just received).
Inputs healthy(double now, Vec3 cmd = {0.2, 0.0, 0.0}, double cmd_age = 0.0)
{
  Inputs i;
  i.now = now;
  i.lidar_rx = now;
  i.odom_rx = now;
  i.tf_rx = now;
  i.tf_ok = true;
  i.cmd_rx = now - cmd_age;
  i.cmd = cmd;
  i.ack = false;
  return i;
}

// Brings the gate to the released state (startup + acknowledgement).
State released_state(double now = 0.0)
{
  auto r = step(P, State{}, healthy(now, ZERO));
  r = step(P, r.first, [&] {Inputs i = healthy(now + 0.05, ZERO); i.ack = true; return i;}());
  EXPECT_TRUE(r.second.ack_result.has_value() && *r.second.ack_result == "accepted");
  EXPECT_FALSE(r.first.latched);
  return r.first;
}

}  // namespace

// T6: startup ----------------------------------------------------------------
TEST(GateCore, T6_starts_latched_with_zero_output)
{
  const auto [s, out] = step(P, State{}, healthy(0.0));
  EXPECT_TRUE(s.latched);
  EXPECT_EQ(out.level, Level::ERROR);
  EXPECT_EQ(out.cmd_out, ZERO);
}

TEST(GateCore, T6_ack_rejected_when_unhealthy)
{
  Inputs i = healthy(0.0);
  i.ack = true;
  i.lidar_rx.reset();
  const auto [s, out] = step(P, State{}, i);
  EXPECT_EQ(out.ack_result, std::optional<std::string>("rejected:UNHEALTHY"));
  EXPECT_TRUE(s.latched);
  EXPECT_EQ(out.cmd_out, ZERO);
}

TEST(GateCore, T6_ack_rejected_when_command_not_zero)
{
  Inputs i = healthy(0.0, {0.3, 0.0, 0.0});
  i.ack = true;
  const auto [s, out] = step(P, State{}, i);
  EXPECT_EQ(out.ack_result, std::optional<std::string>("rejected:COMMAND_NOT_ZERO"));
  EXPECT_TRUE(s.latched);
  EXPECT_EQ(out.cmd_out, ZERO);
}

TEST(GateCore, T6_ack_accepted_when_healthy_and_zero)
{
  const State s = released_state();
  const auto out = step(P, s, healthy(1.0, {0.2, 0.0, 0.0})).second;
  EXPECT_EQ(out.level, Level::OK);
  EXPECT_EQ(out.cmd_out, (Vec3{0.2, 0.0, 0.0}));
}

// T1: point cloud ------------------------------------------------------------
TEST(GateCore, T1_lidar_stale_stops_and_latches_until_ack)
{
  State s = released_state();
  auto r = step(P, s, [] {Inputs i = healthy(2.0); i.lidar_rx = 2.0 - 1.5; return i;}());
  s = r.first;
  EXPECT_EQ(r.second.level, Level::ERROR);
  EXPECT_TRUE(has(r.second, "LIDAR_STALE"));
  EXPECT_EQ(r.second.cmd_out, ZERO);
  // the cloud is back: still latched until somebody acknowledges
  r = step(P, s, healthy(3.0));
  s = r.first;
  EXPECT_TRUE(s.latched);
  EXPECT_EQ(r.second.cmd_out, ZERO);
  EXPECT_EQ(r.second.reasons, (Reasons{"AWAITING_ACK"}));
  r = step(P, s, [] {Inputs i = healthy(3.1, ZERO); i.ack = true; return i;}());
  s = r.first;
  EXPECT_EQ(r.second.ack_result, std::optional<std::string>("accepted"));
  EXPECT_FALSE(s.latched);
}

TEST(GateCore, T1_lidar_never_received)
{
  const State s = released_state();
  Inputs i = healthy(2.0);
  i.lidar_rx.reset();
  const auto out = step(P, s, i).second;
  EXPECT_TRUE(has(out, "LIDAR_MISSING"));
  EXPECT_EQ(out.cmd_out, ZERO);
}

// Boundary: a timeout is exceeded only when the age is STRICTLY above it (values exactly representable).
TEST(GateCore, T1_lidar_exactly_at_timeout_is_still_fresh_just_above_is_stale)
{
  const State s = released_state();
  Inputs i = healthy(2.0);
  i.lidar_rx = 2.0 - P.lidar_timeout_s;  // age == 1.0 s
  EXPECT_EQ(step(P, s, i).second.level, Level::OK);
  i.lidar_rx = 2.0 - 1.0625;  // age 1.0625 s
  EXPECT_TRUE(has(step(P, s, i).second, "LIDAR_STALE"));
}

TEST(GateCore, T4_command_exactly_at_timeout_is_still_fresh_just_above_is_stale)
{
  const State s = released_state();
  EXPECT_EQ(step(P, s, healthy(2.0, {0.2, 0.0, 0.0}, P.cmd_timeout_s)).second.level, Level::OK);
  EXPECT_EQ(
    step(P, s, healthy(2.0, {0.2, 0.0, 0.0}, 0.5625)).second.reasons, (Reasons{"CMD_STALE"}));
}

// T2: odometry ---------------------------------------------------------------
TEST(GateCore, T2_odom_stale_stops)
{
  const State s = released_state();
  Inputs i = healthy(2.0);
  i.odom_rx = 2.0 - 0.8;
  const auto [s2, out] = step(P, s, i);
  EXPECT_EQ(out.level, Level::ERROR);
  EXPECT_TRUE(has(out, "ODOM_STALE"));
  EXPECT_EQ(out.cmd_out, ZERO);
  EXPECT_TRUE(s2.latched);
}

// T3: TF ---------------------------------------------------------------------
TEST(GateCore, T3_tf_invalid_stops)
{
  const State s = released_state();
  Inputs i = healthy(2.0);
  i.tf_ok = false;
  const auto [s2, out] = step(P, s, i);
  EXPECT_EQ(out.level, Level::ERROR);
  EXPECT_TRUE(has(out, "TF_INVALID"));
  EXPECT_EQ(out.cmd_out, ZERO);
  EXPECT_TRUE(s2.latched);
}

TEST(GateCore, T3_tf_stale_stops)
{
  const State s = released_state();
  Inputs i = healthy(2.0);
  i.tf_rx = 2.0 - 0.9;
  const auto out = step(P, s, i).second;
  EXPECT_TRUE(has(out, "TF_STALE"));
  EXPECT_EQ(out.cmd_out, ZERO);
}

// T4: stale command ----------------------------------------------------------
TEST(GateCore, T4_stale_command_gives_zero_and_resumes_without_ack)
{
  State s = released_state();
  auto r = step(P, s, healthy(2.0, {0.2, 0.0, 0.0}, 0.8));
  s = r.first;
  EXPECT_EQ(r.second.level, Level::WARN);
  EXPECT_EQ(r.second.reasons, (Reasons{"CMD_STALE"}));
  EXPECT_EQ(r.second.cmd_out, ZERO);
  EXPECT_FALSE(s.latched);
  r = step(P, s, healthy(2.1, {0.2, 0.0, 0.1}));
  EXPECT_EQ(r.second.level, Level::OK);
  EXPECT_EQ(r.second.cmd_out, (Vec3{0.2, 0.0, 0.1}));
}

TEST(GateCore, T4_missing_command_gives_zero)
{
  const State s = released_state();
  Inputs i = healthy(2.0);
  i.cmd_rx.reset();
  const auto out = step(P, s, i).second;
  EXPECT_EQ(out.reasons, (Reasons{"CMD_MISSING"}));
  EXPECT_EQ(out.cmd_out, ZERO);
}

// T5: speed ------------------------------------------------------------------
TEST(GateCore, T5_speed_is_clamped)
{
  const State s = released_state();
  const auto out = step(P, s, healthy(2.0, {2.0, -3.0, 5.0})).second;
  EXPECT_EQ(out.level, Level::WARN);
  EXPECT_EQ(out.reasons, (Reasons{"SPEED_CLAMPED"}));
  EXPECT_EQ(out.cmd_out, (Vec3{P.max_linear, -P.max_linear, P.max_angular}));
}

TEST(GateCore, T5_nonfinite_command_stops_and_latches)
{
  const State s = released_state();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const double bad : {nan, inf, -inf}) {
    const auto [s2, out] = step(P, s, healthy(2.0, {bad, 0.0, 0.0}));
    EXPECT_EQ(out.level, Level::ERROR);
    EXPECT_TRUE(has(out, "CMD_NONFINITE"));
    EXPECT_EQ(out.cmd_out, ZERO);
    EXPECT_TRUE(s2.latched);
  }
}

// General properties ---------------------------------------------------------
TEST(GateCore, pure_function_same_inputs_same_outputs)
{
  const State s = released_state();
  const Inputs i = healthy(2.0, {0.3, 0.0, 0.2});
  EXPECT_TRUE(step(P, s, i) == step(P, s, i));
}

TEST(GateCore, output_never_exceeds_limits_for_any_input)
{
  const State s = released_state();
  for (const double v : {-1e9, -10.0, -0.51, 0.0, 0.51, 10.0, 1e9}) {
    const auto out = step(P, s, healthy(2.0, {v, v, v})).second;
    EXPECT_LE(std::fabs(out.cmd_out[0]), P.max_linear);
    EXPECT_LE(std::fabs(out.cmd_out[1]), P.max_linear);
    EXPECT_LE(std::fabs(out.cmd_out[2]), P.max_angular);
  }
}
