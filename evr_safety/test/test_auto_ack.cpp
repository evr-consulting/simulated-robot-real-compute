// Tests of the optional automatic acknowledgement (simulation only). No ROS needed.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <optional>
#include <string>

#include "evr_safety/auto_ack.hpp"
#include "evr_safety/gate_core.hpp"

using evr_safety::AutoAck;
using evr_safety::Inputs;
using evr_safety::Params;
using evr_safety::State;
using evr_safety::Vec3;
using evr_safety::step;

namespace
{
const Params P{};
const Vec3 ZERO{0.0, 0.0, 0.0};

Inputs ok_inputs(double now, Vec3 cmd)
{
  Inputs i;
  i.now = now;
  i.lidar_rx = now;
  i.odom_rx = now;
  i.tf_rx = now;
  i.tf_ok = true;
  i.cmd_rx = now;
  i.cmd = cmd;
  return i;
}
}  // namespace

TEST(AutoAck, disabled_by_default_never_fires)
{
  AutoAck a;
  EXPECT_FALSE(a.enabled());
  for (int t = 0; t < 1000; ++t) {
    EXPECT_FALSE(a.due(t, true, true));
  }
}

TEST(AutoAck, zero_negative_and_nan_delay_are_disabled)
{
  for (const double d : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()}) {
    AutoAck a(d);
    EXPECT_FALSE(a.enabled());
    for (int t = 0; t < 100; ++t) {
      EXPECT_FALSE(a.due(t, true, true));
    }
  }
}

TEST(AutoAck, fires_once_after_the_delay_when_healthy_and_latched)
{
  AutoAck a(3.0);
  EXPECT_FALSE(a.due(0.0, true, true));   // the wait starts here
  EXPECT_FALSE(a.due(2.9, true, true));
  EXPECT_TRUE(a.due(3.0, true, true));    // delay reached
  EXPECT_FALSE(a.due(3.05, true, true));  // the wait starts again: no second firing at once
}

TEST(AutoAck, unhealthy_input_restarts_the_wait)
{
  AutoAck a(3.0);
  a.due(0.0, true, true);
  EXPECT_FALSE(a.due(2.0, false, true));  // a fault: the wait is cancelled
  EXPECT_FALSE(a.due(2.5, true, true));   // starts again
  EXPECT_FALSE(a.due(5.4, true, true));   // only 2.9 s since the restart
  EXPECT_TRUE(a.due(5.5, true, true));
}

TEST(AutoAck, not_latched_never_fires_and_resets)
{
  AutoAck a(1.0);
  a.due(0.0, true, true);
  EXPECT_FALSE(a.due(5.0, true, false));  // already released: nothing to do
  EXPECT_FALSE(a.due(5.5, true, true));   // the wait restarts from here
  EXPECT_TRUE(a.due(6.5, true, true));
}

TEST(AutoAck, retries_after_another_delay_when_the_ack_is_refused)
{
  AutoAck a(2.0);
  a.due(0.0, true, true);
  EXPECT_TRUE(a.due(2.0, true, true));    // fired, imagine the core refused (command not zero)
  EXPECT_FALSE(a.due(2.1, true, true));
  EXPECT_FALSE(a.due(3.9, true, true));
  EXPECT_TRUE(a.due(4.2, true, true));    // tried again (the wait restarted at 2.1)
}

// The decision to try is the helper's; accepting stays the core's (healthy and zero command).
TEST(AutoAck, with_the_core_the_automatic_ack_is_refused_while_a_command_flows)
{
  const double now = 10.0;
  auto r = step(P, State{}, ok_inputs(now, {0.3, 0.0, 0.0}));
  EXPECT_TRUE(r.first.latched);
  Inputs i = ok_inputs(now, {0.3, 0.0, 0.0});
  i.ack = true;
  r = step(P, r.first, i);
  EXPECT_EQ(r.second.ack_result, std::optional<std::string>("rejected:COMMAND_NOT_ZERO"));
  EXPECT_TRUE(r.first.latched);
  i = ok_inputs(now, ZERO);
  i.ack = true;
  r = step(P, r.first, i);
  EXPECT_EQ(r.second.ack_result, std::optional<std::string>("accepted"));
  EXPECT_FALSE(r.first.latched);
}

TEST(AutoAck, with_the_core_the_automatic_ack_is_refused_when_unhealthy)
{
  const double now = 10.0;
  Inputs bad = ok_inputs(now, ZERO);
  bad.lidar_rx.reset();
  bad.cmd_rx.reset();
  bad.ack = true;
  const auto r = step(P, State{}, bad);
  EXPECT_EQ(r.second.ack_result, std::optional<std::string>("rejected:UNHEALTHY"));
  EXPECT_TRUE(r.first.latched);
}
