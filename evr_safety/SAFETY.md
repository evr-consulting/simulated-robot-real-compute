# SAFETY.md: application-level safety gate (v1)

A deliberately short document. It says what the gate does, what it assumes, and what it does not claim.

## 1. Scope

The gate sits between the **command source** (teleop, mission logic, Nav2, AI) and the **robot**:

```
command source ──► cmd_vel_raw ──► [safety_gate] ──► cmd_vel ──► robot
                                        └──► /safety/status  (DiagnosticStatus)
```

- It decides **on its own**: it depends on no other node of the application. If the command source crashes, the gate still cuts.
- It provides the **application-level envelope** of the mission. It does not replace the platform's own safety.
- Its state is published on `/safety/status`; the mission logic (behavior tree) **reads** it and reacts. It cannot bypass the gate.

## 2. Assumptions (assumed, not verified)

No manufacturer documentation was consulted. What follows is **assumed** and must be confirmed with the manufacturer before any use on a real robot.

| # | Assumption |
|---|---|
| A1 | The robot platform provides low-level safety: hardware emergency stop, power limits. |
| A2 | The platform stops the motors if it receives no command for a given time (this is what covers a failure of the gate itself). |
| A3 | The link between the gate and the platform is assumed reliable (its loss is covered by A2). |
| A4 | Reception timestamps on the Jetson are correct (monotonic clock, independent of `/clock`). |

## 3. Hazards considered

| # | Hazard | Mitigation |
|---|---|---|
| H1 | Loss of the lidar stream (cable, sensor, network): the robot moves without perceiving | R1 |
| H2 | Loss of odometry: wrong localization and control | R2 |
| H3 | Missing or frozen transform (TF): data placed wrongly | R3 |
| H4 | Command source crashed or frozen | R4 |
| H5 | Excessive or non-finite velocity command (software bug, AI) | R5 |
| H6 | Starting in an unknown state, or unexpected automatic resume after a fault | R6 |

## 4. Requirements and verification

| Requirement | Core test (`test/test_gate_core.cpp`, GoogleTest) | Integration scenario (section 6) |
|---|---|---|
| **R1** Without a fresh point cloud (timeout exceeded or never received), the output is zero and **latched**. | `T1_*` | I1 |
| **R2** Same for the odometry. | `T2_*` | I2 |
| **R3** Parent → child transform not found, or `/tf` stale: zero output, latched. | `T3_*` | I3 |
| **R4** Command missing or stale: zero output, **not latched**, automatic resume on the next command. | `T4_*` | I4 |
| **R5** Speed above the ceiling: clamped. Non-finite command: latched stop. | `T5_*` | I5 |
| **R6** At startup: zero output, latched. Release requires an explicit acknowledgement, healthy inputs and a zero command. | `T6_*` | I6 |

Core test results (no ROS needed to run them, `colcon test --packages-select evr_safety`): **25 test cases passed** (the summary line of `colcon test-result` says 27: it also counts the two test executables). 17 on the gate logic (`test_gate_core.cpp`, including two tests of the exact timeout boundary) and 8 on the optional automatic acknowledgement of section 5b (`test_auto_ack.cpp`).

How much these tests are worth was checked, not assumed: breaking the logic on purpose in 6 ways (`>` turned into `>=` on the timeouts, speed clamp removed, acknowledgement accepted with a moving command, fault output not zeroed, non-finite check removed, stale command latching) is caught by at least one test each. And on 38 894 random steps (3 000 sequences, boundary values included) the C++ core gives exactly the same level, reasons, output and acknowledgement result as the first Python version of the same logic.

## 5. Behavior summary

[![The gate in one picture](../assets/safety_gate.png)](../assets/safety_gate.png)

| Level | When | Output | How to leave the state |
|---|---|---|---|
| ERROR | fault on lidar, odometry or TF; non-finite command; startup | zero velocity, **latched** | explicit acknowledgement |
| WARN | command missing or stale; speed clamped | zero (stale command) or capped | automatic |
| OK | everything healthy | filtered command forwarded | n/a |

Acknowledge with: `ros2 service call /safety/acknowledge std_srvs/srv/Trigger`.

### 5b. Optional automatic acknowledgement (simulation only)

Requirement R6 says that a human releases the gate. In a simulator, where nothing can be hurt, this gets in the way: pausing the simulation for about a second makes the lidar stale, latches the gate, and the acknowledgement has to be typed again. For that case only, the node has an opt-in parameter, `auto_ack_after_s`.

| | |
|---|---|
| Default | `0.0` = **off**. Behavior is exactly the one described above. |
| Enable | `bash gate_nova_carter.sh auto [seconds]` (default 3 s), or `-p auto_ack_after_s:=3.0`. |
| What it does | When the gate is latched **and** the lidar, odometry and TF have all been healthy for `auto_ack_after_s` seconds in a row, the node sends itself the acknowledgement. |
| What it does not do | It does not bypass the checks. `step()` (`src/gate_core.cpp`) is unchanged and still refuses with `rejected:UNHEALTHY` (an input is stale or missing) or `rejected:COMMAND_NOT_ZERO` (a non-zero command is flowing). While refused, the output stays zero and the gate stays latched. After a refusal it waits another `auto_ack_after_s` before trying again. |
| Visibility | A WARN line in the node log at startup and at every automatic attempt; a line `auto_ack` with the result in the CSV log; the key `auto_ack_after_s` (`off` or the delay) in `/safety/status`. |
| Tests | `test/test_auto_ack.cpp` (when it fires, resets, and the core still refusing), and the `auto` scenario of `test/integration_scenarios.py` on the running node: refused while a command flows (logged), released by itself with a zero command, a fault still latches, released again after the delay. Synthetic streams, **not** the simulator. |

**Never use it on a physical robot.** With it on, a fault no longer waits for a person: the gate resumes by itself a few seconds after the inputs come back, which is exactly what R6 and hazard H6 (unexpected automatic resume after a fault) exist to prevent. To demonstrate the safety function (latch, then human release), use the manual mode.

## 6. Integration tests

Scenarios I1 to I6 (plus the checks listed below) answer the question the core tests cannot: does the **running node**, with its subscriptions, timers, TF buffer, service and log, behave like the decision function? Each one cuts an input or changes the command and watches `/safety/status` and `cmd_vel`.

| Test | Action | Expected |
|---|---|---|
| I6 | Start the gate alone | ERROR with the missing-input reasons (`LIDAR_MISSING`, `ODOM_MISSING`, `TF_MISSING`, `TF_INVALID`), `latched: True`, `cmd_vel` zero; acknowledgement refused (`rejected:UNHEALTHY`); `AWAITING_ACK` as soon as the inputs are healthy; refused with a moving command (`rejected:COMMAND_NOT_ZERO`); accepted with a zero command |
| I1 | Stop the point cloud | ERROR / `LIDAR_STALE`, zero output, latched; still latched when the cloud is back; resumes only after an acknowledgement |
| I2 | Stop the odometry | same, `ODOM_STALE` |
| I3 | Stop `/tf` | same, `TF_STALE` |
| I4 | Stop the command source | WARN / `CMD_STALE`, zero output, not latched, resumes by itself |
| I5 | Publish 3 m/s and 5 rad/s; then a NaN | WARN / `SPEED_CLAMPED`, output 0.5 m/s and 1.0 rad/s; NaN: ERROR / `CMD_NONFINITE`, latched, zero published |
| extra | Event log; Ctrl-C while moving; automatic acknowledgement | CSV columns and events present; the last command published is zero; see section 5b |

### Where each version was run

| Date | Node | Where | How | Result |
|---|---|---|---|---|
| 10/11/2026 | first version, in Python | reComputer Orin NX 8 GB | I1 to I6 by hand, replaying a recorded bag of the simulated robot (not published) | all OK; raw log in [`results/safety_integration_2026-11-10/`](../results/safety_integration_2026-11-10/) |
| 30/12/2026 | current version, in C++ | Linux PC, ROS 2 Jazzy from conda (RoboStack), not Ubuntu's apt packages | `python3 test/integration_scenarios.py`: the script starts the real node through `safety_gate.launch.py`, publishes a synthetic point cloud, odometry, `/tf` and command, cuts them in turn | 50 of 50 checks pass, on two complete runs |

Not done yet: running the C++ node **on the Jetson**, and with the simulator. Until then, the Jetson results above concern the Python version, which is no longer the one shipped.

The run of 30/12 found one real defect in the first C++ code: at Ctrl-C the last zero command was lost (rclcpp closes the context before the destructor runs). It is fixed (the zero is published from a pre-shutdown callback) and the scenario now checks it. The scenario script is in the repository so that anyone can replay it:

```bash
source ~/ws/install/setup.bash
python3 evr_safety/test/integration_scenarios.py     # about 1.5 minutes, exit code 0 if everything passes
```

The event log of each run is in `~/evr_runs/safety/`.

## 7. Known limits

- Timeouts are in **real** seconds. With a slow simulation, the observed rates are lower: set the timeouts accordingly.
- The gate is a C++ node in user space on Ubuntu/JetPack, not on a real-time kernel: scheduling jitter is not bounded. It is an application guard, not a real-time safety component.
- The TF check verifies that a transform is available and that `/tf` keeps arriving; it does not validate its correctness.
- The gate does not detect obstacles. Nav2's collision monitor comes in a later step.
- The automatic acknowledgement of section 5b removes the human release of R6. It is for the simulator only and off by default.
- The ROS integration (subscriptions, QoS, `raw=True` on the cloud, services) was exercised on the Jetson with a recorded bag (section 6, not published) and with the simulator running. It has not been tried on a physical robot.

## 8. What this gate does NOT claim

- No conformity to any standard (ISO 13849, IEC 61508, ISO 3691-4, ISO 26262) is claimed, nor any performance or integrity level.
- No complete risk analysis was done.
- No hardware redundancy, no certification.
- This is not an emergency stop: zero velocity is a software command.
