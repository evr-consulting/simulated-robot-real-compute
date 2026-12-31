# Safety gate: integration test log (10/11/2026)

Raw log of one test session (tests I1 to I6 of [`SAFETY.md`](../../evr_safety/SAFETY.md)) on the reComputer Orin NX 8 GB, without a simulator, replaying a recorded bag of the simulated robot (not published).

File: `safety_events_20261110_213442.csv`, written by `safety_gate` at every state change.

This session used the **first version of the node, written in Python**. The node was since rewritten in C++ (same rules, parameters, topics and log format) and its scenarios were re-run on 30/12/2026 on a Linux PC, not yet on the Jetson: see [`SAFETY.md`](../../evr_safety/SAFETY.md) §6.

| Column | Content |
|---|---|
| `t_epoch`, `time_iso` | Jetson clock |
| `kind` | `state` (state change) or `ack` (call to `/safety/acknowledge`) |
| `level` | `OK`, `WARN` or `ERROR` |
| `reasons` | active reasons, separated by `\|` |
| `detail` | result of the acknowledgement: `accepted` or `rejected:<reason>` |

Things to look for in it: an acknowledgement refused while an input is missing (`rejected:UNHEALTHY`) or while the command is not zero (`rejected:COMMAND_NOT_ZERO`), a stop latched after a fault (`ERROR`, then `AWAITING_ACK` once the inputs are back), and the release by acknowledgement.
