# TODO

## Motor faults: CTRE alerts (user, 2026-12-12)

`DeviceFaults` (our own `HOT/Motors/<name>/Faults`, `StickyFaults`, `Connected`, `MagnetHealth`) was
removed: every motor, CANcoder and the Pigeon is in `Kraken.ALERTS` (CTRE's `AlertableCollection`),
which shows on the driver station and under `/Netcomm/Alerts/CTRE/` on port 6810.

- [ ] HOTWire: read motor faults from `/Netcomm/Alerts/CTRE/` (port 6810) instead of `HOT/Motors/`.
- [ ] Clear old sticky faults in Tuner X, so only new ones show as alerts.
- [ ] Motor 9 (Shooter "Left Top", now `Shooter/Flywheel3`, a follower): had an active RotorFault1 and never enabled. Watch its alerts.
      Steer motors 5 and 7 raised RotorFault1 for ~5 s at a time on 2026-12-12 (stayed enabled).

## Pit test: hold-to-run with a dead-man, status for HOTWire (2026-12-05; done in code and simulation, try it on the robot)

`opmodes/PitTestOpMode.java` steps through the subsystems with the d-pad today. Change it so the
whole test always runs on its own while the operator holds a dead-man, and publish enough for
HOTWire's Pit Test tab to show the planned steps, the current one and its state.

- [x] **Dead-man: both triggers held** (driver left + right trigger) runs the steps in order. Each
      step moves on to the next by itself. No d-pad, A or B buttons any more.
- [x] **Let go = pause**: cancel the current step's command (motors stop) and set state `paused`.
      Holding both triggers again **restarts that step from the beginning** (HOTWire grades the
      last full attempt, so a step cut in half is never graded).
- [x] **Every step must end by itself**: give each one an end condition (reached position /
      speed) or a fixed time, plus a **timeout**. A step that hits its timeout ends as
      `timed out` and the test goes on to the next step (one broken mechanism must not hang the
      whole test). Today `intake::stow`, `intake::intake` and `intake::outtake` may run until
      cancelled: wrap them, e.g. `intake.intake().withTimeout(Seconds.of(2))`.
- [x] **Robot disabled partway** = `aborted`. Enabling again starts over at step 1.
- [x] **Publish for HOTWire** (HOTWire only reads; all via `Logging.live`, under `/HOT/Pit/`):

      | Topic | Type | Value |
      |---|---|---|
      | `Pit/Steps` | string[] | every step, published once: `["1/6 Intake stow", "2/6 Intake deploy and roll in", ...]` |
      | `Pit/Step` | string | current step: `"2/6 Intake deploy and roll in"` (keep this format: HOTWire checks match on the `"2/6"` prefix) |
      | `Pit/StepIndex` | int | 1-based, 0 before the first step |
      | `Pit/StepCount` | int | number of steps |
      | `Pit/State` | string | `idle`, `running`, `paused`, `step done`, `timed out`, `finished`, `aborted` |
      | `Pit/Held` | boolean | both triggers held right now |

      `step done` / `timed out` stay set for at least one loop (20 ms) before the next step's
      `running`, so HOTWire sees every step end. After the last step: `finished`.
      Note: `Pit/Step` today also carries `" (running)"` / `" (stopped)"`; drop that suffix once
      `Pit/State` exists (HOTWire only uses the prefix).
- [x] Update the class comment (controls), README/docs and `RobotSimTest` for the new flow.
- [ ] Then tell HOTWire which steps have checks: `examples/pit_checks_2027.yaml` in the HOTWire
      repo uses `start_step: "2/6"` prefixes; renumber them if steps are added or reordered.
