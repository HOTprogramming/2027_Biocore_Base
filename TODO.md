# TODO

## Motor faults on dashboards, for the driver and HOTWire (user, 2026-12-11; done in code and simulation, try it on the robot)

A faulted motor that just idles while its partner does the work is hard to spot: the mechanism
still gets to its target, and today `Kraken` never reads the TalonFX's faults (found when shooter
motor 9, the 2026 "Left Top", had an active RotorFault1 and wouldn't enable; that's probably also
why it read 0 in the 2026-11-24 pit test).

- [x] `first/lib/subsystems/DeviceFaults.java`, used by `Kraken` (motor and its CANcoder) and
      `Drivetrain` (every swerve drive motor, steer motor and CANcoder): reads the device's
      `getFault_*` / `getStickyFault_*` signals (found by name once, so CTRE's names are used and
      new faults show up by themselves; the raw fault field's bits aren't documented) and
      `isConnected()`, 4 times a second (Phoenix sends faults at 4 Hz by default).
- [x] Publish them **live, all the time**, only when they change:
      `HOT/Motors/<name>/Faults` and `StickyFaults` (string[] of fault names), `Connected`
      (boolean). Names: `Intake/Pivot`, `<name>/CANcoder`, `Drive/FrontLeft/Steer`, ... HOTWire
      finds every device under `HOT/Motors/` by itself.
- [x] Raise a driver station `Alert` per motor with the active fault names, e.g.
      "Shooter Left Top: RotorFault1" (like `configAlert`).
- [ ] (Not now, user 2026-12-11.) Optional, for a later HOTWire "motors share the load" check: per-motor supply amps in each
      subsystem's `showLive` (leader and follower separately), so the pit test can see a follower
      that runs but doesn't push.
- [x] Tests: `DeviceFaultsTest` (every CTRE fault found by name; a fault or a lost device raises the alert; CTRE faults can't be faked in simulation, so the alert is tested through `publish`), `RobotSimTest` (every motor, swerve motor and CANcoder publishes; no faults in simulation).
- [x] Docs: `docs/logging.md` (new live topics).
- [ ] On the robot: motor 9 (Shooter "Left Top", left out of `ShooterConstants` for now) should show RotorFault1 if it's added back; check `Connected` stays true on every motor, and that the swerve module order in `Drivetrain.MODULE_NAMES` (FrontLeft, FrontRight, BackLeft, BackRight) matches the real modules.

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
