# Logging and telemetry

What the robot records, how to add to it, where the files go, and how to read them.

## The big picture

- **Everything goes to the log file.** The log is how we find out what happened after a test or a match, so log anything you might want to look at later: targets, readings, states, and *why* something was refused.
- **Only a few values go to dashboards.** Values sent with `Logging.live(...)` also go to NetworkTables under `/HOT/...`, where Elastic shows them. Keep that list short: the drive team and pit crew need a few clear values, not hundreds.
- **There's one loop.** Logging happens in step 3 of `Robot.robotPeriodic()`, after the sensors are read and the commands have run, so each loop's log shows one consistent moment.

Three logs are made during a test:

| Log | Made by | Has | Where |
|---|---|---|---|
| Robot log (`.wpilog`) | WPILib, our code | everything we log, Driver Station data, joysticks, the `HOT/` dashboard values | robot: `/home/systemcore/logs`; sim and tests: `build/logs` |
| Motor log (`.hoot`) | CTRE Phoenix | every CTRE signal from every motor, CANcoder and the Pigeon | same folders as the robot log |
| Driver Station log (`.wpilog`) | the 2027 Driver Station | alerts, console lines and errors, connection status | the Driver Station laptop: `C:\Users\Public\Documents\FIRSTDriverStation\Logs` |

## Three ways to log

### 1. Epilogue: `@Logged` fields

For values that belong to an object (a subsystem, a component, a motor). Mark the class `@Logged(strategy = Logged.Strategy.OPT_IN)`, then mark each field or method to log with `@Logged`:

```java
@Logged(strategy = Logged.Strategy.OPT_IN)
public final class PositionComponent implements Component {
  @Logged private final Kraken motor; // logs the motor's own @Logged fields
  @Logged private double target;
  @Logged private boolean active;
  @Logged private String refused = "";

  @Logged
  public boolean atTarget() { ... } // methods with no arguments work too
}
```

- `Robot` calls `Epilogue.update(this)` once per loop. It logs `Robot`'s `@Logged` fields, and everything inside them, under `Robot/...`. So the intake's pivot target is `Robot/intake/pivot/target`.
- **Opt-in**: only marked fields are logged. That keeps the log readable and the loop fast.
- A class only gets logged if something that is logged holds it in a `@Logged` field. That is why `Robot` has `@Logged public final Intake intake;`; a new subsystem needs a field like it.

### 2. `Telemetry.log(...)`: a value by name

For values that don't live in a field, or that are worked out each loop. File only.

```java
Telemetry.log("Drive/TotalCurrent", driveAmps + steerAmps);
Telemetry.log("Vision/" + name + "/Rejected", reason);
Telemetry.log("Drive/Pose", state.Pose, Pose2d.struct); // geometry: pass its struct
```

- Name it `"<Part>/<Thing>"`, and put the unit in the name when it isn't obvious (`LatencySeconds`, `StatorAmps`).
- For geometry and other WPILib types, pass the type's `struct` (`Pose2d.struct`, `SwerveModuleVelocity.struct`). AdvantageScope then shows it on the field. Prefer structs to protobuf (see [Known problems](#known-problems)).

### 3. `Logging.live(...)`: file and dashboard

For the few values the drive team or pit crew need to see live.

```java
Logging.live("RobotManager/State", state().name()); // dashboard: HOT/RobotManager/State
Logging.live("Robot/BatteryVolts", RobotController.getBatteryVoltage());
```

- It takes a string, a number or a true/false.
- It shows up in NetworkTables as `/HOT/<name>`, and in the log file as `NT:/HOT/<name>`.
- To show it on the dashboard, add it to the Elastic layout (`robot/util/elastic-layout.json`), or drag it from the NetworkTables tree in Elastic and save the layout back to that file.

**Readings live only in the pit test.** Motor readings normally stay in the file: at events the field limits the robot's network traffic. The Pit Test opmode is the exception: each loop it calls `intake.showLive("Pit/Intake")`, `drivetrain.showLive("Pit/Drive")` and `shooter.showLive("Pit/Shooter")`, which send a few readings with `Logging.live`, so HOTWire can watch and grade the pit test live. They stop when the opmode ends. Give a new subsystem a `showLive` method and call it from the pit test.

**Motor faults are CTRE's alerts.** Every motor and CANcoder (each `Kraken` adds itself and its CANcoder; `Drivetrain` adds every swerve motor, CANcoder and the Pigeon) is in `Kraken.ALERTS`, CTRE's `AlertableCollection`, which `Robot` reports every loop. CTRE raises a driver station alert for each active and sticky fault, with its own explanation ("Talon FX 9 (\"RF\"): Fault_RotorFault1 - ..."), plus alerts when a device isn't connected or has reset. A CANcoder with a bad magnet raises `Fault_BadMagnet`. They appear on the Systemcore's NT server (port 6810) under `/Netcomm/Alerts/CTRE/<level>/<id>/{active,text}`; `active` is 0 when the alert is off. A new `Kraken` needs no extra code. Old sticky faults also show as alerts: clear them in Tuner X for a clean start. Don't call `optimizeBusUtilization` on these devices, or the fault signals stop.

### Which one?

| You want to log... | Use |
|---|---|
| a field of a subsystem or component | `@Logged` |
| a value worked out in a method, or a pose | `Telemetry.log` |
| something the drivers or pit crew watch during a match or test | `Logging.live` (and add it to the Elastic layout) |

## What to log

- **Targets and readings side by side**, so you can see whether a mechanism followed its target. Components already do this.
- **Decisions and their reasons.** When code refuses or ignores something, log why. Examples: `refused` on every component, `Vision/<camera>/Rejected`. "It didn't move" is much easier to fix when the log says "refused: not calibrated".
- **States.** `RobotManager/State` (what the robot is doing) and `RobotManager/Wanted` (what the buttons or auto asked for).
- **Errors once, not every loop.** Console messages print only when something changes (a refusal starts, commands start failing), so the console isn't flooded.

## What's in the robot log

| Name | What |
|---|---|
| `Robot/<subsystem>/<component>/...` | Epilogue: `target`, `active`, `refused`, `atTarget`, and the leader motor (`leader/...`): `position`, `velocity`, `statorAmps`, `supplyAmps`, `configured`, `readStatus` |
| `Motors/<name>/...` | other motors in a component (followers, independent motors): `Position`, `Velocity`, `StatorAmps`, `SupplyAmps`, `Status`, `Configured` |
| `Drive/Pose`, `Drive/Velocity` | where the robot thinks it is, and how fast it's going |
| `Drive/ModuleVelocities`, `Drive/ModuleTargets` | each swerve module's speed and angle, and what it was asked for |
| `Drive/DriveCurrent`, `SteerCurrent`, `TotalCurrent` | swerve supply current (amps) |
| `Drive/OdometryPeriod`, `Drive/FailedDaqs` | CAN health: odometry should be steady at about 4 ms (250 Hz); failed reads should stay at 0 |
| `Vision/<camera>/...` | `Pose`, `TagCount`, `AverageDistance`, `Ambiguity`, `LatencySeconds`, `Accepted`, `Rejected` (the reason) |
| `RobotManager/Wanted`, `NT:/HOT/RobotManager/State` | requested states, and the state the robot is in |
| `Energy/Drive`, `Energy/Intake`, `Energy/Shooter`, `Energy/Total` | battery used since robot code started (amp-hours; a battery holds about 18 Ah) |
| `Robot/scheduler` | which commands are running (see [Known problems](#known-problems)) |
| `NT:/HOT/...` | every dashboard value |
| `NT:/HOT/Build/Version` | which code is running: git branch, commit, "(uncommitted changes)" if any, and build date. Made by the gversion plugin in `build.gradle` (`BuildConstants.java`, made fresh every build and ignored by git) |
| `CAN/<bus>` | Each CAN bus's full status (CTRE `CANBus.getStatus()`, struct), twice a second: use, error counters, bus-off, transmit-full, restarts, state |
| `NT:/HOT/CAN/<bus>/...` | Live, for HOTWire: `Status`, `State` (`ErrorActive` is normal), `UtilizationPct`, `ErrorCount`, `BusOffCount`, `TxFullCount`. Buses: the mechanism CANivore (`RF`) and the drive CANivore (`DT`). Not `can_s0`: CTRE's use reads wrong there (over 100%); the Systemcore publishes its own CAN ports' use, frames per second and errors on port 6810 (`/diagnostics/canbusutil`, `canbusfps`, `canbuserr`, see `docs/systemcore-diagnostics.md`) |
| `NT:/HOT/Pit/Step`, `Steps`, `StepIndex`, `StepCount`, `State`, `Held`, `NT:/HOT/Pit/Intake/...`, `NT:/HOT/Pit/Drive/...`, `NT:/HOT/Pit/Shooter/...` | Pit Test only: the current step, the step list, the test's state (idle, running, paused, step done, timed out, finished, aborted) and whether both triggers are held (for HOTWire's Pit Test tab), and intake, drive and shooter readings (pivot target, position, at-target, amps; roller target, velocity, amps; drive speed, turn rate, amps; flywheel target, velocity, amps, and each flywheel motor's own `Motor<n>Velocity` and `Motor<n>Amps`, so a motor that doesn't push shows) |
| `/DriverStation/...`, joysticks | mode, enabled, alliance, match time, every stick and button |

## The motor log (`.hoot`)

CTRE's Phoenix writes `.hoot` files on its own. They have every signal from every CTRE device (motors, CANcoders, the Pigeon), many of them faster than our 50 Hz loop. Use them when the robot log isn't detailed enough, for example to look at one swerve motor's current in a crash. Open them in AdvantageScope (it converts them with CTRE's tools) or Phoenix Tuner X.

## The Driver Station log

The 2027 Driver Station keeps its own `.wpilog` on the laptop. It's the **only** place the robot's console output and errors are saved (see [Known problems](#known-problems)):

- `DS:/Dscomm/Alerts/...`: every alert (a motor configuration failed, CAN errors). An alert's `active` value is 0 if it never fired.
- `DS:/Dscomm/Console/...`: console lines and errors, with times. Loop overrun warnings are here.
- Connection status.

## Getting the logs

1. Disable the robot and leave it on.
2. Pull the robot logs with **HOTWire** (Logs page). It downloads the `.wpilog` and `.hoot` files, checks each copy, then deletes them from the robot. It never touches the log still being written; restart robot code to finish that one.
3. Copy that day's Driver Station logs from the laptop.
4. Keep them in HOTWire's save folder or the team Google Drive. Don't commit them: they're too big for GitHub.
5. Write down what happened, with times, while you test (the log times match the Driver Station clock). Make a GitHub issue for each problem to fix.

In simulation and tests, logs go to `build/logs` (`gradlew clean` deletes them).

## Reading the logs

Open `.wpilog` and `.hoot` files in **AdvantageScope** (built into the 2027 Driver Station, or the desktop app). Useful views:

- **Line graph:** targets against readings (`target` and `leader/position`), currents.
- **Odometry (2D field):** `Drive/Pose` and `Vision/<camera>/Pose`. The field must use the same coordinate system as the robot code: "Blue Wall" while `Field.ORIGIN` is `BLUE_WALL`, "Center/Red (Systemcore)" with `CENTER`. AdvantageScope picks it from the field you choose, or set it in Preferences.
- **Swerve:** `Drive/ModuleVelocities` against `Drive/ModuleTargets`.

What to look for after a drive test:

- Does each module follow its target (speed and angle)?
- Does the pose path match what the robot did?
- Current spikes, and the battery voltage dropping under them.
- CAN trouble: `FailedDaqs` rising, `OdometryPeriod` jumping, `readStatus` not `OK`.
- Loop overruns: WPILib's "loop overrun" warning in the Driver Station log.

## Known problems

- **`Robot/scheduler` stops being logged once the robot is enabled.** A bug in WPILib 2027 alpha-8 (`ProtobufLogEntry`): after a small protobuf value is logged, any bigger one fails ("failed to publish protobuf value: newPosition > limit"). The scheduler is logged as protobuf, so it's missing while commands run. Structs are not affected, so use structs for your own values. Until it's fixed, `RobotManager/State` shows what the robot was doing.
- **The `console` entry in the robot log is empty.** WPILib copies console output from a file the Systemcore doesn't write. Use the Driver Station log, or `journalctl` on the robot.
- **HOTWire's Pit Test grading reads NetworkTables**, but only the `HOT/` values go there. Motor readings are in the log file only, except during the Pit Test (see below).
