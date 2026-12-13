# Logging

What the robot records, how to add to it, and how to read it after a test.

## The rule

**Log everything to the file. Send only a few values to the dashboard.**

The log file is how we find out what happened after a test or a match, so log anything you might want later: targets, readings, states, and *why* something was refused. The dashboard (and the field's network) only gets the few values the drive team and pit crew watch.

## Three ways to log

### 1. `@Logged` fields (Epilogue)

For values that belong to an object, like a subsystem or a component. Mark the class, then mark each field or method you want:

```java
@Logged(strategy = Logged.Strategy.OPT_IN)
public class Intake implements Mechanism {
  @Logged private final PositionComponent pivot = ...; // logs the component's own @Logged fields
  @Logged private final VelocityComponent roller = ...;
}

// Inside a component: plain values, and methods with no arguments.
@Logged private double target;
@Logged public boolean atTarget() { ... }
```

- `Robot` logs its `@Logged` fields every loop, under `Robot/...`. The intake's pivot target is `Robot/intake/pivot/target`.
- A new subsystem is only logged if `Robot` holds it in a `@Logged` field (like `@Logged public final Intake intake;`).
- WPILib guide: [Robot telemetry with annotations](https://docs.wpilib.org/en/latest/docs/software/telemetry/robot-telemetry-with-annotations.html).

### 2. `Telemetry.log(...)`: a value by name

For values worked out in a method. File only.

```java
Telemetry.log("Drive/TotalCurrent", driveAmps + steerAmps);
Telemetry.log("Vision/" + name + "/Rejected", reason);
Telemetry.log("Drive/Pose", pose, Pose2d.struct); // geometry: pass its struct
```

Name it `"<Part>/<Thing>"`, with the unit in the name when it isn't obvious (`LatencySeconds`).

### 3. `Logging.live(...)`: file and dashboard

For the few values someone watches live.

```java
Logging.live("Robot/BatteryVolts", RobotController.getBatteryVoltage()); // NetworkTables: /HOT/Robot/BatteryVolts
```

To show it in Elastic, add it to `robot/util/elastic-layout.json` (or drag it from the NetworkTables tree and save the layout to that file).

**Pit test readings:** each subsystem has a `showLive(...)` method that sends a few readings under `/HOT/Pit/<Subsystem>/...`, only while the Pit Test opmode runs, so HOTWire can grade the test. Give each new subsystem one.

## Motor faults are CTRE alerts

Every motor, CANcoder and the Pigeon is in `Kraken.ALERTS`. CTRE turns each fault into a Driver Station alert with its own explanation, for example `Talon FX 9 ("RF"): Fault_RotorFault1 - ...`, plus alerts when a device is missing or reset. A new `Kraken` needs no extra code. Clear old sticky faults in Tuner X for a clean start.

## What's in the log

| Name | What |
|---|---|
| `Robot/<subsystem>/...` | each component's `target`, `refused`, `atTarget`, and its motor readings (`leader/...`) |
| `Motors/<name>/...` | followers and other motors in a component |
| `Drive/Pose`, `Drive/ModuleVelocities`, `Drive/ModuleTargets` | where the robot thinks it is; what each module did and was asked to do |
| `Drive/OdometryPeriod`, `Drive/FailedDaqs` | CAN health: steady about 4 ms, and 0 failed reads |
| `Vision/<camera>/...` | pose, tag count, distance, and `Accepted` / `Rejected` (with the reason) |
| `Energy/...` | amp-hours used per part (a battery holds about 18 Ah) |
| `CAN/<bus>`, `NT:/HOT/CAN/<bus>/...` | each CANivore's use and error counts |
| `NT:/HOT/Build/Version` | which code was running (branch, commit, uncommitted changes) |
| `/DriverStation/...` | mode, enabled, alliance, joysticks |

There are two more logs: CTRE's **`.hoot`** file (every signal from every CTRE device, faster than our loop) and the **Driver Station's own `.wpilog`** on the laptop (`C:\Users\Public\Documents\FIRSTDriverStation\Logs`), which is the only place console output and errors are saved.

## Getting and reading logs

1. Disable the robot and leave it on.
2. Pull the logs with **HOTWire** (Logs page). It copies them, checks them, then deletes them from the robot.
3. Copy that day's Driver Station logs from the laptop.
4. Keep them in HOTWire's save folder or the team Google Drive. Never commit them: they're too big for GitHub.
5. Write down what happened, with times, while you test. Make a GitHub issue for each problem.

Open the files in [AdvantageScope](https://docs.advantagescope.org/). Good views:

- **Line graph:** a component's `target` against `leader/position`; currents.
- **2D field:** `Drive/Pose` and `Vision/<camera>/Pose`. Use the "Blue Wall" coordinate system while `Field.ORIGIN` is `BLUE_WALL`.
- **Swerve:** `Drive/ModuleVelocities` against `Drive/ModuleTargets`.

In simulation, logs go to `build/logs`.

## Known problems (WPILib alpha)

- **`Robot/scheduler` isn't logged while commands run.** An alpha-8 bug with protobuf values. Use structs for your own values. Until it's fixed, each subsystem's targets show what the robot was doing.
- **The `console` entry in the robot log is empty.** Use the Driver Station log instead.
