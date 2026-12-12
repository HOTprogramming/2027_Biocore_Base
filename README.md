# HOT Robot Base (2027)

The starter project for each season: WPILib 2027 (alpha 8) on Systemcore, `OpModeRobot`, Commands v3. It drives, has one example subsystem (an intake), a robot manager, logging, an auto and a pit test. The design is in `HOTFramework/framework-design.md` (branch `base-design`).

## Where things are

How-to guides are in [docs/](docs/README.md).

```
src/main/java/first/
  lib/                        kept every season
    subsystems/               what subsystems are built from
      Component               the methods every motor group offers (Maya's pattern)
      PositionComponent       pivots, arms, elevators: safe range and calibrated flag
      VelocityComponent       rollers, flywheels: maximum speed
      Kraken                  one Kraken (TalonFX, + CANcoder): config with retries, readings, sim
      Followers               motors that copy a component's leader
      SimMotor                simple motor physics for simulation
    Logging                   everything to the log file; HOT/ values also to dashboards
  robot/                      this season
    Robot                     holds everything; one loop: sensors, scheduler, log
    RobotManager              the robot states (a v3 StateMachine); opmodes ask for states with
                              request()
    drive/                    swerve drivetrain; Drivetrain.create() picks the robot's Tuner X file
    vision/                   HOTVision cameras: trusted AprilTag poses go into the pose estimate
    mechanisms/               subsystems (Intake is the example)
    constants/                Constants (which robot, CAN bus names), one Tuner X file per robot
                              (CompBotTunerConstants, ...), one file per subsystem, controller
                              and vision settings
    opmodes/                  Teleop, Drive and Intake (auto), Pit Test (utility)
    util/
      Field                   alliance and field locations
      elastic-layout.json     Elastic dashboard: Drivers and Programmers tabs, from the HOT/ values
simgui-ds.json                keyboard-as-joystick settings for driving in simulation
.github/workflows/main.yml    GitHub build: compiles, runs the tests, runs the simulation for 75 s
```

**Which robot:** set `Constants.ROBOT` before deploying. It picks the robot's drivetrain file and the mechanism CAN bus name ("RF" on the comp bot, "PBot" otherwise).

## How it fits together

- **Subsystems** are v3 `Mechanism`s made of components. Other code uses them only through their commands (`intake.intake()`, `intake.stow()`).
- **The robot manager** is the only place that runs subsystem commands for teleop and auto. Each robot state (`DISABLED`, `IDLE`, `INTAKING`, `OUTTAKING`) runs one command, and each transition is one line saying when to move (for example `idle.switchTo(intaking).when(intakeWanted)`). Opmodes ask for a state with `manager.request(...)`, the way the WPILib examples bind commands: teleop with `driver.leftTrigger().whileTrue(robot.manager.request(State.INTAKING))`, an auto by running the request in its routine. There is one state machine, which runs all the time: `DISABLED` while the robot is disabled, then the wanted state (usually `IDLE`) when it is enabled. A subsystem command started anywhere else would take the subsystem away from the state machine and end it.
- **Opmodes** are picked on the Driver Station. Each sets its own default commands and bindings, which v3 removes when the opmode ends, and every enable builds a fresh opmode, so the robot always starts in `IDLE`.
- **Vision:** each HOTVision camera (`VisionConstants.CAMERAS`) publishes a robot pose on NetworkTables. `Camera.check` decides whether to trust it (tag count and distance, ambiguity, off the field, sudden jumps) and how much; trusted poses go to the drivetrain's pose estimate. Every reading is logged with the reason it was rejected, and each camera's status is on dashboards at `HOT/Vision/<name>`.
- **Disabled:** v3 won't run a command that needs a subsystem while disabled and cancels them on disable; `Robot.disabledInit()` also stops every motor.

## Adding a robot's drivetrain

Each robot keeps the file Tuner X generates, with CTRE's own names inside (`DrivetrainConstants`, `FrontLeft`, `FrontRight`, `BackLeft`, `BackRight`); nothing gets renamed to include the robot.

1. Generate the swerve project for the robot in Tuner X and take its `TunerConstants.java`.
2. Save it in `constants/` as `<Robot>TunerConstants.java` (for example `AlphaBotTunerConstants.java`).
3. Fix the two lines VS Code marks: the `package` line (`first.robot.constants`) and the class name (same as the file name).
4. Delete its `createDrivetrain()` method and the import it uses (it names a class from CTRE's example project).
5. Add a case for the robot to `Drivetrain.create()`, and add the robot to `Constants.RobotType` if it isn't there.

## Adding a subsystem

See [docs/subsystems.md](docs/subsystems.md) for the motor setups (one motor, several, followers, CANcoders) with examples. In short:

1. Copy `mechanisms/Intake.java` and `constants/IntakeConstants.java`, and rename.
2. Set the CAN IDs, configurations, positions and limits. Set the calibrated flag to `false` until the positions and limits have been checked on the robot.
3. Add `@Logged` fields for its components, and call its `update()` in `Robot.robotPeriodic()` and its `stop()` in `Robot.disabledInit()`.
4. Give it commands, add robot states that use them to `RobotManager`, and add its steps to `PitTestOpMode`.

## Logging

Epilogue (`@Logged`) logs every component every loop, and the drivetrain and cameras log pose, speeds, module states, drive and steer current, and every vision reading, all to the `.wpilog` file on the robot (open it in AdvantageScope). Only values sent with `Logging.live(...)` go to NetworkTables, under `HOT/`: the robot manager's state, the opmode, match time, battery voltage, each camera's status and the pit step. `src/main/java/first/robot/util/elastic-layout.json` shows them in Elastic.

On the robot, the WPILib log and CTRE's motor log (`.hoot`) go to their usual places (USB drive, or `/home/systemcore/logs`). In simulation and tests both go to `build/logs`, so the project folder stays clean; `gradlew clean` deletes them.

## Build and test

Open in the WPILib 2027 VS Code. From a terminal, set `JAVA_HOME` to `C:\Users\Public\wpilib\2027_alpha7\jdk` first. `./gradlew build` checks formatting and runs the tests. There are only a few, on purpose: `StartupTest` starts the robot in simulation and runs every opmode for a few seconds to check that nothing crashes, and a few small tests check things the robot in the shop can't show (alliance flips, the safety limits in `lib/`). What the robot does is tested on the robot (the pit test).

**Deploy, Build or Test?** (VS Code: the WPILib "W" menu)

| Command | What it does | Runs the tests? | When |
|---|---|---|---|
| **Deploy Robot Code** (`./gradlew deploy`) | Compiles and sends the code to the robot | No (it still stops on a compile error) | Trying something on the robot |
| **Build Robot Code** (`./gradlew build`) | Compiles, checks formatting, runs every test | Yes, about 20 seconds | Before you commit or merge |
| **Test Robot Code** (`./gradlew test`) | Runs every test | Yes, about 20 seconds | Checking a change without the robot |

At the robot, just deploy. Run **Build** once before you commit: every commit must keep it passing. A new opmode is tested by itself: `StartupTest` runs every opmode it finds.

**Formatting:** Spotless (Google Java style) formats on save in VS Code (install the recommended Spotless Gradle extension when VS Code asks). `./gradlew spotlessApply` formats everything; the build fails if a file isn't formatted.

## Not done yet

- Path following (PathPlanner is installed but not used).
- Homing for elevators and arms.
