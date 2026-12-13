# HOT Robot Base (2027)

The starter project for each season's robot code: WPILib 2027 on Systemcore, `OpModeRobot`, Commands v3, CTRE Phoenix 6. It already drives (swerve), sees AprilTags (HOTVision), logs everything, and has a pit test. The intake and shooter are **examples** from the test robot: once the new robot is designed, replace them with its real mechanisms.

Guides are in [docs/](docs/README.md).

## Starting a new season

1. **Drivetrain:** make the robot's swerve file in Tuner X (see [Adding a robot's drivetrain](#adding-a-robots-drivetrain)) and set `Constants.ROBOT`.
2. **CAN buses:** set the bus names in `Constants` (the CANivore names in Tuner X).
3. **Field:** at kickoff, set the season's field in `VisionConstants.FIELD`, and `Field.SYMMETRY` (rotated or mirrored) and `Field.ORIGIN` in `util/Field.java`. `./gradlew build` checks that the field file and `ORIGIN` agree.
4. **Cameras:** list the robot's HOTVision cameras in `VisionConstants.CAMERAS`.
5. **Mechanisms:** add each one from the examples ([docs/subsystems.md](docs/subsystems.md)), then delete the example intake and shooter.
6. **Actions, autos, pit test:** add what the new mechanisms need ([docs/robot-manager.md](docs/robot-manager.md)).

## Where things are

```
src/main/java/first/
  lib/                   kept every season: don't change for one robot
    subsystems/          Kraken (one motor), PositionComponent, VelocityComponent, followers
    Logging, CanBusStatus, Geometry, PoseTolerance, EnergyMeter
  robot/                 this season's robot
    Robot                holds everything; one loop: read sensors, run commands, log
    RobotManager         the robot's actions (commands teleop and autos run)
    drive/               swerve drivetrain
    vision/              HOTVision cameras into the pose estimate
    mechanisms/          subsystems (Intake, Shooter are examples)
    constants/           one file per subsystem, plus each robot's Tuner X drivetrain file
    opmodes/             Teleop, autos, Pit Test (picked on the Driver Station)
    util/Field           field size, alliance flips
```

## How it fits together

- **Subsystems** are made of **components** (a group of motors doing one job). Other code uses a subsystem only through its commands, like `intake.intake()`.
- **Opmodes** are picked on the Driver Station: teleop, each auto, and the pit test. See WPILib's [OpMode Framework](https://docs.wpilib.org/en/latest/docs/software/basic-programming/opmodes.html).
- **The robot manager** has the robot's actions: the commands buttons and autos run.
- **Vision:** each camera's AprilTag pose is checked (enough tags, close enough, on the field, no sudden jump) before it goes into the drivetrain's pose estimate.
- **Disabled:** every motor stops.

## Adding a robot's drivetrain

1. In Tuner X, use the [Swerve Project Generator](https://v6.docs.ctr-electronics.com/en/stable/docs/tuner/tuner-swerve/index.html) and take its `TunerConstants.java`.
2. Save it in `constants/` as `<Robot>TunerConstants.java` (for example `AlphaBotTunerConstants.java`). Fix the `package` line and the class name.
3. Delete its `createDrivetrain()` method and that method's import.
4. Add the robot to `Constants.RobotType` and a case for it in `Drivetrain.create()`.

Don't rename anything else in the file, so a new one from Tuner X drops right in.

## Build, deploy, test

Use the WPILib 2027 VS Code (the "W" menu). From a terminal, set `JAVA_HOME` to the WPILib JDK first (`C:\Users\Public\wpilib\2027_alpha7\jdk` on the main PC).

| Command | What it does | When |
|---|---|---|
| **Deploy Robot Code** (`./gradlew deploy`) | Compiles and sends the code to the robot | Trying something on the robot |
| **Build Robot Code** (`./gradlew build`) | Compiles, checks formatting, runs the tests (about 20 s) | Before every commit |

- **Tests:** there are only a few, on purpose. `StartupTest` runs every opmode in simulation and fails if the code crashes. Test what the robot *does* on the robot, with the pit test.
- **Formatting:** VS Code formats on save (install the Spotless extension when asked). `./gradlew spotlessApply` formats everything.
- **Simulation:** "Simulate Robot Code" runs it on the laptop; `simgui-ds.json` lets the keyboard act as a gamepad.

## Learn more

- WPILib: [Commands v3](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/index.html), [OpModes](https://docs.wpilib.org/en/latest/docs/software/basic-programming/opmodes.html), [logging with `@Logged`](https://docs.wpilib.org/en/latest/docs/software/telemetry/robot-telemetry-with-annotations.html)
- CTRE Phoenix 6: [docs](https://v6.docs.ctr-electronics.com/en/stable/) (motors, CANcoders, Tuner X)
- [AdvantageScope](https://docs.advantagescope.org/): opening logs

## Not done yet

- Path following (PathPlanner is installed but not used).
- Homing for elevators and arms.
