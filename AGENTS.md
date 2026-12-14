# Notes for coding agents

FRC Team 67 (HOT) robot code: the starter project ("base") for the 2027 season. Read `README.md` for the layout; this file is what an agent needs on top of it.

## What this is

- WPILib 2027 **alpha-8** on Systemcore, Java 25, `OpModeRobot`, **Commands v3** (`org.wpilib.command3`). Not Commands v2, not `TimedRobot`.
- CTRE Phoenix 6 `26.70.0-alpha-2`. PathPlanner is installed but not used yet.
- The design and the reasons behind it are in `HOTprogramming/HOTFramework`, branch `base-design`, file `framework-design.md`. It started from the 2026 robot code (`HOTprogramming/Rebuilt_Systemcore`).
- Runs in simulation and on the test robot (`Constants.ROBOT`). Problems to fix are GitHub issues.

## How the code works (keep to these patterns)

- **Subsystems** (`robot/mechanisms/`) are v3 `Mechanism`s built from **components** (`lib/subsystems/PositionComponent`, `lib/subsystems/VelocityComponent`), which own the motors (`lib/subsystems/Kraken`). This is Maya's component pattern. Subsystems never touch a motor directly; other code uses a subsystem only through its commands. Every command is named `"<Subsystem>.<What>"`. `idle()` is the safe, lowest-priority default (the intake's stows the pivot). Each `Kraken` sends neutral once when it's created: that also makes CTRE set up its control code at startup, which otherwise took about 0.3 s on the first enable.
- **Constructors:** one per component, leader first, then the control type: `PositionComponent(leader, control, min, max, tol, calibrated)`, `VelocityComponent(leader, control, max, tol, more...)`. Both log their leader as `leader/...`, and `supplyAmps()` / `statorAmps()` (in `Component`) add up every motor.
- **More than one motor:** `VelocityComponent(a, control, max, tol, b)` runs each motor's own speed loop (independent). `.follower(motor, MotorAlignmentValue.Aligned/Opposed)` on either component makes a motor copy the leader instead (use it for motors locked together, always for position). Followers only ever get the follow request (except a song's tones, through `Component.tone`): never send them commands. The alignment replaces the follower's Inverted setting, and a working follower reads the same velocity sign as its leader; opposite signs mean the alignment is wrong. Followers are logged under `Motors/<name>/...`.
- **Control types:** `VelocityComponent` sends speeds with `Kraken.VelocityControl` (velocity or Motion Magic velocity, each voltage or torque current; default velocity voltage); `PositionComponent` with `Kraken.PositionControl` (position, Motion Magic or Motion Magic Expo, each voltage or torque current; default Motion Magic voltage). Picked in the constructor; gains must match (volts or amps). Torque current needs Phoenix Pro. See `docs/subsystems.md`.
- **Limit checks:** position components refuse targets outside their safe range (keeping the last good target) and refuse everything until marked calibrated. Don't bypass them.
- **Robot manager** (`robot/RobotManager.java`): the robot's actions, one method each, returning a command (`intake()`, `outtake()`, `spinUp()`). Teleop binds them (`button.whileTrue(robot.manager.intake())`); autos fork or await them. Buttons and autos use these actions, not subsystem commands (exception: the drivetrain). An action that uses one subsystem returns its command; one that uses several is a `Command.noRequirements` coroutine that forks each subsystem's command, named `"Robot.<What>"`. Conflicts are settled by subsystem ownership: the last action started wins, and an idle subsystem runs its `idle()`. No state machine (see `docs/robot-manager.md`). Two teleop opmodes: `Teleop` (matches) and `Practice Teleop` (same controls; its `start()` runs `manager.startupSong()` unless FMS-attached): highest-priority commands play `STARTUP_SONG` on the drivetrain (a custom `SwerveRequest`, since CTRE's swerve thread replaces anything sent to its motors directly), intake and shooter (`Component.tone(hz)`, CTRE `MusicTone`, on every motor: followers play too, then go back to following), so nothing moves for about 3 seconds.
- **Opmodes** (`robot/opmodes/`): `@Teleop`, `@Autonomous`, `@Utility` classes picked on the Driver Station. Bindings and default commands made there end with the opmode.
- **Drivetrain:** each robot has its Tuner X file in `robot/constants/` (`CompBotTunerConstants.java`), left as generated except package, class name and a deleted `createDrivetrain()`. `Drivetrain.create()` picks it by `Constants.ROBOT`. Don't rename the fields inside Tuner X files.
- **One loop** in `Robot.robotPeriodic()`: sensors (`update()`), then the scheduler, then logging. No extra threads.
- **Logging:** everything goes to the log file. Use Epilogue (`@Logged`, opt-in on lib classes) or `Telemetry.log(...)`. Only values sent with `Logging.live(...)` also go to NetworkTables, under `/HOT/...`; keep that list short. In simulation and tests, logs go to `build/logs`.
- **Console in the log:** WPILib copies console output into the log (`console` entry) by watching `/home/systemcore/WPILIB_UserProgram.log`, but the Systemcore image doesn't write that file (output goes only to the system journal), so the entry stays empty. Console lines and errors are in the Driver Station's log instead (see below), or `journalctl` on the robot. Not fixed here: it's a WPILib / image mismatch.
- **Known WPILib alpha-8 bug:** a protobuf value logged with `update()` (the default) fails once a message is bigger than the last one ("failed to publish protobuf value: newPosition > limit"). It hits `Robot/scheduler`: not logged while commands run. Structs are fine.
- **Field and alliance** only in `robot/util/Field.java`. Write field locations as seen from the blue side and use `Field.forAlliance(...)`. Flips go around `Field.CENTER` with the season's `Field.SYMMETRY` (rotated or mirrored). Never assume where (0, 0) is: use `Field.CENTER`, `Field.LENGTH`/`WIDTH` and `Field.isOnField(...)`.
- **Field origin switch:** up to 2026, field (0, 0) is the blue wall corner with +x toward red (AdvantageScope "Blue Wall"). From 2027 it's the field center with +x toward **blue** (AdvantageScope "Center/Red (Systemcore)"): the axes also turn 180°. `Field.ORIGIN` picks one for everything: the robot pose, HOTVision, the field file (tag poses) and our locations all use the same origin, and nothing converts between them. It's `BLUE_WALL` while we use the 2026 field (alpha-8 field files, the 2026 HOTVision). `FieldTest.theFieldFileUsesOurOrigin` fails if the field file doesn't match `ORIGIN`; the rest of the build passes with either. Never assume "forward" is +x: use `Field.driverForward()`. AdvantageScope picks its coordinate system from the field chosen (2026 fields: "Blue Wall"); with `ORIGIN = CENTER` on a 2026 field, set Preferences → Coordinate System to "Center/Red (Systemcore)".
- **Helpers in `lib/`**: `Geometry` (aim at a point, project, swap a pose's heading or position), `PoseTolerance` (position and heading checked together), `EnergyMeter` (amp-hours per part). WPILib 2027 already has tunables (`org.wpilib.tunable`), `Rectangle2d`/`Ellipse2d`, `ChassisAccelerations`, interpolating maps, `Debouncer`, `Alert`, and `MathUtil` (lerp, deadband, `isNear`): use those, don't rewrite them.

## Docs

`docs/` has guides for students and mentors on how the code works (index: `docs/README.md`; subsystems and motor setups: `docs/subsystems.md`; robot manager: `docs/robot-manager.md`; logging: `docs/logging.md`; the Systemcore's own NT server on port 6810 and its topics: `docs/systemcore-diagnostics.md`). When a change affects something a guide describes, update the guide in the same commit, and check that its code examples still compile (copy them into a throwaway test file, run `./gradlew compileTestJava`, delete the file).

## Building

- Use the WPILib 2027 JDK: on the main PC it's `C:\Users\Public\wpilib\2027_alpha7\jdk` (the alpha-7 install also holds the alpha-8 libraries). Set `JAVA_HOME` to the WPILib JDK on whatever computer you are on.
- `./gradlew build` checks formatting (Spotless) and runs all tests, including `StartupTest`, which starts the robot in simulation and runs every opmode. Run `./gradlew spotlessApply` before building.
- Every change must keep `./gradlew build` passing. Tests are kept few on purpose (the students won't maintain them; behavior is tested on the robot): `StartupTest` (every opmode runs in simulation without crashing), `FieldTest`, `ComponentLimitsTest`, `GeometryTest`. Don't add tests that check robot details (step names, bus names, exact states): they break whenever the robot changes.
- If the `frc` MCP server (`.mcp.json`) is available, use it for WPILib 2027 / Phoenix APIs, and pass `frc_season: "2027"`. Many class names changed in 2027 (for example `ChassisSpeeds` → `ChassisVelocities`, `SwerveModuleState` → `SwerveModuleVelocity`), so check, don't guess. Compiling is the final check.

## Looking at robot logs

On the robot, logs are written to the Systemcore's drive (`/home/systemcore/logs`). The team pulls them with **HOTWire** (`PatMonsere/HOTWire`), which downloads, verifies and then deletes them from the robot, sorting them into its save folder by device, event and match. Logs are big (a `.hoot` can pass GitHub's 100 MB limit), so never commit them: keep them in HOTWire's save folder or the team Google Drive. Problems found in a test go in GitHub issues.

An agent on the pit laptop can also copy logs straight off the robot with `scp` (user `systemcore`, `10.0.67.2`; HOTWire's SSH key works). That only reads, so HOTWire can still pull and clean up later. The log still being written is cut off at the moment of the copy.

**Driver Station logs.** The 2027 Driver Station keeps its own `.wpilog` files in `C:\Users\Public\Documents\FIRSTDriverStation\Logs` (`FIRST_DS_<UTC date>_<time>.wpilog`). They hold the robot's alerts (`DS:/Dscomm/Alerts/...`; an alert's `active` value is 0 when it never fired), console lines and errors (`DS:/Dscomm/Console/...`, protobuf), and connection status.

HOTWire's Pit Test grading records from NetworkTables, but this code sends only the `/HOT/...` dashboard values there; motor readings are in the log file only, except while the Pit Test opmode runs: then each subsystem's `showLive(...)` also sends a few readings under `/HOT/Pit/<Subsystem>/...`.

- **People** open `.wpilog` files in AdvantageScope. `.hoot` files open in AdvantageScope (it converts them with CTRE's tools) or Phoenix Tuner X.
- **Agents** can't open AdvantageScope. To read a `.wpilog`, either export it to CSV with WPILib's DataLog Tool (in the WPILib install), or write a small throwaway Java program using `org.wpilib.datalog.DataLogReader` (it's in this project's dependencies) and run it with the WPILib JDK. Keep such programs out of `src/main`. Tips:
  - Put the jars on the classpath with Windows paths (copy `datalog-java` and `wpiutil-java` from the Gradle cache next to the program); the Windows JDK can't read `/c/...` paths.
  - Record timestamps are in **nanoseconds** (divide by 1e9 for seconds).
  - Struct values (`struct:Pose2d`, `struct:SwerveModuleVelocity[]`, ...) are little-endian doubles in schema order; the schema is in `/.schema/struct:<Name>`. `struct:ControlWord` is a bit field: robot mode at bits 56–57, enabled bit 58, e-stop bit 59, DS attached bit 61.
  - In Git Bash, set `MSYS_NO_PATHCONV=1`, or an argument like `/Drive/Pose` is turned into a Windows path.
  - Values logged only on change (targets, states) have few samples: hold the last value when comparing.
- Log names: `Drive/Pose`, `Drive/Velocity`, `Drive/ModuleVelocities`, `Drive/ModuleTargets`, `Drive/DriveCurrent`, `Drive/SteerCurrent`, `Drive/TotalCurrent`, `Drive/OdometryPeriod`, `Drive/FailedDaqs`; `Vision/<camera>/...` (`Accepted`, `Rejected`, `Pose`, `TagCount`, `AverageDistance`, `Ambiguity`, `LatencySeconds`); `Robot/intake/...`, `Robot/shooter/...` (Epilogue: targets, state, refusals, motor readings); `Robot/scheduler`; `Energy/Drive`, `Energy/Intake`, `Energy/Shooter`, `Energy/Total` (amp-hours since code started); `CAN/<bus>` (CANivore status: use, error counters, bus-off); `NT:/HOT/...` (dashboard values, including `HOT/CAN/<bus>/...`); `/DriverStation/...` and joysticks.
- What to look for in a drive test: whether each module's velocity follows its target, whether the pose path matches what the robot did, current spikes, and CAN trouble (`FailedDaqs` rising, `OdometryPeriod` jumping). Relate findings to what the team did and when (the log times match the Driver Station clock).

## Working with the team

- Write for high-school students and mentors: plain words, short sentences.
- Keep it plain WPILib where possible. Don't add frameworks, threads, or custom layers without asking.
- Don't change WPILib ecosystem files: `build.gradle`, `settings.gradle`, `vendordeps/`, `.wpilib/`, the Gradle wrapper, or what GradleRIO deploys. If a fix seems to need one, explain the problem and ask.
- Don't push to the HOTprogramming organization without asking.
