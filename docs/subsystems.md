# Subsystems and motors

How to build a subsystem and set up its motors, using the intake as the example: `robot/mechanisms/Intake.java` and `robot/constants/IntakeConstants.java`. Copy those two files to start a new subsystem.

The real intake has one pivot motor (with a CANcoder) and three roller motors: a leader and two followers. The examples below show one roller motor first, then the other ways the intake could be built: more rollers, more motors on one roller (the real intake), two motors on the pivot. Every subsystem uses the same setups.

## The pieces

```
Intake                         a v3 Mechanism: commands like intake(), stow()
 ├─ PositionComponent (pivot)  moves to positions; refuses unsafe ones
 │   └─ Kraken (+ CANcoder)
 └─ VelocityComponent (roller) spins at a speed; refuses speeds above a maximum
     └─ Kraken (leader) + 2 follower Krakens
```

- **Kraken** (`lib/subsystems/Kraken.java`): one Kraken motor (a TalonFX), and its CANcoder if it has one. It applies the configuration (retrying up to 5 times), reads the motor once per loop, and sends commands only when they change. Nothing but a component should use one.
- **Component** (`lib/subsystems/PositionComponent.java`, `lib/subsystems/VelocityComponent.java`): a group of motors doing one job. It owns its motors and checks every target before sending it.
- **Subsystem** (`robot/mechanisms/`): built from components. Other code uses it only through its commands. It never touches a motor directly.

Rules that keep this safe:

- **Position components refuse unsafe targets.** A target outside the safe range (or not a number) is refused and the last good target stays, so the pivot doesn't drop. Until the component is marked calibrated, every move is refused and the motor goes limp.
- **Velocity components refuse speeds above the maximum**, either direction.
- **A motor whose configuration failed** makes its component refuse everything (its current limits are unknown). The Driver Station shows an alert.
- Every refusal is logged (`refused`) and printed once to the console.

## Which setup do I need?

| The intake has... | Setup | Example below |
|---|---|---|
| one roller motor | `VelocityComponent`, one motor | [1](#1-one-roller-motor) |
| top and bottom rollers on separate shafts, same speed | `VelocityComponent`, two motors (independent) | [2](#2-top-and-bottom-rollers-same-speed-independent) |
| one roller driven by two or more motors (the real intake: three) | `VelocityComponent` + `.follower(...)` | [3](#3-one-roller-two-motors-follower) |
| top and bottom rollers at different speeds | two `VelocityComponent`s | [4](#4-top-and-bottom-rollers-at-different-speeds) |
| a pivot with one motor and a CANcoder (the real intake) | `PositionComponent`, one motor + CANcoder | [5](#5-pivot-with-a-cancoder) |
| a pivot driven by two motors | `PositionComponent` + `.follower(...)` | [6](#6-pivot-with-two-motors-follower) |

**Independent or follower?** Independent motors each run their own control loop, with the same target. A follower doesn't run a loop: it copies the leader's output inside the motor controller.

- Use **independent** when the motors aren't locked together, or for rollers where it already works (the 2026 robot ran its three intake roller motors this way; this code makes two of them followers).
- Use a **follower** when the motors are locked together by gears, chain or a shaft, and **always for position**. Two position loops on one gearbox fight: their encoders never agree exactly, so each pushes toward its own idea of the target. That wastes current and heats the motors.

## Examples

All examples are fields in `Intake`, with the values in `IntakeConstants` (which `Intake` imports with `import static ...IntakeConstants.*`). Constants that the real intake doesn't have yet (like `TOP_ROLLER_ID`) are named the way you would add them. Each motor gets:

- a **name**, `"Intake/<Part>"`, used in the logs and console messages;
- a **CAN ID** and **bus** (`Constants.CAN_BUS` for the mechanism CANivore, `Constants.SYSTEMCORE_CAN` for the Systemcore's own CAN port);
- a **configuration** (current limits, invert, brake or coast, gains);
- a **simulation model**, `SimMotor.ifSimulation(inertia, gearing)`: it moves the motor in simulation and is `null` on the robot. Give every motor one, followers too.

### 1. One roller motor

The simplest roller. (The real intake's roller has three motors: see example 3.)

```java
@Logged
private final VelocityComponent roller =
    new VelocityComponent(
        new Kraken(
            "Intake/Roller",
            ROLLER_MOTOR_ID,
            ROLLER_BUS,
            rollerConfig(),
            SimMotor.ifSimulation(ROLLER_SIM_INERTIA, ROLLER_SIM_GEARING)),
        Kraken.VelocityControl.VELOCITY_VOLTAGE, // how speeds are sent (see Control types)
        ROLLER_MAX_RPS, // fastest safe speed, either direction (rps)
        ROLLER_TOLERANCE_RPS); // how close counts as "at speed"
```

Use it: `roller.setTarget(ROLLER_INTAKE_RPS)`, `roller.stop()` or `roller.setTarget(0)`, `roller.atTarget()`, `roller.getState()` (current speed, rps).

### 2. Top and bottom rollers, same speed (independent)

Two rollers on separate shafts, each with its own motor. Both motors get the same speed, and each runs its own speed loop.

```java
@Logged
private final VelocityComponent rollers =
    new VelocityComponent(
        new Kraken(
            "Intake/TopRoller",
            TOP_ROLLER_ID,
            ROLLER_BUS,
            rollerConfig(InvertedValue.CounterClockwise_Positive),
            SimMotor.ifSimulation(ROLLER_SIM_INERTIA, ROLLER_SIM_GEARING)),
        Kraken.VelocityControl.VELOCITY_VOLTAGE,
        ROLLER_MAX_RPS,
        ROLLER_TOLERANCE_RPS,
        new Kraken( // more motors after the settings: each runs its own speed loop
            "Intake/BottomRoller",
            BOTTOM_ROLLER_ID,
            ROLLER_BUS,
            rollerConfig(InvertedValue.Clockwise_Positive),
            SimMotor.ifSimulation(ROLLER_SIM_INERTIA, ROLLER_SIM_GEARING)));
```

- **Direction:** each motor's own `Inverted` setting decides which way is positive. The top and bottom rollers spin opposite ways to pull a game piece in, so they get opposite inverts (here `rollerConfig` takes the invert as a parameter).
- The first motor is the **leader**: `getState()` and `atTarget()` use it, and Epilogue logs it with the component (`leader/...`). The others are logged under `Motors/<name>/...`.
- `supplyAmps()` and `statorAmps()` add up every motor in the component.

### 3. One roller, two motors (follower)

One roller shaft with a motor on each end. The leader runs the speed loop; the follower copies its output. The real intake does this with three motors (`Intake/Roller` leads, `Intake/Roller2` follows `Aligned`, `Intake/Roller3` follows `Opposed`).

```java
@Logged
private final VelocityComponent roller =
    new VelocityComponent(
            new Kraken(
                "Intake/Roller",
                ROLLER_MOTOR_ID,
                ROLLER_BUS,
                rollerConfig(),
                SimMotor.ifSimulation(ROLLER_SIM_INERTIA, ROLLER_SIM_GEARING)),
            Kraken.VelocityControl.VELOCITY_VOLTAGE,
            ROLLER_MAX_RPS,
            ROLLER_TOLERANCE_RPS)
        .follower(
            new Kraken(
                "Intake/RollerFollower",
                ROLLER_FOLLOWER_ID,
                ROLLER_BUS,
                rollerConfig(),
                SimMotor.ifSimulation(ROLLER_SIM_INERTIA, ROLLER_SIM_GEARING)),
            MotorAlignmentValue.Opposed); // facing the leader: it spins the other way to help
```

- **`Aligned`** if both motors spin the same way to turn the roller. **`Opposed`** if they face each other (one on each end of the shaft usually means `Opposed`).
- **The alignment replaces the follower's own `Inverted` setting**, so don't fix the follower's direction in its configuration: change the alignment. Its other settings (current limits, brake or coast) still apply. Gains aren't used.
- **The follower must be on the leader's CAN bus.** Nothing checks this: a follower on another bus never hears its leader and just sits still.
- **Never command a follower.** Any other command would replace "follow", and it would stop helping. The component sends commands only to the leader; when the leader stops, the follower stops too.
- Add more followers by chaining: `.follower(a, ...).follower(b, ...)`.
- A component can have independent motors **and** followers. The followers copy the first motor.

### 4. Top and bottom rollers at different speeds

One component means one speed. If the top roller should spin faster than the bottom one, use two components and set each one in the commands:

```java
@Logged private final VelocityComponent topRoller = /* like example 1 */;
@Logged private final VelocityComponent bottomRoller = /* like example 1 */;

public Command intake() {
  return run(coroutine -> {
        pivot.setTarget(PIVOT_DEPLOYED);
        coroutine.waitUntil(pivot::atTarget);
        topRoller.setTarget(TOP_ROLLER_INTAKE_RPS);
        bottomRoller.setTarget(BOTTOM_ROLLER_INTAKE_RPS);
        coroutine.park();
      })
      .named("Intake.Intake");
}
```

### 5. Pivot with a CANcoder

This is the real intake's pivot. The CANcoder gives the true angle at power-on, so the pivot doesn't need homing.

```java
@Logged
private final PositionComponent pivot =
    new PositionComponent(
        new Kraken(
            "Intake/Pivot",
            PIVOT_MOTOR_ID,
            PIVOT_BUS,
            pivotConfig(),
            PIVOT_CANCODER_ID, // the CANcoder must be on the motor's bus
            pivotCancoderConfig(Utils.isSimulation()),
            SimMotor.ifSimulation(PIVOT_SIM_INERTIA, PIVOT_SIM_GEARING)),
        Kraken.PositionControl.MOTION_MAGIC_VOLTAGE, // how positions are sent (see Control types)
        PIVOT_MIN, // lowest safe position
        PIVOT_MAX, // highest safe position
        PIVOT_TOLERANCE, // how close counts as "at target"
        PIVOT_CALIBRATED); // false until positions and limits are checked on the robot
```

- **Positions** are in pivot rotations: the motor's configuration sets the sensor (`FeedbackSensorSource = RemoteCANcoder`) and the ratio. See `pivotConfig()` in `IntakeConstants`. For the intake, smaller is further out (`PIVOT_DEPLOYED` is 0.07, `PIVOT_STOWED` is 0.61).
- **Moves use Motion Magic.** The cruise velocity and acceleration are in the motor's configuration. Keep the cruise velocity close to what the pivot really reaches; too high, and it moves at full speed (the 2026-11-24 test saw about 87 A).
- **In simulation** the CANcoder's magnet offset is 0 (`pivotCancoderConfig(true)`), so simulated positions start at 0.
- Use it: `pivot.setTarget(PIVOT_DEPLOYED)`, then `coroutine.waitUntil(pivot::atTarget)` in a command. The motor holds the target until it gets a new one or `stop()`.

### 6. Pivot with two motors (follower)

A heavier pivot with a motor on each side. The left motor leads, with the CANcoder.

```java
@Logged
private final PositionComponent pivot =
    new PositionComponent(
            new Kraken(
                "Intake/PivotLeft",
                PIVOT_MOTOR_ID,
                PIVOT_BUS,
                pivotConfig(),
                PIVOT_CANCODER_ID,
                pivotCancoderConfig(Utils.isSimulation()),
                SimMotor.ifSimulation(PIVOT_SIM_INERTIA, PIVOT_SIM_GEARING)),
            Kraken.PositionControl.MOTION_MAGIC_VOLTAGE,
            PIVOT_MIN,
            PIVOT_MAX,
            PIVOT_TOLERANCE,
            PIVOT_CALIBRATED)
        .follower(
            new Kraken(
                "Intake/PivotRight",
                PIVOT_FOLLOWER_ID,
                PIVOT_BUS,
                pivotFollowerConfig(),
                SimMotor.ifSimulation(PIVOT_SIM_INERTIA, PIVOT_SIM_GEARING)),
            MotorAlignmentValue.Opposed); // mirrored on the other side
```

- Only the leader runs Motion Magic, checks the safe range and decides "at target". Put the CANcoder, gains and Motion Magic settings on the leader.
- The follower's configuration (`pivotFollowerConfig()`) needs current limits and brake mode. Brake matters: when the pivot goes limp, both motors should hold as well as they can.
- If any motor's configuration fails, the whole pivot refuses to move.
- The same setup works for any position mechanism with two motors (an elevator, an arm).

## Control types

Each component sends its targets one way, picked where it's made. The control type always comes right after the leader motor, so every subsystem shows how its motors are driven.

| Component | Control type | Usual choice |
|---|---|---|
| `VelocityComponent` | `VELOCITY_VOLTAGE`, `VELOCITY_TORQUE_CURRENT`, `MOTION_MAGIC_VELOCITY_VOLTAGE`, `MOTION_MAGIC_VELOCITY_TORQUE_CURRENT` | `VELOCITY_VOLTAGE` |
| `PositionComponent` | `POSITION_VOLTAGE`, `POSITION_TORQUE_CURRENT`, `MOTION_MAGIC_VOLTAGE`, `MOTION_MAGIC_TORQUE_CURRENT`, `MOTION_MAGIC_EXPO_VOLTAGE`, `MOTION_MAGIC_EXPO_TORQUE_CURRENT` | `MOTION_MAGIC_VOLTAGE` |

```java
new VelocityComponent(
    new Kraken(/* ... */), // the leader
    Kraken.VelocityControl.VELOCITY_TORQUE_CURRENT, // then the control type
    ROLLER_MAX_RPS,
    ROLLER_TOLERANCE_RPS);

new PositionComponent(
    new Kraken(/* ... */), // the leader
    Kraken.PositionControl.POSITION_VOLTAGE, // then the control type
    PIVOT_MIN,
    PIVOT_MAX,
    PIVOT_TOLERANCE,
    PIVOT_CALIBRATED);
```

- **The gains must match the type.** `VOLTAGE` gains are in volts (kV about 0.12 for a Kraken X60); `TORQUE_CURRENT` gains are in amps. Switching the type means new gains.
- **`POSITION_*`** goes straight to the target as hard as the gains push. **`MOTION_MAGIC_*`** follows a smooth profile from the MotionMagic configuration (cruise velocity and acceleration). **`MOTION_MAGIC_EXPO_*`** uses `MotionMagicExpo_kV` and `kA` instead. For speeds, **`VELOCITY_*`** asks for the new speed at once; **`MOTION_MAGIC_VELOCITY_*`** ramps to it at `MotionMagicAcceleration` (gentler spin-up for a flywheel or heavy roller).
- **`TORQUE_CURRENT` needs Phoenix Pro** on the motor (the 2026 code used `VELOCITY_TORQUE_CURRENT` for its rollers and indexer, so those motors should have it; check new motors in Tuner X). Its output is capped by the `TorqueCurrent` peaks in the configuration, so set those.
- Limit checks, refusals, `atTarget()` and followers work the same with every type. The log shows the type (`control`).

## The whole subsystem

The parts every subsystem has (shortened from `Intake.java`):

```java
@Logged(strategy = Logged.Strategy.OPT_IN)
public class Intake implements Mechanism {
  @Logged private final PositionComponent pivot = /* example 5 */;
  @Logged private final VelocityComponent roller = /* example 1 */;

  public Intake() {
    setDefaultCommand(idle());
  }

  /** Reads the motors. Robot calls this every loop, before the scheduler. */
  public void update() {
    pivot.update();
    roller.update();
  }

  /** Every motor off. Robot calls this on disable. */
  public void stop() {
    pivot.stop();
    roller.stop();
  }

  /** All motors' supply current, for the energy log. */
  public double supplyAmps() {
    return pivot.supplyAmps() + roller.supplyAmps();
  }

  /** The safe default, at the lowest priority: rollers stop, the pivot comes in. */
  @Override
  public Command idle() {
    return run(coroutine -> {
          roller.stop();
          pivot.setTarget(PIVOT_STOWED);
          coroutine.park();
        })
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Intake.Idle");
  }

  /** Deploys, then rolls in once out. Runs until interrupted. */
  public Command intake() {
    return run(coroutine -> {
          pivot.setTarget(PIVOT_DEPLOYED);
          coroutine.waitUntil(pivot::atTarget);
          roller.setTarget(ROLLER_INTAKE_RPS);
          coroutine.park();
        })
        .named("Intake.Intake");
  }
}
```

- Name every command `"Intake.<What>"`, so the log shows what ran.
- `coroutine.park()` waits until the command is interrupted; `coroutine.waitUntil(...)` waits for a condition.
- Mark each component field `@Logged`, so Epilogue logs its target, state, refusals and the leader's readings under `Robot/intake/...`.

## Wiring it into the robot

This is how the intake is connected. A new subsystem needs the same five steps.

1. **Constants:** `IntakeConstants.java` in `robot/constants/` has the CAN IDs, buses, positions, speeds, limits, simulation values and motor configurations. Label units on every value. Set current limits on every motor. A new mechanism starts with `PIVOT_CALIBRATED = false` (or its own `..._CALIBRATED`).
2. **`Robot.java`:**
   - the field `@Logged public final Intake intake;`, created in the constructor;
   - `intake.update()` in step 1 of `robotPeriodic()` (sensors);
   - `intake.stop()` in `disabledInit()`;
   - an `EnergyMeter` for it (`Energy/Intake`).
3. **`RobotManager.java`:** the robot states that run its commands (`INTAKING` runs `intake.intake()`, `OUTTAKING` runs `intake.outtake()`) and their transitions. Buttons and autos ask for states; they never run subsystem commands directly.
4. **`PitTestOpMode.java`:** steps that run its commands (stow, deploy and roll in, outtake), so the pit crew can check it. Each step has a minimum time (long enough for HOTWire's check window), a goal (`intake::isStowed`, ...) and a timeout.
5. **Tests:** `./gradlew build` runs the whole robot in simulation. `RobotSimTest` holds the intake trigger and checks that the pivot deploys and the roller spins; add checks like these for new behavior.

## Checking on the robot

Do these slowly, with the intake free to move and someone at the disable button.

1. **Directions, one motor at a time.** Run the intake slowly (pit test). The pivot should move out for smaller targets, and the roller should pull in for positive speeds. If not, change that motor's `Inverted` setting.
2. **Followers.** Move the mechanism slowly and compare the leader's velocity with the follower's (`Motors/<name>/Velocity`). The leader is logged with its component: `Robot/intake/pivot/leader/velocity` for the pivot, `Robot/intake/roller/leader/velocity` for the roller. A working follower reads the **same sign** as its leader, even when `Opposed`. Opposite signs mean the alignment is wrong and the motors are fighting (both currents high, little movement): disable and switch `Aligned`/`Opposed`.
3. **Positions and limits** (the pivot). With the motor limp (`PIVOT_CALIBRATED = false`), move the pivot by hand and read its position at each end (`Robot/intake/pivot/leader/position`). Set the safe range a little inside them. Then set `PIVOT_CALIBRATED = true`.
4. **Speeds and currents.** Watch `statorAmps` and `supplyAmps` in the log during a hard move (in code: `component.statorAmps()` and `supplyAmps()`, every motor added up). The pivot shouldn't sit at its current limit.
