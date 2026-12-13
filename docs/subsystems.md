# Subsystems and motors

How to build a mechanism. The intake (`mechanisms/Intake.java`, `constants/IntakeConstants.java`) is the example: copy those two files to start a new one.

## The pieces

```
Intake                         a subsystem: commands like intake(), stow()
 ├─ PositionComponent (pivot)  moves to positions; refuses unsafe ones
 │   └─ Kraken (+ CANcoder)
 └─ VelocityComponent (roller) spins at a speed; refuses speeds above a maximum
     └─ Kraken (leader) + follower Krakens
```

- **Kraken:** one motor (a TalonFX), and its CANcoder if it has one. It applies the configuration at startup and reads the motor every loop.
- **Component:** a group of motors doing one job (a pivot, a roller). It checks every target before sending it.
- **Subsystem:** built from components. Other code uses it only through its commands. It never touches a motor directly.

**Safety rules built in:**

- A **position** component refuses targets outside its safe range (the last good target stays). Until it's marked calibrated, it refuses every move and the motor goes limp.
- A **velocity** component refuses speeds above its maximum.
- If a motor's **configuration failed**, its component refuses everything, and the Driver Station shows an alert.
- Every refusal is logged (`refused`) with the reason.

## Which setup do I need?

| The mechanism has... | Setup |
|---|---|
| one roller motor | [1. One motor](#1-one-roller-motor) |
| one roller turned by two or more motors | [2. Follower](#2-one-roller-several-motors-follower) |
| two rollers on separate shafts, same speed | [3. Independent motors](#3-two-rollers-same-speed-independent) |
| two rollers at different speeds | two components, one per roller |
| a pivot, arm or elevator with a CANcoder | [4. Pivot](#4-pivot-with-a-cancoder) |
| a pivot with two motors | [4. Pivot](#4-pivot-with-a-cancoder) + a follower |

**Follower or independent?** Use a **follower** when the motors are locked together (same shaft, gears, chain), and **always** for positions: two position loops on one gearbox fight each other. Use **independent** motors only when they turn separate things.

## Examples

Each example is a field in the subsystem. The values (`ROLLER_MOTOR_ID`, ...) go in its constants file. Every motor gets:

- a **name** (`"Intake/Roller"`), used in the logs and alerts;
- a **CAN ID** and **bus**;
- a **configuration** (current limits, direction, brake or coast, gains);
- a **simulation model**, `SimMotor.ifSimulation(inertia, gearing)`, so it moves in simulation (it's `null` on the robot).

### 1. One roller motor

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
        Kraken.VelocityControl.VELOCITY_VOLTAGE, // how speeds are sent
        ROLLER_MAX_RPS, // fastest safe speed (rotations per second)
        ROLLER_TOLERANCE_RPS); // how close counts as "at speed"
```

Use it: `roller.setTarget(ROLLER_INTAKE_RPS)`, `roller.stop()`, `roller.atTarget()`, `roller.getState()` (speed now).

### 2. One roller, several motors (follower)

The leader runs the speed loop; each follower copies it. The example intake does this with three motors.

```java
@Logged
private final VelocityComponent roller =
    new VelocityComponent(
            new Kraken("Intake/Roller", ROLLER_MOTOR_ID, ROLLER_BUS, rollerConfig(),
                SimMotor.ifSimulation(ROLLER_SIM_INERTIA, ROLLER_SIM_GEARING)),
            Kraken.VelocityControl.VELOCITY_VOLTAGE,
            ROLLER_MAX_RPS,
            ROLLER_TOLERANCE_RPS)
        .follower(
            new Kraken("Intake/Roller2", ROLLER_2_MOTOR_ID, ROLLER_BUS, rollerConfig(),
                SimMotor.ifSimulation(ROLLER_SIM_INERTIA, ROLLER_SIM_GEARING)),
            MotorAlignmentValue.Opposed); // mounted facing the leader
```

- **`Aligned`** if both motors spin the same way; **`Opposed`** if they face each other. This replaces the follower's own `Inverted` setting.
- **Same CAN bus as the leader**, or the follower never hears it.
- **Never command a follower.** The component only talks to the leader.
- More followers: `.follower(a, ...).follower(b, ...)`.

### 3. Two rollers, same speed (independent)

List more motors after the settings. Each runs its own speed loop with the same target, and each motor's `Inverted` setting decides its direction.

```java
new VelocityComponent(
    topMotor, Kraken.VelocityControl.VELOCITY_VOLTAGE, ROLLER_MAX_RPS, ROLLER_TOLERANCE_RPS,
    bottomMotor);
```

### 4. Pivot with a CANcoder

The CANcoder knows the real angle at power-on, so there's no homing.

```java
@Logged
private final PositionComponent pivot =
    new PositionComponent(
        new Kraken(
            "Intake/Pivot",
            PIVOT_MOTOR_ID,
            PIVOT_BUS,
            pivotConfig(),
            PIVOT_CANCODER_ID, // must be on the motor's CAN bus
            pivotCancoderConfig(Utils.isSimulation()),
            SimMotor.ifSimulation(PIVOT_SIM_INERTIA, PIVOT_SIM_GEARING)),
        Kraken.PositionControl.MOTION_MAGIC_VOLTAGE, // smooth moves
        PIVOT_MIN, // lowest safe position
        PIVOT_MAX, // highest safe position
        PIVOT_TOLERANCE, // how close counts as "at target"
        PIVOT_CALIBRATED); // false until checked on the robot
```

- **Units** are pivot rotations. `pivotConfig()` points the motor at the CANcoder and sets the gear ratio.
- **Motion Magic** moves at the cruise velocity and acceleration in the configuration. Set the cruise velocity close to what the pivot really reaches, or it slams and draws a lot of current.
- Use it in a command: `pivot.setTarget(PIVOT_DEPLOYED); coroutine.waitUntil(pivot::atTarget);`
- **Two motors:** add `.follower(...)` like example 2. Put the CANcoder and gains on the leader; give the follower current limits and brake mode.

## Control types

Picked right after the leader motor. The gains in the configuration must match: `VOLTAGE` gains are in volts, `TORQUE_CURRENT` gains are in amps.

| Type | Does |
|---|---|
| `VELOCITY_VOLTAGE` (usual for speeds) | goes to the new speed right away |
| `MOTION_MAGIC_VELOCITY_VOLTAGE` | ramps up to the speed (gentler on a flywheel) |
| `MOTION_MAGIC_VOLTAGE` (usual for positions) | smooth move: speeds up, cruises, slows down |
| `POSITION_VOLTAGE` | pushes straight to the target as hard as the gains allow |
| `MOTION_MAGIC_EXPO_VOLTAGE` | smooth move shaped by the mechanism's own kV and kA |
| `..._TORQUE_CURRENT` versions | the same, in amps (needs Phoenix Pro on the motor) |

More: CTRE's [Motion Magic](https://v6.docs.ctr-electronics.com/en/stable/docs/api-reference/device-specific/talonfx/motion-magic.html) guide.

## Current limits

Set current limits on **every** motor, in its configuration. They protect the motor, the breaker and the battery. CTRE explains how to pick them: [Improving Performance with Current Limits](https://v6.docs.ctr-electronics.com/en/stable/docs/hardware-reference/talonfx/improving-performance-with-current-limits.html).

To change them while the robot runs (say a gentle limit while holding a game piece), call `setCurrentLimits` on the component. It changes only the current limits, on every motor in the component:

```java
// In the constants file:
public static final CurrentLimitsConfigs ROLLER_HOLD_LIMITS =
    new CurrentLimitsConfigs().withSupplyCurrentLimit(15).withSupplyCurrentLimitEnable(true);

// In a command:
roller.setCurrentLimits(ROLLER_HOLD_LIMITS);
```

It's only sent when the limits change, so calling it every loop is fine. Fill in every limit you use: one left out goes back to its default.

## The whole subsystem

The parts every subsystem has (shortened from `Intake.java`):

```java
@Logged(strategy = Logged.Strategy.OPT_IN)
public class Intake implements Mechanism {
  @Logged private final PositionComponent pivot = /* example 4 */;
  @Logged private final VelocityComponent roller = /* example 1 */;

  public Intake() {
    setDefaultCommand(idle());
  }

  public void update() { // Robot calls this every loop
    pivot.update();
    roller.update();
  }

  public void stop() { // Robot calls this on disable
    pivot.stop();
    roller.stop();
  }

  @Override
  public Command idle() { // the safe default: rollers off, pivot in
    return run(coroutine -> {
          roller.stop();
          pivot.setTarget(PIVOT_STOWED);
          coroutine.park();
        })
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Intake.Idle");
  }

  public Command intake() { // deploy, then roll in; runs until interrupted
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

- Name every command `"<Subsystem>.<What>"`, so the log shows what ran.
- `coroutine.waitUntil(...)` waits for a condition; `coroutine.park()` waits until the command is interrupted. See WPILib's [Commands v3](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/index.html).
- Mark each component `@Logged`, and its target, speed or position, and current are logged under `Robot/<subsystem>/...`.

## Adding it to the robot

1. **Constants file:** CAN IDs, buses, positions, speeds, limits, motor configurations. Put the unit on every value. Start with the calibrated flag `false`.
2. **`Robot.java`:** a `@Logged` field for the subsystem, `update()` in `robotPeriodic()`, `stop()` in `disabledInit()`, and an `EnergyMeter` for it.
3. **`RobotManager.java`:** actions that run its commands ([guide](robot-manager.md)).
4. **`PitTestOpMode.java`:** steps that run its commands, and a `showLive(...)` call so HOTWire can grade it.
5. **`./gradlew build`** must pass. Then check it on the robot.

## Checking on the robot

Go slowly, with the mechanism free to move and someone at the disable button.

1. **Directions.** Run each motor slowly (pit test). Wrong way? Change that motor's `Inverted` setting (for a follower, switch `Aligned`/`Opposed`).
2. **Followers.** In the log, a working follower's velocity has the **same sign** as its leader's, even when `Opposed`. Opposite signs, high current and little movement mean the motors are fighting: disable and switch the alignment.
3. **Positions and limits.** With the calibrated flag `false` (motor limp), move the mechanism by hand to each end and read its position in the log. Set the safe range a little inside those, then set the flag `true`.
4. **Currents.** Watch `supplyAmps` and `statorAmps` in the log during hard moves. A mechanism that sits at its current limit is stuck or geared wrong.
