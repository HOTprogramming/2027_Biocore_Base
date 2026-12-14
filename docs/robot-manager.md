# The robot manager

The robot's **actions**: the commands that teleop's buttons and the autos run. The code is `robot/RobotManager.java`. Its actions are examples for the example intake and shooter: the new robot's actions come from how the drive team wants to play the game.

## Why

Teleop and every auto should do the same thing when they "intake" or "shoot". If each one built its own commands, they would drift apart. So the actions live in **one place**, and teleop and autos both use them.

```
Driver buttons ─┐                      ┌─► intake.intake()
                ├─► robot.manager.X() ─┤   intake.outtake()
Auto routine ───┘                      └─► shooter.spinUp()   (or a recipe using several)
```

- **Each action is a command.** Most run until interrupted (until the button is let go).
- **Buttons and autos use the manager's actions**, not subsystem commands. (The drivetrain is the exception: it's used directly.)
- **Two actions that need the same subsystem don't run together.** The one started last takes the subsystem, and the other one ends. When nothing uses a subsystem, its `idle()` runs (rollers off, pivot in).

WPILib guide: [Commands v3](https://docs.wpilib.org/en/latest/docs/software/commandbased/commands-v3/index.html).

## Using an action

```java
// Teleop: runs while the button is held.
driver.leftTrigger().whileTrue(robot.manager.intake());
driver.rightTrigger().whileTrue(robot.manager.spinUp());

// Auto: fork it; it stops when the routine ends.
coroutine.fork(robot.manager.intake());
coroutine.await(robot.drivetrain.driveRobotRelative(1.0, 0, 0).withTimeout(Seconds.of(2)));
```

## Adding an action

**One subsystem:** write the command in the subsystem (named `"<Subsystem>.<What>"`), then return it.

```java
public Command outtake() {
  return intake.outtake();
}
```

**Several subsystems:** the action is a short recipe. Fork one command per subsystem, and wait for what the next step needs. (The indexer and `atSpeed` here are made up.)

```java
public Command shoot() {
  return Command.noRequirements(
          coroutine -> {
            coroutine.fork(intake.stow());
            coroutine.fork(shooter.spinUp());
            coroutine.waitUntil(shooter::atSpeed);
            coroutine.await(indexer.feed());
          })
      .named("Robot.Shoot");
}
```

- Each forked command takes its subsystem only while it runs. When the action ends, everything it started stops, and each subsystem goes back to its `idle()`.
- If another action takes one of those subsystems, the whole recipe ends. That's usually what you want: the driver changed their mind.
- **Rules that must always hold** (an arm and elevator that must never collide) go inside the subsystem's commands and components, not in actions. Then no action can break them.

Then bind it in teleop: `driver.rightBumper().whileTrue(robot.manager.shoot());`

## Things to know

- **Last button wins.** Hold intake, then press outtake: outtake runs. Let go of outtake and the intake is idle, even though the intake button is still held. Press it again to intake. If two buttons need a fixed winner, give one action `withPriority(...)`.
- **Startup siren (practice only).** When the **Practice Teleop** opmode is enabled (and the field system isn't attached), `startupSong()` plays a short tune through the drivetrain, intake and shooter motors (CTRE's `MusicTone`). Its commands have the highest priority, so nothing moves and buttons do nothing for about 3 seconds. Change the tune in `STARTUP_SONG`; components play notes with `tone(hz)`.
- **Disabling ends every action.** Nothing restarts on enable until a button is pressed (or the auto starts).
- **The pit test** runs subsystem commands directly, one step at a time. That's fine: nothing else runs during the pit test.
- **Check it on the robot:** the log has each subsystem's targets and readings (`Robot/<subsystem>/...`).
