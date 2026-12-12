# The robot manager and robot states

How the robot decides what to do: what the driver's buttons and the autos ask for, how the robot manager turns that into subsystem commands, and how to add a state. The code is `robot/RobotManager.java`.

## Why there's a robot manager

A real robot has subsystems that must work together. The intake has to be out before the rollers spin. Later, a shooter might need the intake to stop feeding until it's up to speed. If every button ran subsystem commands on its own, that coordination would be spread over teleop, every auto and the pit test, and two buttons could fight over the same subsystem.

So there's **one place** that decides: the robot manager. It holds the **robot states** (what the whole robot is doing) and the rules for moving between them.

```
                                        ┌─► DISABLED   (robot disabled; nothing runs)
Driver buttons ─┐                       ├─► IDLE       (nothing runs; subsystems idle)
                ├─► "wanted" states ──► │   INTAKING   runs intake.intake()
Auto routine ───┘   (requests)          └─► OUTTAKING  runs intake.outtake()
                                         the robot manager picks one state
```

- **Opmodes ask; the manager decides.** Teleop and autos only say what they *want* (`manager.request(State.INTAKING)`). The manager's transitions decide what actually happens.
- **Each state runs one command**, which tells each subsystem what to do.
- **Buttons and autos never run subsystem commands directly.** A subsystem command started outside the manager would take that subsystem away from the state that's using it, and the state machine would end.

## The states today

| State | Runs | When |
|---|---|---|
| `DISABLED` | nothing | from power-on, and whenever the robot is disabled |
| `IDLE` | nothing: every subsystem runs its own `idle()` (intake: rollers stop, pivot comes in) | when enabled and nothing is wanted |
| `INTAKING` | `intake.intake()`: deploy the pivot, then roll in | while intaking is wanted (and outtaking isn't) |
| `OUTTAKING` | `intake.outtake()`: deploy the pivot and roll out | while outtaking is wanted; it wins over intaking |

So the intake comes in whenever nothing is wanted: let go of the trigger, or the auto's request ends, and the pivot stows. Every intake starts by deploying it again. (Otherwise the intake stays out after teleop, and an auto that starts with it out looks like it doesn't intake.)

## Asking for a state

`manager.request(State.X)` returns a command that adds `X` to the **wanted** states while it runs, and removes it when it ends. It doesn't need any subsystem, so it never conflicts with anything.

**Teleop** (`opmodes/TeleopOpMode.java`): hold a button to want a state.

```java
driver.leftTrigger().whileTrue(robot.manager.request(State.INTAKING));
driver.leftBumper().whileTrue(robot.manager.request(State.OUTTAKING));
```

Both can be held at once. The wanted states are a set, and the transitions decide which wins.

**Autos** (`opmodes/DriveAndIntakeAuto.java`): fork the request inside the routine. A forked command stops when the routine ends, which ends the request.

```java
coroutine.fork(robot.manager.request(State.INTAKING));
coroutine.await(robot.drivetrain.driveRobotRelative(1.0, 0, 0).withTimeout(Seconds.of(2)));
```

The drivetrain and the shooter are the exceptions: opmodes use them directly (the drive's default command, `xLock()`, the auto's drive; teleop's right trigger runs `shooter.spinUp()`), because no state uses them yet. Once a state uses one (for example a SHOOTING state), its buttons must ask for that state instead.

## How the state machine works

The manager is a WPILib Commands v3 `StateMachine`, written like the WPILib examples:

```java
StateMachine machine = new StateMachine("RobotManager");

// States, and the command each one runs.
var disabled =
    machine.addState(Command.noRequirements(Coroutine::park).named("RobotManager.Disabled"));
var idle = machine.addState(Command.noRequirements(Coroutine::park).named("RobotManager.Idle"));
var intaking = machine.addState(intake.intake());
var outtaking = machine.addState(intake.outtake());

// Transitions: one line each. If two fire at once, the first one listed wins.
// Disabling wins over everything. Leaving DISABLED goes straight to the wanted state.
machine.switchFromAny(idle, intaking, outtaking).to(disabled).when(RobotState::isDisabled);
disabled.switchTo(outtaking).when(() -> RobotState.isEnabled() && wants(State.OUTTAKING));
disabled.switchTo(intaking).when(() -> RobotState.isEnabled() && wants(State.INTAKING));
disabled.switchTo(idle).when(RobotState::isEnabled);

idle.switchTo(outtaking).when(() -> wants(State.OUTTAKING));
idle.switchTo(intaking).when(() -> wants(State.INTAKING));

intaking.switchTo(outtaking).when(() -> wants(State.OUTTAKING));
intaking.switchTo(idle).when(() -> !wants(State.INTAKING));

outtaking.switchTo(intaking).when(() -> !wants(State.OUTTAKING) && wants(State.INTAKING));
outtaking.switchTo(idle).when(() -> !wants(State.OUTTAKING) && !wants(State.INTAKING));

// Remember the state, for the log and dashboard.
disabled.onEnter(() -> state = State.DISABLED);
idle.onEnter(() -> state = State.IDLE);
intaking.onEnter(() -> state = State.INTAKING);
outtaking.onEnter(() -> state = State.OUTTAKING);

machine.setInitialState(disabled);
```

- **While a state runs**, the state machine keeps checking that state's transitions. When one becomes true, it cancels the state's command and starts the next state's command.
- **Order matters.** If two transitions from the same state fire in the same loop, the one listed first wins. That's how outtaking beats intaking: from `IDLE`, the outtake line comes first.
- **A transition fires when its condition *becomes* true**, not whenever it is true (WPILib's design doc calls this "rising edge"). A condition that is already true when the state starts doesn't fire until it goes false and then true again. Example: if `SHOOTING` can start while there's already no game piece, `shooting.switchTo(idle).when(() -> !hasPiece())` never fires and the robot stays in `SHOOTING`. Write each state's conditions so they're false when the state starts (today's are: `INTAKING` starts only while intaking is wanted, so `!wants(INTAKING)` starts false), or use `whenComplete()` when the state's command ends on its own.
- **A state's command should run until it's interrupted** (end it with `coroutine.park()`, like `intake.intake()`). If a state's command finishes on its own and no transition has fired, **the state machine exits**, and nothing runs until the robot is next disabled (which starts it again). To move on when a command finishes, add a `whenComplete()` transition: `stowing.switchTo(idle).whenComplete();`.
- **`DISABLED` and `IDLE` run a command that needs no subsystem**, so every subsystem falls back to its own default command (`idle()`).

**Enable and disable.** There's one state machine, made once when the robot code starts, and it runs all the time. It starts in `DISABLED`. Disabling moves any state to `DISABLED`, and enabling moves `DISABLED` to the wanted state (usually `IDLE`), so the robot never comes back from a disable in the middle of an old state.

- If the robot is disabled while a state is using a subsystem (`INTAKING`, `OUTTAKING`), v3 cancels the whole state machine, because a disabled robot can't control the intake. `RobotManager` starts it again in `DISABLED` (`new Trigger(RobotState::isDisabled).ifTrue(machine)` keeps it running while disabled; if it's already running, that does nothing). `state()` reports `DISABLED` whenever the state machine isn't running.
- **Leaving `DISABLED` goes straight to the wanted state**, not through `IDLE`. That matters because of the rising-edge rule above: transitions remember their condition between uses. Say the robot is disabled during the auto's intaking. `IDLE`'s "intaking is wanted" transition last saw `true`, so if the auto ran again and went through `IDLE`, that transition wouldn't fire and the robot would sit in `IDLE`. Conditions out of `DISABLED` include "is enabled", which is false while disabled, so they always start fresh. (Check it on the robot: disable during the auto's intaking, then run the auto again; it should intake.)

## Adding a state

Example: a `DEPLOYED` state that holds the intake out with the rollers off while a button is held (for example, to be ready to intake while driving).

1. **A subsystem command** that does it and runs until interrupted (in `Intake.java`):

   ```java
   /** Holds the pivot out with the rollers stopped. Runs until interrupted. */
   public Command deployed() {
     return run(coroutine -> {
           roller.stop();
           pivot.setTarget(PIVOT_DEPLOYED);
           coroutine.park();
         })
         .named("Intake.Deployed");
   }
   ```

2. **The state**, in `RobotManager.State`:

   ```java
   public enum State {
     IDLE,
     INTAKING,
     OUTTAKING,
     DEPLOYED
   }
   ```

3. **Add it to the state machine**, with its transitions and `onEnter`, in `stateMachine()`:

   ```java
   var deployed = machine.addState(intake.deployed());

   machine.switchFromAny(idle, intaking, outtaking, deployed).to(disabled).when(RobotState::isDisabled);
   disabled.switchTo(deployed).when(() -> RobotState.isEnabled() && wants(State.DEPLOYED));

   idle.switchTo(deployed).when(() -> wants(State.DEPLOYED));
   deployed.switchTo(idle).when(() -> !wants(State.DEPLOYED));

   deployed.onEnter(() -> state = State.DEPLOYED);
   ```

   Every state goes to `DISABLED` when the robot is disabled (add it to the `switchFromAny` line), and `DISABLED` needs a transition straight to it, listed before `disabled.switchTo(idle)`.

   Think through every pair of states. Here, what if intake is wanted while deployed? As written, `DEPLOYED` only goes back to `IDLE`, and `IDLE` then picks the next state, so the pivot starts to stow for a moment. Add direct transitions (`deployed.switchTo(intaking).when(...)`) if the robot should switch straight across.

4. **Ask for it** in teleop:

   ```java
   driver.faceUp().whileTrue(robot.manager.request(State.DEPLOYED));
   ```

5. **Test it** on the robot (hold the button; `RobotManager/Wanted` and the state are in the log), and add the command to the pit test if the pit crew should be able to run it.

**A command that finishes** (like `intake.stow()`, which ends once the pivot is in) needs a `whenComplete()` transition, or the state machine exits when it's done. Think through what happens if the button is still held afterwards: if `IDLE` switches straight back to the state, the robot goes back and forth every loop. A command that holds until interrupted (like `deployed()` above) avoids that.

## A state that uses more than one subsystem

Every state today uses only the intake. A real game needs states that coordinate several subsystems: for example, shooting needs the intake out of the way, the shooter up to speed, and only then the indexer feeding. Here's how to write one. The shooter and indexer are made up for the example.

**The state's command is a short recipe.** It forks one command per subsystem, in order, and waits for whatever the next step depends on:

```java
var shooting =
    machine.addState(
        Command.noRequirements(
                coroutine -> {
                  coroutine.fork(intake.stow());
                  coroutine.fork(shooter.spinUp(SHOT_RPS));
                  coroutine.waitUntil(shooter::atSpeed);
                  coroutine.fork(indexer.feed());
                  coroutine.park();
                })
            .named("RobotManager.Shooting"));
```

- **The recipe itself needs no subsystem** (`Command.noRequirements`). Each forked command takes its own subsystem only while it runs, so the shooter isn't held while the recipe waits on the intake.
- **When the state ends, everything it started stops.** v3 cancels the forked commands with the state's command, and each subsystem goes back to its own `idle()`. No cleanup code needed.
- **Each subsystem's own steps stay in its command.** `intake.intake()` already does "deploy, wait until it's out, then roll in" by itself; the robot state doesn't spell that out. Keep the recipe to what's *between* subsystems.
- **`park()` at the end** keeps the state running until a transition moves on (or use a `whenComplete()` transition if the recipe should end on its own, for example after one shot).
- Add the state's transitions as usual, including the two `DISABLED` lines (see [Adding a state](#adding-a-state)).

**Why not a state machine in each subsystem?** Another way is for every subsystem to run its own always-running state machine, with the robot manager asking each one for a state (`shooter.request(Shooter.State.SPUN_UP)`), the way buttons ask the robot manager today. We don't, because:

- The coordination would be split between the robot state and each subsystem's transitions, and the log would have two levels of "wanted" to line up.
- Every subsystem's state machine would need the same handling as `RobotManager`: starting it again when v3 cancels it on disable, and transitions that start false (the rising-edge rule) in each one.
- The pit test runs subsystem commands directly. With subsystem state machines it would have to ask for subsystem states instead, or it would interrupt them.

**When a subsystem's own steps get complicated** (steps that repeat or jump back, which a coroutine handles badly), that subsystem's command can return a `StateMachine` of its own: a `StateMachine` is just a command, so v3 runs it inside the robot state. Build it fresh each time the state starts, for example `Command.noRequirements(c -> c.await(shooter.shootingMachine())).named("RobotManager.Shooting")`. A state machine object that's reused keeps its transitions' memory between uses (see [Enable and disable](#how-the-state-machine-works)), which can leave it stuck.

**Rules that must hold no matter what the robot asks** (an elevator and arm that must never collide, a climber that must never let go) belong inside the subsystem's commands and components, the way position components refuse unsafe targets. Then no robot state can break them.

## The pit test is different

The pit test (`opmodes/PitTestOpMode.java`) runs subsystem commands directly (`intake.stow()`, `intake.intake()`), one step at a time, while the operator holds both triggers (letting go stops the step; holding again restarts it). That's fine there: nothing asks for robot states during the pit test, so the state machine sits in `IDLE`, which uses no subsystem, and nothing is taken away from it. Between steps (after a step ends or the triggers are let go), the intake's own `idle()` takes over and stows it.

It reads the triggers in `periodic()` and schedules each step itself, instead of binding them with `whileTrue`. That's on purpose. The opmode decides when a step ends (its time, its goal, its timeout) and which step comes next, and two Commands v3 rules get in the way of doing that with bindings: scheduling a command that's already running doesn't restart it (so restarting a step would do nothing), and a command scheduled from inside another command ends when that command ends. Scheduling from the opmode works, and v3 still cancels the step when the opmode ends.

## Logs and dashboard

| Name | What |
|---|---|
| `HOT/RobotManager/State` | the current state, on the dashboard; in the log file as `NT:/HOT/RobotManager/State` |
| `RobotManager/Wanted` | the wanted states, for example `[INTAKING, OUTTAKING]` (log file) |
| `Robot/scheduler` | running commands, including `RobotManager` (the state machine) and the state's command. Missing while enabled until WPILib fixes the alpha-8 protobuf bug (see [Logging](logging.md#known-problems)) |

To see why the robot did something, put `RobotManager/Wanted` (what was asked for) next to `RobotManager/State` (what the manager chose) in AdvantageScope.
