package first.robot;

import first.lib.Logging;
import first.robot.mechanisms.Intake;
import java.util.EnumSet;
import java.util.Set;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.StateMachine;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.telemetry.Telemetry;

/**
 * The one place that coordinates more than one subsystem, as a Commands v3 {@link StateMachine}.
 *
 * <ul>
 *   <li>Each robot {@link State} runs one command, which tells each subsystem what to do.
 *   <li>Opmodes ask for a state with {@link #request}: teleop binds it to buttons ({@code
 *       driver.leftTrigger().whileTrue(manager.request(State.INTAKING))}), an auto runs it in its
 *       routine. The state machine's transitions decide what actually happens.
 *   <li>Buttons never run subsystem commands themselves: a subsystem command started outside the
 *       state machine would take the subsystem away from it, and the state machine would end.
 *   <li>One state machine, made once, runs all the time. It's in {@code DISABLED} while the robot
 *       is disabled, and goes to the wanted state (usually {@code IDLE}) when the robot is enabled.
 *   <li>The current state is logged and shown on dashboards ({@code HOT/RobotManager/State}).
 * </ul>
 *
 * <p>To add a state: add it to {@link State}, add it to the state machine with its command, add its
 * transitions (including from {@code DISABLED}), and log it in {@code onEnter}.
 */
public final class RobotManager {
  /** What the robot as a whole is doing. */
  public enum State {
    DISABLED,
    IDLE,
    INTAKING,
    OUTTAKING
  }

  private final Intake intake;
  private final StateMachine machine;

  /** The states opmodes are asking for right now (more than one when buttons overlap). */
  private final Set<State> wanted = EnumSet.noneOf(State.class);

  private State state = State.DISABLED;

  public RobotManager(Intake intake) {
    this.intake = intake;
    machine = stateMachine();

    // Keep the state machine running while disabled (starting it at power-on). If the robot is
    // disabled during a state that uses a subsystem, v3 cancels the whole state machine; this
    // starts it again, in DISABLED. If it's already running, this does nothing.
    new Trigger(RobotState::isDisabled).ifTrue(machine);
  }

  /**
   * Asks for a robot state for as long as this command runs. Bind it to a button with {@code
   * whileTrue}, or run it in an auto.
   */
  public Command request(State wantedState) {
    return Command.noRequirements(
            coroutine -> {
              wanted.add(wantedState);
              coroutine.park();
            })
        .whenExited(() -> wanted.remove(wantedState))
        .named("RobotManager.Request[" + wantedState + "]");
  }

  private StateMachine stateMachine() {
    StateMachine machine = new StateMachine("RobotManager");

    // States, and the command each one runs. DISABLED and IDLE run nothing, so every subsystem
    // falls back to its own default command (intake: rollers stop, pivot comes in).
    var disabled =
        machine.addState(Command.noRequirements(Coroutine::park).named("RobotManager.Disabled"));
    var idle = machine.addState(Command.noRequirements(Coroutine::park).named("RobotManager.Idle"));
    var intaking = machine.addState(intake.intake());
    var outtaking = machine.addState(intake.outtake());

    // Transitions. Each fires when its condition becomes true (not while it stays true), so every
    // state must start with its conditions false; if two fire at once, the first one listed wins.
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

    // Log each state as it's entered.
    disabled.onEnter(() -> state = State.DISABLED);
    idle.onEnter(() -> state = State.IDLE);
    intaking.onEnter(() -> state = State.INTAKING);
    outtaking.onEnter(() -> state = State.OUTTAKING);

    machine.setInitialState(disabled);
    return machine;
  }

  private boolean wants(State s) {
    return wanted.contains(s);
  }

  /** The robot's current state; DISABLED whenever the state machine isn't running. */
  public State state() {
    return Scheduler.getDefault().isRunning(machine) ? state : State.DISABLED;
  }

  /** Logs the state (dashboards and file) and what was asked for (file). Robot calls this. */
  public void log() {
    Logging.live("RobotManager/State", state().name());
    Telemetry.log("RobotManager/Wanted", wanted.toString());
  }
}
