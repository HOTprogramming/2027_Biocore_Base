package first.robot.opmodes;

import first.lib.Logging;
import first.robot.Robot;
import first.robot.drive.Drivetrain;
import first.robot.mechanisms.Intake;
import first.robot.mechanisms.Shooter;
import java.util.List;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;
import org.wpilib.system.Timer;

/**
 * Pit test: runs every subsystem's steps in order while the operator holds a dead-man. Pick "Pit
 * Test" under Utility on the Driver Station and enable.
 *
 * <ul>
 *   <li><b>Hold both triggers</b> (driver left + right): the steps run one after the other, each
 *       ending by itself.
 *   <li><b>Let go:</b> the current step stops (motors stop) and the test pauses. Hold both triggers
 *       again to <b>restart that step</b> from the beginning.
 *   <li>A step runs for at least its time, until it reaches its goal (pivot out, rollers at speed,
 *       ...). If it doesn't get there before its timeout, it ends as "timed out" and the test goes
 *       on, so one broken mechanism can't hang the whole test.
 *   <li>After the last step the test is "finished". Disabling partway is "aborted". Enable again to
 *       start over at step 1.
 * </ul>
 *
 * <p>For HOTWire's Pit Test tab (it only reads these), under {@code HOT/Pit/}: {@code Steps} (every
 * step: "1/7 Intake stow", ...), {@code Step} (the current one, same text), {@code StepIndex}
 * (1-based, 0 before the first step), {@code StepCount}, {@code State} ({@link #IDLE}, {@link
 * #RUNNING}, {@link #PAUSED}, {@link #STEP_DONE}, {@link #TIMED_OUT}, {@link #FINISHED}, {@link
 * #ABORTED}) and {@code Held} (the dead-man). HOTWire's checks find each step by its "k/N" prefix,
 * so if you add or reorder steps, renumber {@code start_step} in HOTWire's checks file.
 *
 * <p>While the pit test runs, the intake, drive and shooter readings are on dashboards too ({@code
 * HOT/Pit/Intake/...}, {@code HOT/Pit/Drive/...}, {@code HOT/Pit/Shooter/...}) so HOTWire can grade
 * them live. Add a subsystem's steps to {@link #steps} and its {@code showLive} call to {@link
 * #periodic} when you add the subsystem. Between steps, the intake's default command stows it.
 */
@Utility(name = "Pit Test")
public class PitTestOpMode implements OpMode {
  public static final String IDLE = "idle";
  public static final String RUNNING = "running";
  public static final String PAUSED = "paused";
  public static final String STEP_DONE = "step done";
  public static final String TIMED_OUT = "timed out";
  public static final String FINISHED = "finished";
  public static final String ABORTED = "aborted";

  /**
   * One pit test step.
   *
   * @param name what it does, shown to the pit crew
   * @param command makes the step's command (a new one for every try)
   * @param seconds the step runs at least this long (HOTWire's check window must fit in it)
   * @param reached the step's goal: it ends once this is true and {@code seconds} have passed
   * @param timeout seconds: not reached by then means "timed out"
   */
  private record Step(
      String name,
      Supplier<Command> command,
      double seconds,
      BooleanSupplier reached,
      double timeout) {}

  /** Set once the first pit test opmode has published its state since the robot code started. */
  private static boolean statePublished;

  private final Intake intake;
  private final Drivetrain drive;
  private final Shooter shooter;
  private final List<Step> steps;
  private final String[] names;
  private final Trigger leftTrigger;
  private final Trigger rightTrigger;

  private String state = IDLE;
  private int index; // the current step (0-based)
  private double stepStart;
  private Command running;

  public PitTestOpMode(Robot robot) {
    intake = robot.intake;
    drive = robot.drivetrain;
    shooter = robot.shooter;
    steps =
        List.of(
            new Step("Intake stow", intake::stow, 2.0, intake::isStowed, 4.0),
            new Step(
                "Intake deploy and roll in",
                intake::intake,
                4.0,
                () -> intake.isDeployed() && intake.rollersAtTarget(),
                6.0),
            new Step(
                "Intake outtake",
                intake::outtake,
                3.0,
                () -> intake.isDeployed() && intake.rollersAtTarget(),
                5.0),
            new Step(
                "Drive forward slowly",
                () -> drive.driveRobotRelative(0.3, 0, 0),
                1.0,
                () -> true,
                2.0),
            new Step(
                "Drive back slowly",
                () -> drive.driveRobotRelative(-0.3, 0, 0),
                1.0,
                () -> true,
                2.0),
            new Step(
                "Turn slowly", () -> drive.driveRobotRelative(0, 0, 0.5), 2.0, () -> true, 3.0),
            new Step("Shooter spin up", shooter::spinUp, 3.0, shooter::atSpeed, 5.0));
    names = new String[steps.size()];
    for (int i = 0; i < steps.size(); i++) {
      names[i] = label(i);
    }
    leftTrigger = robot.driver.leftTrigger(0.5);
    rightTrigger = robot.driver.rightTrigger(0.5);
    // A new opmode object is made after every run. Keep the last run's "finished" or "aborted" on
    // dashboards until this one is enabled, so HOTWire sees how that run ended.
    if (!statePublished) {
      publish(false);
      statePublished = true;
    }
  }

  @Override
  public void start() {
    state = IDLE;
    index = 0;
  }

  /** Runs every loop while enabled. */
  @Override
  public void periodic() {
    boolean held = leftTrigger.getAsBoolean() && rightTrigger.getAsBoolean();
    double now = Timer.getTimestamp();

    // A step that ended was shown for one loop: go on to the next one.
    if (state.equals(STEP_DONE) || state.equals(TIMED_OUT)) {
      if (index + 1 >= steps.size()) {
        state = FINISHED;
      } else {
        index++;
        state = PAUSED;
      }
    }

    if (state.equals(FINISHED)) {
      // Done: nothing runs until the robot is disabled and enabled again.
    } else if (!held) {
      if (state.equals(RUNNING)) {
        cancel();
        state = PAUSED; // holding again restarts this step
      }
    } else if (state.equals(IDLE) || state.equals(PAUSED)) {
      startStep(now);
    } else if (state.equals(RUNNING)) {
      Step step = steps.get(index);
      double elapsed = now - stepStart;
      if (elapsed >= step.seconds() && step.reached().getAsBoolean()) {
        cancel();
        state = STEP_DONE;
      } else if (elapsed >= step.timeout()) {
        cancel();
        state = TIMED_OUT;
      }
    }

    publish(held);

    // Pit test only: the readings also go to dashboards (HOT/Pit/...), so HOTWire can watch and
    // grade them live. In matches they stay in the log file only.
    intake.showLive("Pit/Intake");
    drive.showLive("Pit/Drive");
    shooter.showLive("Pit/Shooter");
  }

  /** Disabled (or another opmode picked) while enabled. */
  @Override
  public void end() {
    cancel();
    if (!state.equals(IDLE) && !state.equals(FINISHED)) {
      state = ABORTED;
    }
    publish(false);
  }

  private void startStep(double now) {
    cancel();
    running = steps.get(index).command().get();
    Scheduler.getDefault().schedule(running);
    stepStart = now;
    state = RUNNING;
  }

  private void cancel() {
    if (running != null) {
      Scheduler.getDefault().cancel(running);
      running = null;
    }
  }

  /** For example "2/6 Intake deploy and roll in". */
  private String label(int i) {
    return (i + 1) + "/" + steps.size() + " " + steps.get(i).name();
  }

  private void publish(boolean held) {
    boolean inStep = !state.equals(IDLE);
    Logging.live("Pit/Steps", names);
    Logging.live("Pit/StepCount", steps.size());
    Logging.live("Pit/StepIndex", inStep ? index + 1 : 0);
    Logging.live("Pit/Step", inStep ? label(index) : "");
    Logging.live("Pit/State", state);
    Logging.live("Pit/Held", held);
  }
}
