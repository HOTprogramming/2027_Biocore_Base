package first.robot.opmodes;

import static org.wpilib.units.Units.Seconds;

import first.lib.Logging;
import first.robot.Robot;
import first.robot.drive.Drivetrain;
import first.robot.mechanisms.Intake;
import java.util.List;
import java.util.function.Supplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Utility;

/**
 * Pit test: steps through each subsystem's commands, one at a time, from the driver controller.
 * Pick "Pit Test" under Utility on the Driver Station and enable.
 *
 * <ul>
 *   <li>d-pad right / left: next / previous step (runs it)
 *   <li>A / face down: run the current step again
 *   <li>B / face right: stop
 * </ul>
 *
 * <p>Drive steps are slow and short. The current step is shown at {@code HOT/Pit/Step}, and while
 * the pit test runs, the intake and drive readings are on dashboards too ({@code
 * HOT/Pit/Intake/...}, {@code HOT/Pit/Drive/...}) so HOTWire can grade them live. Add a subsystem's
 * steps to {@link #steps} and its {@code showLive} call to {@link #periodic} when you add the
 * subsystem. Between steps, the intake's default command stows it.
 */
@Utility(name = "Pit Test")
public class PitTestOpMode implements OpMode {
  private record Step(String name, Supplier<Command> command) {}

  private final Intake intake;
  private final Drivetrain drive;
  private final List<Step> steps;
  private final Trigger next;
  private final Trigger previous;
  private final Trigger again;
  private final Trigger stop;
  private boolean nextWas;
  private boolean previousWas;
  private boolean againWas;
  private boolean stopWas;

  private int index;
  private Command running;

  public PitTestOpMode(Robot robot) {
    intake = robot.intake;
    drive = robot.drivetrain;
    steps =
        List.of(
            new Step("Intake stow", intake::stow),
            new Step("Intake deploy and roll in", intake::intake),
            new Step("Intake outtake", intake::outtake),
            new Step(
                "Drive forward slowly",
                () -> drive.driveRobotRelative(0.3, 0, 0).withTimeout(Seconds.of(1))),
            new Step(
                "Drive back slowly",
                () -> drive.driveRobotRelative(-0.3, 0, 0).withTimeout(Seconds.of(1))),
            new Step(
                "Turn slowly",
                () -> drive.driveRobotRelative(0, 0, 0.5).withTimeout(Seconds.of(2))));
    next = robot.driver.dpadRight();
    previous = robot.driver.dpadLeft();
    again = robot.driver.faceDown();
    stop = robot.driver.faceRight();
  }

  /** Runs every loop while enabled: reads the buttons and runs the chosen step. */
  @Override
  public void periodic() {
    if (pressed(next.getAsBoolean(), nextWas)) {
      index = running == null ? 0 : Math.min(index + 1, steps.size() - 1);
      run();
    } else if (pressed(previous.getAsBoolean(), previousWas)) {
      index = Math.max(index - 1, 0);
      run();
    } else if (pressed(again.getAsBoolean(), againWas)) {
      run();
    } else if (pressed(stop.getAsBoolean(), stopWas)) {
      cancel();
    }
    nextWas = next.getAsBoolean();
    previousWas = previous.getAsBoolean();
    againWas = again.getAsBoolean();
    stopWas = stop.getAsBoolean();

    Logging.live("Pit/Step", status());

    // Pit test only: the readings also go to dashboards (HOT/Pit/...), so HOTWire can watch and
    // grade them live. In matches they stay in the log file only.
    intake.showLive("Pit/Intake");
    drive.showLive("Pit/Drive");
  }

  /** For example "2/6 Intake deploy and roll in (running)". */
  private String status() {
    if (running == null) {
      return "press d-pad right to start";
    }
    boolean isRunning = Scheduler.getDefault().isRunning(running);
    return (index + 1)
        + "/"
        + steps.size()
        + " "
        + steps.get(index).name()
        + (isRunning ? " (running)" : " (stopped)");
  }

  @Override
  public void end() {
    cancel();
  }

  private void run() {
    cancel();
    running = steps.get(index).command().get();
    Scheduler.getDefault().schedule(running);
  }

  private void cancel() {
    if (running != null) {
      Scheduler.getDefault().cancel(running);
    }
  }

  private static boolean pressed(boolean now, boolean before) {
    return now && !before;
  }
}
