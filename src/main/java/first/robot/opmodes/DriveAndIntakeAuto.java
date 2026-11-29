package first.robot.opmodes;

import static org.wpilib.units.Units.Seconds;

import first.robot.Robot;
import first.robot.RobotManager.State;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

/**
 * Example auto: drives forward for two seconds with the intake running, then stops.
 *
 * <p>The auto asks the {@link first.robot.RobotManager} for robot states, the same way teleop's
 * buttons do. Drive commands come from the drivetrain directly. (Path following comes later.)
 */
@Autonomous(name = "Drive and Intake")
public class DriveAndIntakeAuto implements OpMode {
  private final Robot robot;

  public DriveAndIntakeAuto(Robot robot) {
    this.robot = robot;
  }

  @Override
  public void start() {
    Scheduler.getDefault().schedule(routine());
  }

  private Command routine() {
    return Command.noRequirements(
            coroutine -> {
              // Ask for intaking while driving. A forked command stops when the routine ends,
              // which ends the request.
              coroutine.fork(robot.manager.request(State.INTAKING));
              coroutine.await(
                  robot.drivetrain.driveRobotRelative(1.0, 0, 0).withTimeout(Seconds.of(2)));
            })
        .named("Auto.DriveAndIntake");
  }
}
