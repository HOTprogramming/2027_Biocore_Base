package first.robot.opmodes;

import first.robot.Robot;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.Teleop;

/**
 * Teleop for practice: the same controls as {@link TeleopOpMode}, but when enabled the motors play
 * a warning siren first, and nothing moves until it ends. Never plays with the field system
 * attached, even if picked by mistake.
 */
@Teleop(name = "Practice Teleop")
public class PracticeTeleopOpMode extends TeleopOpMode {
  private final Robot robot;

  public PracticeTeleopOpMode(Robot robot) {
    super(robot);
    this.robot = robot;
  }

  @Override
  public void start() {
    if (!RobotState.isFMSAttached()) {
      Scheduler.getDefault().schedule(robot.manager.startupSong());
    }
  }
}
