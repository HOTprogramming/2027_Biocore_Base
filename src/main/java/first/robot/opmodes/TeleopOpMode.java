package first.robot.opmodes;

import first.robot.Robot;
import first.robot.RobotManager;
import first.robot.RobotManager.State;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

/**
 * Teleop. The driver drives with the sticks; held buttons ask the {@link RobotManager} for robot
 * states.
 *
 * <p>Driver controller:
 *
 * <ul>
 *   <li>left stick: drive; right stick X: turn
 *   <li>left trigger (hold): intake
 *   <li>left bumper (hold): outtake
 *   <li>right trigger (hold): spin up the shooter
 *   <li>X / face left (hold): lock the wheels in an X
 *   <li>start: make the current heading "forward"
 * </ul>
 *
 * <p>Everything set up here (default commands, bindings) belongs to this opmode: v3 removes it when
 * the opmode ends, and a new one is built for the next enable.
 */
@Teleop(name = "Teleop")
public class TeleopOpMode implements OpMode {
  public TeleopOpMode(Robot robot) {
    var driver = robot.driver;

    // Driving.
    robot.drivetrain.setDefaultCommand(
        robot.drivetrain.driverControl(
            () -> -driver.getLeftY(), () -> -driver.getLeftX(), () -> -driver.getRightX()));
    driver.faceLeft().whileTrue(robot.drivetrain.xLock());
    driver.start().onTrue(robot.drivetrain.resetHeading());

    // Robot states: held buttons ask the robot manager for them.
    driver.leftTrigger().whileTrue(robot.manager.request(State.INTAKING));
    driver.leftBumper().whileTrue(robot.manager.request(State.OUTTAKING));

    // The robot manager doesn't use the shooter, so the button runs its command directly.
    driver.rightTrigger().whileTrue(robot.shooter.spinUp());
  }
}
