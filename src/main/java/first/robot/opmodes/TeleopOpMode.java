package first.robot.opmodes;

import first.robot.Robot;
import first.robot.RobotManager;
import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

/**
 * Teleop. The driver drives with the sticks; held buttons run the {@link RobotManager}'s actions.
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
 * <p>For matches. {@link PracticeTeleopOpMode} is the same, plus a warning siren when enabled.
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

    // Actions: each runs while its button is held.
    driver.leftTrigger().whileTrue(robot.manager.intake());
    driver.leftBumper().whileTrue(robot.manager.outtake());
    driver.rightTrigger().whileTrue(robot.manager.spinUp());
  }
}
