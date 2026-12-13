package first.robot;

import first.robot.mechanisms.Intake;
import first.robot.mechanisms.Shooter;
import org.wpilib.command3.Command;

/**
 * The robot's actions: the commands teleop and autos use, in one place.
 *
 * <ul>
 *   <li>Each action is a command. Teleop binds it to a button ({@code
 *       driver.leftTrigger().whileTrue(robot.manager.intake())}); an auto runs it in its routine.
 *   <li>An action that uses one subsystem returns its command. An action that uses several is a
 *       short recipe: fork each subsystem's command, wait for what the next step needs.
 *   <li>Two actions that need the same subsystem don't run together: the one started last takes it,
 *       and the other ends. When nothing uses a subsystem, its {@code idle()} runs.
 * </ul>
 */
public final class RobotManager {
  private final Intake intake;
  private final Shooter shooter;

  public RobotManager(Intake intake, Shooter shooter) {
    this.intake = intake;
    this.shooter = shooter;
  }

  /** Deploys the intake and runs the rollers in. Runs until interrupted. */
  public Command intake() {
    return intake.intake();
  }

  /** Deploys the intake and runs the rollers out. Runs until interrupted. */
  public Command outtake() {
    return intake.outtake();
  }

  /** Spins the shooter up to speed and holds it there. Runs until interrupted. */
  public Command spinUp() {
    return shooter.spinUp();
  }
}
