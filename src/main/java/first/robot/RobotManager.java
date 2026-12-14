package first.robot;

import first.lib.subsystems.Song;
import first.robot.drive.Drivetrain;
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
  /** Played when Practice Teleop starts: a siren wail (600 to 1200 hz), 3 seconds. */
  private static final Song STARTUP_SONG = Song.siren(600, 1200, 0.5, 9);

  private final Drivetrain drivetrain;
  private final Intake intake;
  private final Shooter shooter;

  public RobotManager(Drivetrain drivetrain, Intake intake, Shooter shooter) {
    this.drivetrain = drivetrain;
    this.intake = intake;
    this.shooter = shooter;
  }

  /**
   * Plays the startup song through the drivetrain, intake and shooter motors. Nothing moves until
   * it ends. Its commands have the highest priority: buttons pressed during the song do nothing
   * (press again after).
   */
  public Command startupSong() {
    return Command.noRequirements(
            coroutine -> {
              coroutine.awaitAll(
                  drivetrain.play(STARTUP_SONG),
                  intake.play(STARTUP_SONG),
                  shooter.play(STARTUP_SONG));
            })
        .named("Robot.StartupSong");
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
