package first.robot.mechanisms;

import static first.robot.constants.ShooterConstants.*;

import com.ctre.phoenix6.signals.MotorAlignmentValue;
import first.lib.Logging;
import first.lib.subsystems.Kraken;
import first.lib.subsystems.SimMotor;
import first.lib.subsystems.Song;
import first.lib.subsystems.VelocityComponent;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;

/** The shooter: a three-motor flywheel ({@link VelocityComponent}, a leader and two followers). */
@Logged(strategy = Logged.Strategy.OPT_IN)
public class Shooter implements Mechanism {
  private final Kraken[] motors = {
    flywheelMotor("Shooter/Flywheel", FLYWHEEL_MOTOR_ID),
    flywheelMotor("Shooter/Flywheel2", FLYWHEEL_2_MOTOR_ID),
    flywheelMotor("Shooter/Flywheel3", FLYWHEEL_3_MOTOR_ID)
  };

  @Logged
  private final VelocityComponent flywheel =
      new VelocityComponent(
              motors[0],
              Kraken.VelocityControl.VELOCITY_TORQUE_CURRENT,
              FLYWHEEL_MAX_RPS,
              FLYWHEEL_TOLERANCE_RPS)
          .follower(motors[1], MotorAlignmentValue.Aligned)
          .follower(motors[2], MotorAlignmentValue.Aligned);

  private static Kraken flywheelMotor(String name, int id) {
    return new Kraken(
        name,
        id,
        FLYWHEEL_BUS,
        flywheelConfig(),
        SimMotor.ifSimulation(FLYWHEEL_SIM_INERTIA, FLYWHEEL_SIM_GEARING));
  }

  public Shooter() {
    setDefaultCommand(idle());
  }

  public void update() {
    flywheel.update();
  }

  public double supplyAmps() {
    return flywheel.supplyAmps();
  }

  public void stop() {
    flywheel.stop();
  }

  @Override
  public Command idle() {
    return run(coroutine -> {
          flywheel.stop();
          coroutine.park();
        })
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Shooter.Idle");
  }

  /**
   * Plays a song on the flywheel motors; the flywheel doesn't turn. Highest priority: nothing else
   * can use the shooter until the song ends.
   */
  public Command play(Song song) {
    return run(coroutine -> song.play(coroutine, flywheel::tone))
        .withPriority(Command.HIGHEST_PRIORITY)
        .named("Shooter.Play");
  }

  public Command spinUp() {
    return run(coroutine -> {
          flywheel.setTarget(FLYWHEEL_SHOOT_RPS);
          coroutine.park();
        })
        .named("Shooter.SpinUp");
  }

  public boolean atSpeed() {
    return flywheel.isActive() && flywheel.atTarget();
  }

  public double flywheelSpeed() {
    return flywheel.getState();
  }

  /**
   * Sends readings to dashboards under {@code HOT/<prefix>/...} (pit test only), with each motor's
   * own speed and current, so a motor that doesn't push shows even when the others reach speed.
   */
  public void showLive(String prefix) {
    Logging.live(prefix + "/FlywheelTarget", flywheel.getTarget());
    Logging.live(prefix + "/FlywheelVelocity", flywheel.getState());
    Logging.live(prefix + "/FlywheelAmps", flywheel.supplyAmps());
    for (int i = 0; i < motors.length; i++) {
      Logging.live(prefix + "/Motor" + (i + 1) + "Velocity", motors[i].velocity);
      Logging.live(prefix + "/Motor" + (i + 1) + "Amps", motors[i].supplyAmps);
    }
  }
}
