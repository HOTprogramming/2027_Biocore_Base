package first.robot.mechanisms;

import static first.robot.constants.ShooterConstants.*;

import com.ctre.phoenix6.signals.MotorAlignmentValue;
import first.lib.subsystems.Kraken;
import first.lib.subsystems.SimMotor;
import first.lib.subsystems.VelocityComponent;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;

/** The shooter: a two-motor flywheel ({@link VelocityComponent}, a leader and a follower). */
@Logged(strategy = Logged.Strategy.OPT_IN)
public class Shooter implements Mechanism {
  @Logged
  private final VelocityComponent flywheel =
      new VelocityComponent(
              new Kraken(
                  "Shooter/Flywheel",
                  FLYWHEEL_MOTOR_ID,
                  FLYWHEEL_BUS,
                  flywheelConfig(),
                  SimMotor.ifSimulation(FLYWHEEL_SIM_INERTIA, FLYWHEEL_SIM_GEARING)),
              Kraken.VelocityControl.VELOCITY_TORQUE_CURRENT,
              FLYWHEEL_MAX_RPS,
              FLYWHEEL_TOLERANCE_RPS)
          .follower(
              new Kraken(
                  "Shooter/Flywheel2",
                  FLYWHEEL_2_MOTOR_ID,
                  FLYWHEEL_BUS,
                  flywheelConfig(),
                  SimMotor.ifSimulation(FLYWHEEL_SIM_INERTIA, FLYWHEEL_SIM_GEARING)),
              MotorAlignmentValue.Aligned);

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
}
