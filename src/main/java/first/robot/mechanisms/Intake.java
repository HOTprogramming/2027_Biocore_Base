package first.robot.mechanisms;

import static first.robot.constants.IntakeConstants.*;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import first.lib.Logging;
import first.lib.subsystems.Kraken;
import first.lib.subsystems.PositionComponent;
import first.lib.subsystems.SimMotor;
import first.lib.subsystems.VelocityComponent;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.epilogue.Logged;

/**
 * The example subsystem: an intake with a pivot (a {@link PositionComponent}) and a roller (a
 * {@link VelocityComponent}, three motors: a leader and two followers). Copy this file and {@code
 * IntakeConstants} to start a new subsystem.
 *
 * <p>Pattern:
 *
 * <ul>
 *   <li>The subsystem is a v3 {@link Mechanism}: other code uses it only through its commands.
 *   <li>Its components own the motors. The subsystem never touches a motor directly.
 *   <li>{@link #update()} reads every component once per loop (Robot calls it before the scheduler
 *       runs).
 *   <li>Every command is named {@code "Intake.<What>"}, so the log shows what ran.
 *   <li>{@link #idle()} is the safe default: rollers stop, pivot comes in.
 *   <li>Everything in the components is logged (Epilogue), under {@code Robot/intake/...}.
 * </ul>
 */
@Logged(strategy = Logged.Strategy.OPT_IN)
public class Intake implements Mechanism {
  @Logged
  private final PositionComponent pivot =
      new PositionComponent(
          new Kraken(
              "Intake/Pivot",
              PIVOT_MOTOR_ID,
              PIVOT_BUS,
              pivotConfig(),
              PIVOT_CANCODER_ID,
              pivotCancoderConfig(Utils.isSimulation()),
              SimMotor.ifSimulation(PIVOT_SIM_INERTIA, PIVOT_SIM_GEARING)),
          Kraken.PositionControl.MOTION_MAGIC_VOLTAGE,
          PIVOT_MIN,
          PIVOT_MAX,
          PIVOT_TOLERANCE,
          PIVOT_CALIBRATED);

  @Logged
  private final VelocityComponent roller =
      new VelocityComponent(
              new Kraken(
                  "Intake/Roller",
                  ROLLER_MOTOR_ID,
                  ROLLER_BUS,
                  rollerConfig(),
                  SimMotor.ifSimulation(ROLLER_SIM_INERTIA, ROLLER_SIM_GEARING)),
              Kraken.VelocityControl.VELOCITY_VOLTAGE,
              ROLLER_MAX_RPS,
              ROLLER_TOLERANCE_RPS)
          // The 2026 robot ran each roller motor's own speed loop at the same target. Here the
          // other two copy the leader. Check the directions on the robot: each follower's
          // Motors/<name>/Velocity must have the same sign as the leader's.
          .follower(
              new Kraken(
                  "Intake/Roller2",
                  ROLLER_2_MOTOR_ID,
                  ROLLER_BUS,
                  rollerConfig(),
                  SimMotor.ifSimulation(ROLLER_SIM_INERTIA, ROLLER_SIM_GEARING)),
              MotorAlignmentValue.Aligned)
          .follower(
              new Kraken(
                  "Intake/Roller3",
                  ROLLER_3_MOTOR_ID,
                  ROLLER_BUS,
                  rollerConfig(),
                  SimMotor.ifSimulation(ROLLER_SIM_INERTIA, ROLLER_SIM_GEARING)),
              MotorAlignmentValue.Opposed);

  public Intake() {
    setDefaultCommand(idle());
  }

  /** Reads the motors. Robot calls this every loop, before the scheduler runs. */
  public void update() {
    pivot.update();
    roller.update();
  }

  /** Supply current of every intake motor (amps), for the energy log. */
  public double supplyAmps() {
    return pivot.supplyAmps() + roller.supplyAmps();
  }

  /** Every motor off. Robot calls this when the robot disables, so enabling starts fresh. */
  public void stop() {
    pivot.stop();
    roller.stop();
  }

  // ---------------------------------------------------------------- commands

  /**
   * Rollers stop and the pivot comes in (stowed), so the intake is safe whenever nothing else is
   * using it. Lowest priority. Runs until interrupted.
   */
  @Override
  public Command idle() {
    return run(coroutine -> {
          roller.stop();
          pivot.setTarget(PIVOT_STOWED);
          coroutine.park();
        })
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Intake.Idle");
  }

  /** Deploys the pivot, then spins the rollers in once it's out. Runs until interrupted. */
  public Command intake() {
    return run(coroutine -> {
          pivot.setTarget(PIVOT_DEPLOYED);
          coroutine.waitUntil(pivot::atTarget);
          roller.setTarget(ROLLER_INTAKE_RPS);
          coroutine.park();
        })
        .named("Intake.Intake");
  }

  /** Deploys the pivot and runs the rollers out. Runs until interrupted. */
  public Command outtake() {
    return run(coroutine -> {
          pivot.setTarget(PIVOT_DEPLOYED);
          roller.setTarget(ROLLER_OUTTAKE_RPS);
          coroutine.park();
        })
        .named("Intake.Outtake");
  }

  /** Stops the rollers and brings the pivot in. Finishes when the pivot is stowed. */
  public Command stow() {
    return run(coroutine -> {
          roller.stop();
          pivot.setTarget(PIVOT_STOWED);
          coroutine.waitUntil(pivot::atTarget);
        })
        .named("Intake.Stow");
  }

  // ---------------------------------------------------------------- status

  public boolean isDeployed() {
    return pivot.isActive() && pivot.getTarget() == PIVOT_DEPLOYED && pivot.atTarget();
  }

  /** True when the pivot is in (stowed). */
  public boolean isStowed() {
    return pivot.isActive() && pivot.getTarget() == PIVOT_STOWED && pivot.atTarget();
  }

  /** True when the rollers are at their target speed. */
  public boolean rollersAtTarget() {
    return roller.atTarget();
  }

  /** Roller speed (rps). */
  public double rollerSpeed() {
    return roller.getState();
  }

  /**
   * Sends the intake's readings to dashboards (and the file) under {@code HOT/<prefix>/...}. Only
   * for the pit test: in matches these stay in the log file only. Call it every loop while wanted.
   */
  public void showLive(String prefix) {
    Logging.live(prefix + "/PivotTarget", pivot.getTarget());
    Logging.live(prefix + "/PivotPosition", pivot.getState());
    Logging.live(prefix + "/PivotAtTarget", pivot.atTarget());
    Logging.live(prefix + "/PivotAmps", pivot.supplyAmps());
    Logging.live(prefix + "/RollerTarget", roller.getTarget());
    Logging.live(prefix + "/RollerVelocity", roller.getState());
    Logging.live(prefix + "/RollerAmps", roller.supplyAmps());
  }
}
