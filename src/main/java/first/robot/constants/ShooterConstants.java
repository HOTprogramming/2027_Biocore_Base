package first.robot.constants;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TorqueCurrentConfigs;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

/**
 * Shooter settings. Values are from the 2026 Rebuilt shooter (its three flywheel motors; the hood
 * isn't here yet).
 */
public final class ShooterConstants {
  private ShooterConstants() {}

  // ---------------------------------------------------------------- CAN
  public static final String FLYWHEEL_BUS = Constants.CAN_BUS;

  /** Flywheel leader (2026: left bottom). */
  public static final int FLYWHEEL_MOTOR_ID = 10;

  /** Follower (2026: right top). Same invert as the leader in 2026: Aligned. */
  public static final int FLYWHEEL_2_MOTOR_ID = 11;

  /**
   * Follower (2026: left top), Aligned. It had an active RotorFault1 and never enabled
   * (2026-12-11), so it follows, not leads: if it fails again, the other two still run and CTRE's
   * alerts show it.
   */
  public static final int FLYWHEEL_3_MOTOR_ID = 9;

  // ---------------------------------------------------------------- speeds (rps)
  public static final double FLYWHEEL_SHOOT_RPS = 48.0;

  /** Fastest safe flywheel speed, either direction. A faster speed is refused. */
  public static final double FLYWHEEL_MAX_RPS = 100.0;

  public static final double FLYWHEEL_TOLERANCE_RPS = 2.0;

  // ---------------------------------------------------------------- simulation
  public static final double FLYWHEEL_SIM_INERTIA = 0.005; // kg m^2
  public static final double FLYWHEEL_SIM_GEARING = 1.0;

  // ---------------------------------------------------------------- motor configuration
  public static TalonFXConfiguration flywheelConfig() {
    return new TalonFXConfiguration()
        .withCurrentLimits(
            new CurrentLimitsConfigs()
                .withSupplyCurrentLimit(60) // amps
                .withSupplyCurrentLimitEnable(true)
                .withSupplyCurrentLowerLimit(30)
                .withSupplyCurrentLowerTime(0.1)) // seconds
        .withTorqueCurrent(
            new TorqueCurrentConfigs()
                .withPeakForwardTorqueCurrent(60)
                .withPeakReverseTorqueCurrent(-60))
        .withMotorOutput(
            new MotorOutputConfigs()
                .withInverted(InvertedValue.CounterClockwise_Positive)
                .withNeutralMode(NeutralModeValue.Coast))
        // 2026's torque-current gains (amps per rps), slot 1 there, slot 0 here
        .withSlot0(new Slot0Configs().withKP(8.0).withKI(0).withKD(0).withKS(5.5).withKV(0.05));
  }
}
