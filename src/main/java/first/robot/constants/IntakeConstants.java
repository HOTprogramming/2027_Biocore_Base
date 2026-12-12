package first.robot.constants;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TorqueCurrentConfigs;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;

/**
 * Everything about the intake that someone might change at a competition. Values are from the 2026
 * Rebuilt intake (its extend motor is the pivot here, and its three roller motors are the roller).
 *
 * <p>Label units on every value. Current limits are set for every control mode, whatever the
 * intended control.
 */
public final class IntakeConstants {
  private IntakeConstants() {}

  // ---------------------------------------------------------------- CAN
  public static final String PIVOT_BUS = Constants.CAN_BUS;
  public static final int PIVOT_MOTOR_ID = 16;
  public static final int PIVOT_CANCODER_ID = 47;

  /** Pivot CANcoder magnet offset (rotations). */
  public static final double PIVOT_CANCODER_OFFSET = -0.046211;

  /**
   * The three roller motors are all on the Systemcore's own CAN port (followers need the same bus).
   */
  public static final String ROLLER_BUS = Constants.SYSTEMCORE_CAN;

  /** Roller leader: runs the speed loop. */
  public static final int ROLLER_MOTOR_ID = 17;

  /**
   * Roller follower that turns the same way as the leader (2026: Clockwise_Positive, like the
   * leader), so it follows {@code Aligned}.
   */
  public static final int ROLLER_2_MOTOR_ID = 12;

  /**
   * Roller follower that turns the other way (2026: CounterClockwise_Positive, opposite to the
   * leader), so it follows {@code Opposed}.
   */
  public static final int ROLLER_3_MOTOR_ID = 20;

  // ---------------------------------------------------------------- pivot positions (rotations)
  /** Smaller is further out. */
  public static final double PIVOT_DEPLOYED = 0.07;

  public static final double PIVOT_STOWED = 0.61;
  public static final double PIVOT_TOLERANCE = 0.01;

  /** Safe pivot range: deployed to stowed. A target outside it is refused. */
  public static final double PIVOT_MIN = PIVOT_DEPLOYED;

  public static final double PIVOT_MAX = PIVOT_STOWED;

  /**
   * False until the pivot positions and safe range have been checked on the robot: every pivot move
   * is refused until then. (These values were checked on the 2026 robot.)
   */
  public static final boolean PIVOT_CALIBRATED = true;

  // ---------------------------------------------------------------- roller speeds (rps)
  public static final double ROLLER_INTAKE_RPS = 60.0;
  public static final double ROLLER_OUTTAKE_RPS = -50.0;

  /** Fastest safe roller speed, either direction. A faster speed is refused. */
  public static final double ROLLER_MAX_RPS = 100.0;

  public static final double ROLLER_TOLERANCE_RPS = 5.0;

  // ---------------------------------------------------------------- simulation
  public static final double PIVOT_SIM_INERTIA = 0.05; // kg m^2
  public static final double PIVOT_SIM_GEARING = 25.0; // rotor rotations per pivot rotation
  public static final double ROLLER_SIM_INERTIA = 0.001; // kg m^2
  public static final double ROLLER_SIM_GEARING = 1.0;

  // ---------------------------------------------------------------- motor configurations
  public static TalonFXConfiguration pivotConfig() {
    return new TalonFXConfiguration()
        .withCurrentLimits(
            new CurrentLimitsConfigs()
                .withStatorCurrentLimit(80) // amps
                .withStatorCurrentLimitEnable(true)
                .withSupplyCurrentLimit(80)
                .withSupplyCurrentLimitEnable(true)
                .withSupplyCurrentLowerLimit(60)
                .withSupplyCurrentLowerTime(1)) // seconds
        .withTorqueCurrent(
            new TorqueCurrentConfigs()
                .withPeakForwardTorqueCurrent(80)
                .withPeakReverseTorqueCurrent(-80))
        .withMotorOutput(
            new MotorOutputConfigs()
                .withInverted(InvertedValue.CounterClockwise_Positive)
                .withNeutralMode(NeutralModeValue.Brake))
        .withSlot0(new Slot0Configs().withKP(100).withKI(0).withKD(0).withKS(1.5).withKV(0))
        .withMotionMagic(
            new MotionMagicConfigs()
                .withMotionMagicCruiseVelocity(16.0) // rps
                .withMotionMagicAcceleration(32.0)) // rps per second
        .withFeedback(
            new FeedbackConfigs()
                .withFeedbackRemoteSensorID(PIVOT_CANCODER_ID)
                .withFeedbackSensorSource(FeedbackSensorSourceValue.RemoteCANcoder)
                .withSensorToMechanismRatio(1));
  }

  public static CANcoderConfiguration pivotCancoderConfig(boolean simulation) {
    return new CANcoderConfiguration()
        .withMagnetSensor(
            new MagnetSensorConfigs()
                .withMagnetOffset(simulation ? 0.0 : PIVOT_CANCODER_OFFSET)
                .withSensorDirection(SensorDirectionValue.CounterClockwise_Positive)
                .withAbsoluteSensorDiscontinuityPoint(1));
  }

  public static TalonFXConfiguration rollerConfig() {
    return new TalonFXConfiguration()
        .withCurrentLimits(
            new CurrentLimitsConfigs()
                .withSupplyCurrentLimit(50) // amps
                .withSupplyCurrentLimitEnable(true)
                .withSupplyCurrentLowerLimit(25)
                .withSupplyCurrentLowerTime(0.4)) // seconds
        .withTorqueCurrent(
            new TorqueCurrentConfigs()
                .withPeakForwardTorqueCurrent(50)
                .withPeakReverseTorqueCurrent(-50))
        .withMotorOutput(
            new MotorOutputConfigs()
                .withInverted(InvertedValue.Clockwise_Positive)
                .withNeutralMode(NeutralModeValue.Coast))
        // Velocity gains (volts per rps); kV 0.12 is about right for a Kraken X60
        .withSlot0(new Slot0Configs().withKP(0.1).withKI(0).withKD(0).withKS(0.1).withKV(0.10));
  }
}
