package first.robot.drive;

import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import first.lib.Logging;
import first.robot.constants.CompBotTunerConstants;
import first.robot.constants.Constants;
import first.robot.constants.DriverConstants;
import first.robot.util.Field;
import java.util.function.DoubleSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;

/**
 * The swerve drivetrain: CTRE swerve as a Commands v3 {@link Mechanism}. Other code drives the
 * robot only through the commands here.
 *
 * <p>Each robot has its own Tuner X file in {@code constants/} ({@code CompBotTunerConstants},
 * ...). {@link #create()} picks the one for {@link Constants#ROBOT}.
 *
 * <p>Its default command stops the drivetrain. Each opmode sets its own default (teleop: the
 * driver's sticks), which v3 puts back when the opmode ends.
 */
public class Drivetrain extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder> implements Mechanism {
  private static final double SIM_LOOP_PERIOD = 0.004; // seconds

  private final double maxSpeed; // meters per second at 12 volts, from the Tuner X file
  private final double maxRotation =
      RotationsPerSecond.of(DriverConstants.MAX_ROTATION_RPS).in(RadiansPerSecond);

  private final SwerveRequest.FieldCentric fieldCentric;
  private final SwerveRequest.RobotCentric robotCentric =
      new SwerveRequest.RobotCentric().withDriveRequestType(DriveRequestType.OpenLoopVoltage);
  private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
  private final SwerveRequest.Idle idleRequest = new SwerveRequest.Idle();

  /** Supply current of each module's drive and steer motors, for brownout analysis. */
  private final BaseStatusSignal[] driveCurrents;

  private final BaseStatusSignal[] steerCurrents;

  /** All drive and steer supply current from the last {@link #update()} (amps). */
  private double supplyAmps;

  private double driveAmps;
  private double steerAmps;

  private Notifier simNotifier;
  private double lastSimTime;

  /**
   * Makes the drivetrain for the robot this code is deployed to ({@link Constants#ROBOT}), from
   * that robot's Tuner X file. Only the chosen robot's file is loaded.
   *
   * <p>To add a robot: generate its file in Tuner X, save it in {@code constants/} as {@code
   * <Robot>TunerConstants.java}, fix its package and class name, delete its {@code
   * createDrivetrain()} method, and add a case here. The field names stay as Tuner X made them.
   */
  public static Drivetrain create() {
    return switch (Constants.ROBOT) {
      case COMPBOT ->
          new Drivetrain(
              CompBotTunerConstants.DrivetrainConstants,
              CompBotTunerConstants.FrontLeft,
              CompBotTunerConstants.FrontRight,
              CompBotTunerConstants.BackLeft,
              CompBotTunerConstants.BackRight);
      default ->
          throw new IllegalStateException(
              "No Tuner X drivetrain file for " + Constants.ROBOT + ": see Drivetrain.create()");
    };
  }

  public Drivetrain(
      SwerveDrivetrainConstants drivetrainConstants, SwerveModuleConstants<?, ?, ?>... modules) {
    super(TalonFX::new, TalonFX::new, CANcoder::new, drivetrainConstants, modules);
    maxSpeed = modules[0].SpeedAt12Volts;
    fieldCentric =
        new SwerveRequest.FieldCentric()
            .withDeadband(maxSpeed * DriverConstants.DEADBAND)
            .withRotationalDeadband(maxRotation * DriverConstants.DEADBAND)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    driveCurrents = new BaseStatusSignal[modules.length];
    steerCurrents = new BaseStatusSignal[modules.length];
    for (int i = 0; i < modules.length; i++) {
      driveCurrents[i] = getModule(i).getDriveMotor().getSupplyCurrent();
      steerCurrents[i] = getModule(i).getSteerMotor().getSupplyCurrent();
    }
    BaseStatusSignal.setUpdateFrequencyForAll(50, driveCurrents);
    BaseStatusSignal.setUpdateFrequencyForAll(50, steerCurrents);
    if (Utils.isSimulation()) {
      startSimThread();
    }
    setDefaultCommand(idle());
  }

  /** Called every loop by Robot, before the scheduler runs. */
  public void update() {
    if (RobotState.isDisabled()) {
      // Driver-relative "forward" points away from our alliance wall.
      setOperatorForwardDirection(Field.driverForward());
    }
    var state = getState();
    Telemetry.log("Drive/Pose", state.Pose, Pose2d.struct);
    Telemetry.log("Drive/Velocity", state.Velocity, ChassisVelocities.struct);
    Telemetry.log("Drive/ModuleVelocities", state.ModuleVelocities, SwerveModuleVelocity.struct);
    Telemetry.log("Drive/ModuleTargets", state.ModuleTargets, SwerveModuleVelocity.struct);
    Telemetry.log("Drive/OdometryPeriod", state.OdometryPeriod);
    Telemetry.log("Drive/FailedDaqs", state.FailedDaqs);

    BaseStatusSignal.refreshAll(driveCurrents);
    BaseStatusSignal.refreshAll(steerCurrents);
    driveAmps = total(driveCurrents);
    steerAmps = total(steerCurrents);
    Telemetry.log("Drive/DriveCurrent", driveAmps);
    Telemetry.log("Drive/SteerCurrent", steerAmps);
    supplyAmps = driveAmps + steerAmps;
    Telemetry.log("Drive/TotalCurrent", supplyAmps);
  }

  /** All drive and steer supply current (amps), for the energy log. */
  public double supplyAmps() {
    return supplyAmps;
  }

  /**
   * Sends the drivetrain's readings to dashboards (and the file) under {@code HOT/<prefix>/...}.
   * Only for the pit test: in matches these stay in the log file only. Call it every loop while
   * wanted.
   */
  public void showLive(String prefix) {
    var velocity = getState().Velocity;
    Logging.live(prefix + "/Speed", Math.hypot(velocity.vx, velocity.vy));
    Logging.live(prefix + "/TurnRate", velocity.omega);
    Logging.live(prefix + "/DriveAmps", driveAmps);
    Logging.live(prefix + "/SteerAmps", steerAmps);
    Logging.live(prefix + "/TotalAmps", supplyAmps);
  }

  public Pose2d pose() {
    return getState().Pose;
  }

  /** Stops driving (lowest priority, so any other drive command takes over). */
  @Override
  public Command idle() {
    return runRepeatedly(() -> setControl(idleRequest))
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Drivetrain.Stop");
  }

  /**
   * Drives from the driver's sticks, relative to the driver (forward is away from the driver).
   * Inputs are -1 to 1: squared for finer control near center, then rate limited.
   */
  public Command driverControl(DoubleSupplier forward, DoubleSupplier left, DoubleSupplier turn) {
    SlewRateLimiter forwardLimiter = new SlewRateLimiter(DriverConstants.TRANSLATION_SLEW);
    SlewRateLimiter leftLimiter = new SlewRateLimiter(DriverConstants.TRANSLATION_SLEW);
    SlewRateLimiter turnLimiter = new SlewRateLimiter(DriverConstants.ROTATION_SLEW);
    return runRepeatedly(
            () ->
                setControl(
                    fieldCentric
                        .withVelocityX(forwardLimiter.calculate(square(forward)) * maxSpeed)
                        .withVelocityY(leftLimiter.calculate(square(left)) * maxSpeed)
                        .withRotationalRate(turnLimiter.calculate(square(turn)) * maxRotation)))
        .withPriority(Command.LOWEST_PRIORITY + 1)
        .named("Drivetrain.DriverControl");
  }

  /**
   * Drives relative to the robot at fixed speeds until interrupted.
   *
   * @param forward meters per second
   * @param left meters per second
   * @param turn radians per second, counterclockwise positive
   */
  public Command driveRobotRelative(double forward, double left, double turn) {
    return runRepeatedly(
            () ->
                setControl(
                    robotCentric
                        .withVelocityX(forward)
                        .withVelocityY(left)
                        .withRotationalRate(turn)))
        .named("Drivetrain.RobotRelative");
  }

  /** Points the wheels in an X so the robot is hard to push, until interrupted. */
  public Command xLock() {
    return runRepeatedly(() -> setControl(brake)).named("Drivetrain.XLock");
  }

  /** Makes the robot's current heading "forward" for driver-relative driving. */
  public Command resetHeading() {
    return run(coroutine -> seedFieldCentric()).named("Drivetrain.ResetHeading");
  }

  private static double total(BaseStatusSignal[] signals) {
    double sum = 0;
    for (var signal : signals) {
      sum += signal.getValueAsDouble();
    }
    return sum;
  }

  private static double square(DoubleSupplier input) {
    double value = input.getAsDouble();
    return value * Math.abs(value);
  }

  private void startSimThread() {
    lastSimTime = Utils.getCurrentTimeSeconds();
    simNotifier =
        new Notifier(
            () -> {
              double now = Utils.getCurrentTimeSeconds();
              double dt = now - lastSimTime;
              lastSimTime = now;
              updateSimState(dt, RobotController.getBatteryVoltage());
            });
    simNotifier.startPeriodic(SIM_LOOP_PERIOD);
  }
}
