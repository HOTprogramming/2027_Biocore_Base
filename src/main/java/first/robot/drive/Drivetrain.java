package first.robot.drive;

import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.MusicTone;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import first.lib.Logging;
import first.lib.subsystems.Kraken;
import first.lib.subsystems.Song;
import first.robot.constants.CompBotTunerConstants;
import first.robot.constants.Constants;
import first.robot.constants.ControllerConstants;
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
 * The swerve drivetrain (CTRE swerve as a v3 {@link Mechanism}). {@link #create()} picks the
 * robot's Tuner X file by {@link Constants#ROBOT}. Each opmode sets its own default command.
 */
public class Drivetrain extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder> implements Mechanism {
  private static final double SIM_LOOP_PERIOD = 0.004;

  private final double maxSpeed;
  private final double maxRotation =
      RotationsPerSecond.of(ControllerConstants.MAX_ROTATION_RPS).in(RadiansPerSecond);

  private final SwerveRequest.FieldCentric fieldCentric;
  private final SwerveRequest.RobotCentric robotCentric =
      new SwerveRequest.RobotCentric().withDriveRequestType(DriveRequestType.OpenLoopVoltage);
  private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
  private final SwerveRequest.Idle idleRequest = new SwerveRequest.Idle();
  private final ToneRequest toneRequest = new ToneRequest();

  private final BaseStatusSignal[] driveCurrents;

  private final BaseStatusSignal[] steerCurrents;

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
            .withDeadband(maxSpeed * ControllerConstants.DEADBAND)
            .withRotationalDeadband(maxRotation * ControllerConstants.DEADBAND)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);
    driveCurrents = new BaseStatusSignal[modules.length];
    steerCurrents = new BaseStatusSignal[modules.length];
    for (int i = 0; i < modules.length; i++) {
      driveCurrents[i] = getModule(i).getDriveMotor().getSupplyCurrent();
      steerCurrents[i] = getModule(i).getSteerMotor().getSupplyCurrent();
    }
    for (int i = 0; i < modules.length; i++) {
      Kraken.ALERTS
          .withAlertable(getModule(i).getDriveMotor())
          .withAlertable(getModule(i).getSteerMotor())
          .withAlertable(getModule(i).getEncoder());
    }
    Kraken.ALERTS.withAlertable(getPigeon2());
    BaseStatusSignal.setUpdateFrequencyForAll(50, driveCurrents);
    BaseStatusSignal.setUpdateFrequencyForAll(50, steerCurrents);
    if (Utils.isSimulation()) {
      startSimThread();
    }
    setDefaultCommand(idle());
  }

  public void update() {
    if (RobotState.isDisabled()) {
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

  @Override
  public Command idle() {
    return runRepeatedly(() -> setControl(idleRequest))
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Drivetrain.Stop");
  }

  /**
   * Plays a song on all eight swerve motors; the wheels don't turn. Highest priority: nothing else
   * (not even the driver's sticks) can drive until the song ends.
   */
  public Command play(Song song) {
    return run(coroutine -> {
          setControl(toneRequest);
          song.play(coroutine, hz -> toneRequest.hz = hz); // ends at 0 hz: neutral
        })
        .withPriority(Command.HIGHEST_PRIORITY)
        .named("Drivetrain.Play");
  }

  /**
   * A swerve request that plays a tone on every drive and steer motor. CTRE's swerve thread applies
   * the drivetrain's request to the motors many times a second, so a tone sent to a motor directly
   * would be replaced right away; sending it as the request keeps it playing. 0 hz is neutral.
   */
  private static final class ToneRequest implements SwerveRequest {
    private final MusicTone tone = new MusicTone(0);
    private final NeutralOut neutral = new NeutralOut();
    private volatile double hz;

    @Override
    public StatusCode apply(
        SwerveDrivetrain.SwerveControlParameters parameters, SwerveModule<?, ?, ?>... modules) {
      ControlRequest request = hz > 0 ? tone.withAudioFrequency(hz) : neutral;
      for (var module : modules) {
        module.getDriveMotor().setControl(request);
        module.getSteerMotor().setControl(request);
      }
      return StatusCode.OK;
    }
  }

  /**
   * Drives from the driver's sticks, relative to the driver (forward is away from the driver).
   * Inputs are -1 to 1: squared for finer control near center, then rate limited.
   */
  public Command driverControl(DoubleSupplier forward, DoubleSupplier left, DoubleSupplier turn) {
    SlewRateLimiter forwardLimiter = new SlewRateLimiter(ControllerConstants.TRANSLATION_SLEW);
    SlewRateLimiter leftLimiter = new SlewRateLimiter(ControllerConstants.TRANSLATION_SLEW);
    SlewRateLimiter turnLimiter = new SlewRateLimiter(ControllerConstants.ROTATION_SLEW);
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

  public Command xLock() {
    return runRepeatedly(() -> setControl(brake)).named("Drivetrain.XLock");
  }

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

  public String canBusName() {
    return getModule(0).getDriveMotor().getNetwork().getName();
  }
}
