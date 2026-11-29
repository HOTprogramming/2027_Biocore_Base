package first.robot;

import first.lib.EnergyMeter;
import first.lib.Logging;
import first.robot.constants.DriverConstants;
import first.robot.drive.Drivetrain;
import first.robot.mechanisms.Intake;
import first.robot.vision.Vision;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;

/**
 * The robot: holds the subsystems, the robot manager and the controllers, and runs one loop. The
 * opmodes (in {@code first.robot.opmodes}) are picked on the Driver Station and decide what the
 * robot does in each mode.
 *
 * <p>Every loop, in this order:
 *
 * <ol>
 *   <li>read the sensors (each subsystem's {@code update()}) and add vision to the pose estimate;
 *   <li>run the scheduler: buttons, the robot manager and every command;
 *   <li>log.
 * </ol>
 */
@Logged(strategy = Logged.Strategy.OPT_IN)
public class Robot extends OpModeRobot {
  public final CommandGamepad driver = new CommandGamepad(DriverConstants.DRIVER_CONTROLLER_PORT);
  public final CommandGamepad operator =
      new CommandGamepad(DriverConstants.OPERATOR_CONTROLLER_PORT);

  public final Drivetrain drivetrain;
  public final Vision vision;
  @Logged public final Intake intake;
  public final RobotManager manager;

  // Battery used by each part (log file: Energy/...).
  private final EnergyMeter driveEnergy = new EnergyMeter("Drive");
  private final EnergyMeter intakeEnergy = new EnergyMeter("Intake");
  private final EnergyMeter totalEnergy = new EnergyMeter("Total");

  // A field, so Epilogue logs which commands are running.
  @Logged private final Scheduler scheduler = Scheduler.getDefault();

  public Robot() {
    Logging.start();
    // Which code is running (BuildConstants is made by gversion on every build).
    Logging.live(
        "Build/Version",
        BuildConstants.GIT_BRANCH
            + " "
            + BuildConstants.GIT_SHA
            + (BuildConstants.DIRTY == 0 ? "" : " (uncommitted changes)")
            + ", built "
            + BuildConstants.BUILD_DATE);
    DriverStationBackend.silenceJoystickConnectionAlert(true);

    drivetrain = Drivetrain.create();
    vision = new Vision(drivetrain);
    intake = new Intake();
    manager = new RobotManager(intake);
  }

  @Override
  public void robotPeriodic() {
    long start = RobotController.getMonotonicTime();

    // 1. Sensors.
    drivetrain.update();
    vision.update();
    intake.update();
    long afterSensors = RobotController.getMonotonicTime();

    // 2. Buttons, the robot manager and commands.
    scheduler.run();
    long afterScheduler = RobotController.getMonotonicTime();

    // 3. Log.
    manager.log();
    Logging.live("Robot/OpMode", RobotState.getOpMode());
    Logging.live("Robot/MatchTime", MatchState.getMatchTime());
    Logging.live("Robot/BatteryVolts", RobotController.getBatteryVoltage());
    driveEnergy.update(drivetrain.supplyAmps());
    intakeEnergy.update(intake.supplyAmps());
    totalEnergy.update(drivetrain.supplyAmps() + intake.supplyAmps());
    Epilogue.update(this);
    long end = RobotController.getMonotonicTime();

    logLoopTimes(afterSensors - start, afterScheduler - afterSensors, end - afterScheduler);
  }

  /**
   * Logs how long each step of {@link #robotPeriodic} took, in milliseconds (log file only), and
   * warns on the Driver Station when the steps together take longer than one loop. WPILib's own
   * overrun warning shows only the total for {@code robotPeriodic()}; this shows which step it was.
   * Times are in nanoseconds.
   */
  private void logLoopTimes(long sensors, long scheduler, long logging) {
    Telemetry.log("Robot/LoopMs/Sensors", sensors / 1e6);
    Telemetry.log("Robot/LoopMs/Scheduler", scheduler / 1e6);
    Telemetry.log("Robot/LoopMs/Logging", logging / 1e6);

    if (sensors + scheduler + logging > getPeriod() * 1e9) {
      DriverStationErrors.reportWarning(
          String.format(
              "robotPeriodic() steps: sensors %.1f ms, scheduler %.1f ms, logging %.1f ms",
              sensors / 1e6, scheduler / 1e6, logging / 1e6),
          false);
    }
  }

  /** Every motor off on disable, so nothing starts again on its own when the robot is enabled. */
  @Override
  public void disabledInit() {
    intake.stop();
  }
}
