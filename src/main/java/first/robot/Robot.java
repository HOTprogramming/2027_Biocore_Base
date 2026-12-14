package first.robot;

import first.lib.CanBusStatus;
import first.lib.EnergyMeter;
import first.lib.Logging;
import first.lib.subsystems.Kraken;
import first.robot.constants.Constants;
import first.robot.constants.ControllerConstants;
import first.robot.drive.Drivetrain;
import first.robot.mechanisms.Intake;
import first.robot.mechanisms.Shooter;
import first.robot.vision.Vision;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.system.RobotController;

/**
 * The robot: subsystems, robot manager and controllers. Each loop reads the sensors, runs the
 * scheduler, then logs. Opmodes (in {@code first.robot.opmodes}) decide what it does.
 */
@Logged(strategy = Logged.Strategy.OPT_IN)
public class Robot extends OpModeRobot {
  public final CommandGamepad driver =
      new CommandGamepad(ControllerConstants.DRIVER_CONTROLLER_PORT);
  public final CommandGamepad operator =
      new CommandGamepad(ControllerConstants.OPERATOR_CONTROLLER_PORT);

  public final Drivetrain drivetrain;
  public final Vision vision;
  @Logged public final Intake intake;
  @Logged public final Shooter shooter;
  public final RobotManager manager;

  private final EnergyMeter driveEnergy = new EnergyMeter("Drive");
  private final EnergyMeter intakeEnergy = new EnergyMeter("Intake");
  private final EnergyMeter shooterEnergy = new EnergyMeter("Shooter");
  private final EnergyMeter totalEnergy = new EnergyMeter("Total");
  private final CanBusStatus canBuses;

  @Logged private final Scheduler scheduler = Scheduler.getDefault();

  public Robot() {
    Logging.start();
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
    shooter = new Shooter();
    manager = new RobotManager(drivetrain, intake, shooter);
    canBuses = new CanBusStatus(Constants.CAN_BUS, drivetrain.canBusName());
  }

  @Override
  public void robotPeriodic() {
    drivetrain.update();
    vision.update();
    intake.update();
    shooter.update();

    scheduler.run();

    Logging.live("Robot/OpMode", RobotState.getOpMode());
    Logging.live("Robot/MatchTime", MatchState.getMatchTime());
    Logging.live("Robot/BatteryVolts", RobotController.getBatteryVoltage());
    driveEnergy.update(drivetrain.supplyAmps());
    intakeEnergy.update(intake.supplyAmps());
    shooterEnergy.update(shooter.supplyAmps());
    totalEnergy.update(drivetrain.supplyAmps() + intake.supplyAmps() + shooter.supplyAmps());
    Kraken.ALERTS.report();
    canBuses.update();
    Epilogue.update(this);
  }

  @Override
  public void disabledInit() {
    intake.stop();
    shooter.stop();
  }
}
