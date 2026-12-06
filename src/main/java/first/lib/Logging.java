package first.lib;

import com.ctre.phoenix6.SignalLogger;
import java.io.File;
import org.wpilib.backend.DataLogTelemetryBackend;
import org.wpilib.backend.NetworkTablesTelemetryBackend;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.framework.RobotBase;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.Filesystem;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryRegistry;

/**
 * Where logged data goes.
 *
 * <ul>
 *   <li>Everything logged (Epilogue's {@code @Logged} fields and any {@code Telemetry.log} call)
 *       goes to the log file on the robot, which AdvantageScope opens.
 *   <li>Values under {@code HOT/} also go to NetworkTables, for dashboards. Use {@link #live} for
 *       the few values the drive team or pit crew need to see while the robot runs.
 *   <li>The log file also records NetworkTables (so the {@code HOT/} values too), driver station
 *       data, joysticks and console output.
 * </ul>
 */
public final class Logging {
  private Logging() {}

  /** The telemetry path prefix for values that also go to NetworkTables (under /HOT). */
  public static final String LIVE = "HOT";

  /**
   * Starts the log file and routes telemetry. Call once, first thing in the Robot constructor.
   *
   * <p>On the robot, WPILib's log and CTRE's motor log ({@code .hoot}) go to their usual places. In
   * simulation and tests both go to {@code build/logs} instead of a {@code logs} folder in the
   * project (open them in AdvantageScope; {@code gradlew clean} deletes them).
   */
  public static void start() {
    String dir = "";
    if (RobotBase.isSimulation()) {
      File simLogs = new File(Filesystem.getOperatingDirectory(), "build/logs");
      simLogs.mkdirs();
      dir = simLogs.getAbsolutePath();
      SignalLogger.setPath(dir);
    }
    DataLogManager.start(dir);
    DriverStation.startDataLog(DataLogManager.getLog(), true);
    TelemetryRegistry.registerBackend("", new DataLogTelemetryBackend(DataLogManager.getLog(), ""));
    TelemetryRegistry.registerBackend(
        LIVE, new NetworkTablesTelemetryBackend(NetworkTableInstance.getDefault(), ""));
  }

  /** Logs a value to the file and shows it on dashboards under {@code HOT/<name>}. */
  public static void live(String name, String value) {
    Telemetry.log(LIVE + "/" + name, value);
  }

  /** Logs a value to the file and shows it on dashboards under {@code HOT/<name>}. */
  public static void live(String name, double value) {
    Telemetry.log(LIVE + "/" + name, value);
  }

  /** Logs a value to the file and shows it on dashboards under {@code HOT/<name>}. */
  public static void live(String name, boolean value) {
    Telemetry.log(LIVE + "/" + name, value);
  }

  /** Logs a whole number to the file and shows it on dashboards under {@code HOT/<name>}. */
  public static void live(String name, long value) {
    Telemetry.log(LIVE + "/" + name, value);
  }

  /** Logs a list of texts to the file and shows it on dashboards under {@code HOT/<name>}. */
  public static void live(String name, String[] value) {
    Telemetry.log(LIVE + "/" + name, value);
  }
}
