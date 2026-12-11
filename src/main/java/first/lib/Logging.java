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
 * Everything logged goes to the log file. Values sent with {@link #live} also go to NetworkTables
 * under {@code /HOT}, for dashboards.
 */
public final class Logging {
  private Logging() {}

  public static final String BASE_TABLE = "HOT";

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
        BASE_TABLE, new NetworkTablesTelemetryBackend(NetworkTableInstance.getDefault(), ""));
  }

  public static void live(String name, Object value) {
    Telemetry.log(BASE_TABLE + "/" + name, value);
  }

  public static void live(String name, Object[] value) {
    Telemetry.log(BASE_TABLE + "/" + name, value);
  }
}
