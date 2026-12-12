package first.lib;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.CANBusStatusStruct;
import java.util.Arrays;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

/**
 * Health of each CANivore (CTRE's {@code CANBus.getStatus()}), read twice a second. The full status
 * goes to the log file as {@code CAN/<bus>}; use, error counts and state go live under {@code
 * HOT/CAN/<bus>/} for HOTWire. Not for the Systemcore's own CAN ports: CTRE's use reads wrong there
 * (over 100%), and the Systemcore publishes its own ({@code /diagnostics/canbusutil}, port 6810).
 */
public final class CanBusStatus {
  private static final double PERIOD = 0.5;
  private static final CANBusStatusStruct STRUCT = new CANBusStatusStruct();

  private final CANBus[] buses;
  private double lastRead = Double.NEGATIVE_INFINITY;

  public CanBusStatus(String... busNames) {
    buses = Arrays.stream(busNames).distinct().map(CANBus::new).toArray(CANBus[]::new);
  }

  public void update() {
    double now = Timer.getTimestamp();
    if (now - lastRead < PERIOD) {
      return;
    }
    lastRead = now;
    for (CANBus bus : buses) {
      CANBus.CANBusStatus s = bus.getStatus();
      String name = "CAN/" + bus.getName();
      Telemetry.log(name, s, STRUCT);
      Logging.live(name + "/Status", s.Status == null ? "" : s.Status.getName());
      Logging.live(name + "/State", s.State == null ? "" : s.State.toString());
      Logging.live(name + "/UtilizationPct", s.BusUtilization * 100.0);
      Logging.live(name + "/ErrorCount", s.BusErrorCount);
      Logging.live(name + "/BusOffCount", s.BusOffCount);
      Logging.live(name + "/TxFullCount", s.TxFullCount);
    }
  }
}
