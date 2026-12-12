package first.lib.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.ParentDevice;
import first.lib.Logging;
import java.lang.reflect.Method;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Comparator;
import java.util.List;
import java.util.Set;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;

/**
 * Watches one CTRE device's faults (TalonFX or CANcoder). Publishes {@code Faults}, {@code
 * StickyFaults} and {@code Connected} live under {@code HOT/Motors/<name>/}, and raises a driver
 * station alert for an active fault or a lost device.
 */
public final class DeviceFaults {
  public static final double HZ = 4;

  public static final String TABLE = "Motors/";

  /**
   * CTRE reports these with the faults, but they only mean "a limit is working right now" (the
   * pivot hits its stator current limit every time it holds against its hard stop). Not faults:
   * left out, so they never fail HOTWire's pit test or raise an alert.
   */
  public static final Set<String> NOT_FAULTS =
      Set.of(
          "StatorCurrLimit",
          "SupplyCurrLimit",
          "ForwardHardLimit",
          "ReverseHardLimit",
          "ForwardSoftLimit",
          "ReverseSoftLimit");

  private final String name;
  private final ParentDevice device;
  private final String[] faultNames;
  private final String[] stickyNames;
  private final StatusSignal<?>[] faults;
  private final StatusSignal<?>[] sticky;
  private final BaseStatusSignal[] all;
  final Alert alert;

  private double lastRead = Double.NEGATIVE_INFINITY;
  private String[] lastFaults;
  private String[] lastSticky;
  private Boolean lastConnected;

  /**
   * @param name shown on dashboards and in the alert, e.g. "Intake/Pivot" (published under {@code
   *     HOT/Motors/<name>/})
   * @param device the TalonFX or CANcoder
   */
  public DeviceFaults(String name, ParentDevice device) {
    this.name = name;
    this.device = device;
    List<String> fn = new ArrayList<>();
    List<String> sn = new ArrayList<>();
    List<StatusSignal<?>> fs = new ArrayList<>();
    List<StatusSignal<?>> ss = new ArrayList<>();
    Method[] methods = device.getClass().getMethods();
    Arrays.sort(methods, Comparator.comparing(Method::getName));
    for (Method m : methods) {
      String n = m.getName();
      boolean active = n.startsWith("getFault_");
      boolean stick = n.startsWith("getStickyFault_");
      if ((!active && !stick)
          || m.getParameterCount() != 1
          || m.getParameterTypes()[0] != boolean.class
          || !StatusSignal.class.isAssignableFrom(m.getReturnType())
          || NOT_FAULTS.contains(n.substring(n.indexOf('_') + 1))) {
        continue;
      }
      try {
        StatusSignal<?> signal = (StatusSignal<?>) m.invoke(device, false);
        (active ? fn : sn).add(n.substring(n.indexOf('_') + 1));
        (active ? fs : ss).add(signal);
      } catch (ReflectiveOperationException e) {
        System.err.println("[" + name + "] can't read " + n + ": " + e);
      }
    }
    faultNames = fn.toArray(String[]::new);
    stickyNames = sn.toArray(String[]::new);
    faults = fs.toArray(StatusSignal<?>[]::new);
    sticky = ss.toArray(StatusSignal<?>[]::new);
    List<BaseStatusSignal> both = new ArrayList<>(fs);
    both.addAll(ss);
    all = both.toArray(BaseStatusSignal[]::new);
    alert = new Alert("Motors", name, name + ": fault", Alert.Level.HIGH);
  }

  public void update() {
    double now = Timer.getTimestamp();
    if (now - lastRead < 1.0 / HZ) {
      return;
    }
    lastRead = now;
    if (all.length > 0) {
      BaseStatusSignal.refreshAll(false, all);
    }
    publish(active(faults, faultNames), active(sticky, stickyNames), device.isConnected());
  }

  private static String[] active(StatusSignal<?>[] signals, String[] names) {
    List<String> out = new ArrayList<>();
    for (int i = 0; i < signals.length; i++) {
      if (Boolean.TRUE.equals(signals[i].getValue())) {
        out.add(names[i]);
      }
    }
    return out.toArray(String[]::new);
  }

  void publish(String[] active, String[] stickyNow, boolean connected) {
    if (!Arrays.equals(active, lastFaults)) {
      lastFaults = active;
      Logging.live(TABLE + name + "/Faults", active);
    }
    if (!Arrays.equals(stickyNow, lastSticky)) {
      lastSticky = stickyNow;
      Logging.live(TABLE + name + "/StickyFaults", stickyNow);
    }
    if (lastConnected == null || lastConnected != connected) {
      lastConnected = connected;
      Logging.live(TABLE + name + "/Connected", connected);
    }
    if (!connected) {
      alert.setText(name + ": not connected (CAN)");
    } else if (active.length > 0) {
      alert.setText(name + ": " + String.join(", ", active));
    }
    alert.set(!connected || active.length > 0);
  }

  String[] faultNames() {
    return faultNames.clone();
  }

  public String[] faults() {
    return lastFaults == null ? new String[0] : lastFaults.clone();
  }

  public boolean isConnected() {
    return lastConnected == null || lastConnected;
  }
}
