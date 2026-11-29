package first.lib;

import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

/**
 * Adds up how much battery one part of the robot has used, in amp-hours, and logs it (log file
 * only) as {@code Energy/<name>}. A full competition battery holds about 18 Ah. (Idea from 5687's
 * {@code SubsystemBatteryLogger}.)
 *
 * <p>Counts from when robot code started, so after a code restart the totals start over even if the
 * battery didn't change. Uses supply current (what comes out of the battery), not stator current.
 * If a motor reports negative supply current (power going back into the battery while braking), it
 * counts against the total.
 */
public final class EnergyMeter {
  private final String name;
  private double ampHours;
  private double lastTime = Double.NaN;

  public EnergyMeter(String name) {
    this.name = name;
  }

  /** Call once per loop with the part's total supply current (amps). */
  public void update(double supplyAmps) {
    double now = Timer.getTimestamp();
    if (!Double.isNaN(lastTime)) {
      add(supplyAmps, now - lastTime);
    }
    lastTime = now;
    Telemetry.log("Energy/" + name, ampHours);
  }

  /** Adds {@code amps} drawn for {@code seconds}. */
  public void add(double amps, double seconds) {
    ampHours += amps * seconds / 3600;
  }

  /** Amp-hours used so far. */
  public double ampHours() {
    return ampHours;
  }
}
