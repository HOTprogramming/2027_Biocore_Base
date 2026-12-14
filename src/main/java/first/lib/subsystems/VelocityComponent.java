package first.lib.subsystems;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import java.util.function.ToDoubleFunction;
import org.wpilib.epilogue.Logged;

/**
 * Spins at a speed (rollers, flywheel), in mechanism rotations per second. Extra motors either run
 * their own loop (constructor) or copy the leader ({@link #follower}). Speeds above the maximum are
 * refused, and every speed is refused if a configuration failed. Refusals are logged in {@code
 * refused}.
 */
@Logged(strategy = Logged.Strategy.OPT_IN)
public final class VelocityComponent implements Component {
  @Logged private final Kraken leader;

  private final Kraken[] motors;

  private final Followers followers;
  private final double maxRps;
  private final double tolerance;

  @Logged private final Kraken.VelocityControl control;

  @Logged private double target;
  @Logged private boolean active;
  @Logged private String refused = "";

  /**
   * @param leader the motor that runs the speed loop, with its configuration
   * @param control how speeds are sent, usually {@code VELOCITY_VOLTAGE}. The motors' gains must
   *     match it (volts or amps)
   * @param maxRps the fastest safe speed, either direction
   * @param tolerance how close (rps) counts as "at speed"
   * @param independent more motors that each run their own speed loop with the same speed (leave
   *     out for one motor, or when the other motors are followers)
   */
  public VelocityComponent(
      Kraken leader,
      Kraken.VelocityControl control,
      double maxRps,
      double tolerance,
      Kraken... independent) {
    this.leader = leader;
    this.control = control;
    this.maxRps = maxRps;
    this.tolerance = tolerance;
    this.motors = new Kraken[independent.length + 1];
    motors[0] = leader;
    System.arraycopy(independent, 0, motors, 1, independent.length);
    this.followers = new Followers(leader);
  }

  /**
   * Adds a motor that copies the leader instead of running its own speed loop. Use {@code
   * MotorAlignmentValue.Opposed} if it's mirrored on the mechanism (it must spin the other way to
   * help). It must be on the leader's CAN bus. Check the direction on the robot, slowly.
   *
   * @return this component, so followers can be chained
   */
  public VelocityComponent follower(Kraken follower, MotorAlignmentValue alignment) {
    followers.add(follower, alignment);
    return this;
  }

  @Override
  public void update() {
    for (int i = 0; i < motors.length; i++) {
      motors[i].refresh();
      if (i > 0) {
        motors[i].logReadings();
      }
    }
    followers.update();
  }

  @Override
  public void setTarget(double rps) {
    String reason = "";
    boolean stopped = false;
    if (!isConfigured()) {
      reason = "motor configuration failed";
      stopped = true;
    } else if (!Double.isFinite(rps)) {
      reason = "speed is not a number";
    } else if (Math.abs(rps) > maxRps) {
      reason = String.format("speed %.1f is above the maximum %.1f", rps, maxRps);
    }
    if (!reason.equals(refused)) {
      refused = reason;
      if (!reason.isEmpty()) {
        System.err.println("[" + leader.name + "] refused a speed: " + reason);
      }
    }
    if (stopped) {
      stop();
      return;
    }
    if (!reason.isEmpty()) {
      return;
    }
    target = rps;
    if (rps == 0) {
      stop();
      return;
    }
    active = true;
    for (Kraken m : motors) {
      m.velocity(rps, 0, control);
    }
  }

  @Override
  public double getState() {
    return leader.velocity;
  }

  @Override
  public double getTarget() {
    return target;
  }

  @Override
  public boolean isActive() {
    return active;
  }

  @Override
  @Logged
  public boolean atTarget() {
    return active && Math.abs(getState() - target) <= tolerance;
  }

  @Override
  public boolean isConfigured() {
    for (Kraken m : motors) {
      if (!m.isConfigured()) {
        return false;
      }
    }
    return followers.isConfigured();
  }

  @Override
  public String getStatus() {
    for (Kraken m : motors) {
      if (!m.readStatus().equals("OK")) {
        return m.name + ": " + m.readStatus();
      }
    }
    return followers.status();
  }

  @Override
  public void stop() {
    active = false;
    for (Kraken m : motors) {
      m.neutral();
    }
  }

  @Override
  public void tone(double hz) {
    active = false;
    for (Kraken m : motors) {
      m.tone(hz);
    }
    followers.tone(hz);
  }

  @Override
  public void setCurrentLimits(CurrentLimitsConfigs limits) {
    for (Kraken m : motors) {
      m.setCurrentLimits(limits);
    }
    followers.setCurrentLimits(limits);
  }

  public String refused() {
    return refused;
  }

  @Override
  public double supplyAmps() {
    return total(m -> m.supplyAmps);
  }

  @Override
  public double statorAmps() {
    return total(m -> m.statorAmps);
  }

  private double total(ToDoubleFunction<Kraken> reading) {
    double total = followers.total(reading);
    for (Kraken m : motors) {
      total += reading.applyAsDouble(m);
    }
    return total;
  }
}
