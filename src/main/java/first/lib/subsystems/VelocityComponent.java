package first.lib.subsystems;

import com.ctre.phoenix6.signals.MotorAlignmentValue;
import java.util.function.ToDoubleFunction;
import org.wpilib.epilogue.Logged;

/**
 * One or more motors that spin together: rollers, a flywheel, a kicker. Speeds are in mechanism
 * rotations per second. The constructor picks how speeds are sent ({@link Kraken.VelocityControl});
 * most mechanisms use velocity with voltage.
 *
 * <p>Two ways to run more than one motor (a component normally uses one or the other):
 *
 * <ul>
 *   <li><b>Independent</b> (extra motors passed to the constructor): every motor gets the same
 *       speed and runs its own speed loop. Fine for rollers and flywheels; it's what the 2026 robot
 *       used.
 *   <li><b>Followers</b> ({@link #follower}): only the leader runs the speed loop and the followers
 *       copy its output. Use this when motors share one shaft or gearbox and would fight with their
 *       own loops.
 * </ul>
 *
 * <p>A speed above the maximum, or not a number, is refused and the last good speed stays. If any
 * motor's configuration didn't apply (so its current limits are unknown), every speed is refused
 * and the motors stop. The reason for the latest refusal is logged in {@code refused} ("" when the
 * last speed was accepted) and printed to the console when it changes.
 */
@Logged(strategy = Logged.Strategy.OPT_IN)
public final class VelocityComponent implements Component {
  /** The first motor: logged in full. Extra independent motors are logged under Motors/name. */
  @Logged private final Kraken leader;

  /** Every motor that gets the speed command: the leader, then any independent motors. */
  private final Kraken[] motors;

  private final Followers followers;
  private final double maxRps;
  private final double tolerance;

  /** How speeds are sent: velocity or Motion Magic velocity, voltage or torque current. */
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

  /** Closed-loop speed; 0 stops the motors (they coast or brake, as configured). */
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
      return; // keep the last good speed
    }
    target = rps;
    if (rps == 0) {
      stop();
      return;
    }
    active = true;
    for (Kraken m : motors) {
      m.velocity(rps, 0, control); // followers copy the leader on their own
    }
  }

  /** The leader's speed (rps). */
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

  /** Stops every motor that runs its own loop; followers copy the leader, so they stop too. */
  @Override
  public void stop() {
    active = false;
    for (Kraken m : motors) {
      m.neutral();
    }
  }

  /** Why the last speed was refused, or "" if it was accepted. */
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

  /** One reading added up over every motor: the leader, independent motors and followers. */
  private double total(ToDoubleFunction<Kraken> reading) {
    double total = followers.total(reading);
    for (Kraken m : motors) {
      total += reading.applyAsDouble(m);
    }
    return total;
  }
}
