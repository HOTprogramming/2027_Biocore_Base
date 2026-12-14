package first.lib.subsystems;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import java.util.function.ToDoubleFunction;
import org.wpilib.epilogue.Logged;

/**
 * Moves to positions (pivot, arm, elevator), in mechanism rotations. Extra motors are {@link
 * #follower followers}. Targets outside the safe range are refused (the last good one stays), and
 * every move is refused until calibrated or if a configuration failed. Refusals are logged in
 * {@code refused}.
 */
@Logged(strategy = Logged.Strategy.OPT_IN)
public final class PositionComponent implements Component {
  @Logged private final Kraken leader;

  private final Followers followers;
  private final double min;
  private final double max;
  private final double tolerance;
  private final boolean calibrated;

  @Logged private final Kraken.PositionControl control;

  @Logged private double target;
  @Logged private boolean active;
  @Logged private String refused = "";

  /**
   * @param leader the motor that runs the move, with its configuration (and the CANcoder, if any)
   * @param control how positions are sent, usually {@code MOTION_MAGIC_VOLTAGE}. The motor's gains
   *     must match it (volts or amps), and Motion Magic needs its cruise velocity and acceleration
   *     in the configuration
   * @param min lowest safe position
   * @param max highest safe position
   * @param tolerance how close counts as "at target"
   * @param calibrated false until the positions and limits have been checked on the robot; every
   *     move is refused until then
   */
  public PositionComponent(
      Kraken leader,
      Kraken.PositionControl control,
      double min,
      double max,
      double tolerance,
      boolean calibrated) {
    this.leader = leader;
    this.control = control;
    this.followers = new Followers(leader);
    this.min = min;
    this.max = max;
    this.tolerance = tolerance;
    this.calibrated = calibrated;
  }

  /**
   * Adds a motor that copies the leader. Use {@code MotorAlignmentValue.Opposed} if it's mirrored
   * on the mechanism (it must spin the other way to help). It must be on the leader's CAN bus.
   * Check the direction on the robot before the first real move (pit test, slowly).
   *
   * @return this component, so followers can be chained
   */
  public PositionComponent follower(Kraken follower, MotorAlignmentValue alignment) {
    followers.add(follower, alignment);
    return this;
  }

  @Override
  public void update() {
    leader.refresh();
    followers.update();
  }

  @Override
  public void setTarget(double position) {
    String reason;
    boolean limp = false;
    if (!calibrated) {
      reason = "not calibrated";
      limp = true;
    } else if (!isConfigured()) {
      reason = "motor configuration failed";
      limp = true;
    } else if (!Double.isFinite(position)) {
      reason = "target is not a number";
    } else if (position < min || position > max) {
      reason = String.format("%.3f is outside %.3f to %.3f", position, min, max);
    } else {
      reason = "";
    }
    if (!reason.equals(refused)) {
      refused = reason;
      if (!reason.isEmpty()) {
        System.err.println("[" + leader.name + "] refused a move: " + reason);
      }
    }
    if (limp) {
      stop();
      return;
    }
    if (!reason.isEmpty()) {
      return;
    }
    target = position;
    active = true;
    leader.position(position, 0, control);
  }

  @Override
  public double getState() {
    return leader.position;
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
    return leader.isConfigured() && followers.isConfigured();
  }

  @Override
  public String getStatus() {
    if (!leader.readStatus().equals("OK")) {
      return leader.name + ": " + leader.readStatus();
    }
    return followers.status();
  }

  @Override
  public void stop() {
    active = false;
    leader.neutral();
  }

  @Override
  public void tone(double hz) {
    active = false;
    leader.tone(hz);
    followers.tone(hz);
  }

  @Override
  public void setCurrentLimits(CurrentLimitsConfigs limits) {
    leader.setCurrentLimits(limits);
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
    return reading.applyAsDouble(leader) + followers.total(reading);
  }
}
