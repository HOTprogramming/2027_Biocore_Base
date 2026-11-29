package first.lib.subsystems;

import com.ctre.phoenix6.signals.MotorAlignmentValue;
import java.util.ArrayList;
import java.util.List;
import java.util.function.ToDoubleFunction;

/**
 * The follower motors of one component. A follower copies its leader's output inside the motor
 * controller, so only the leader runs a control loop and the motors can't fight over the target.
 *
 * <p>Followers are only ever told to follow. Their component sends every command (targets, stop,
 * going limp) to the leader alone; a follower stops when its leader does. Each loop the follow
 * request is sent again if it isn't the last one the motor accepted, for example after a failed
 * send or a configuration change.
 *
 * <p>Direction (from CTRE's {@code Follower} docs): {@code Aligned} or {@code Opposed} replaces the
 * follower's own Inverted setting, so set it here, not in the follower's configuration. Because the
 * follower's sensor turns with its invert, a working follower reads the <b>same</b> speed and sign
 * as its leader, even when {@code Opposed}. To check the direction on the robot, move the mechanism
 * slowly and compare the leader's velocity with {@code Motors/<follower>/Velocity}: same sign is
 * right. Opposite signs mean the alignment is wrong and the motors are pushing against each other
 * (both currents high, little movement): stop and switch it.
 *
 * <p>The follower copies the leader's output signal: MotorVoltage under voltage control,
 * TorqueCurrent under torque-current control. Both are kept at {@link Kraken#SIGNAL_HZ}; CTRE asks
 * for at least 20 Hz.
 */
final class Followers {
  private record Follower(Kraken motor, MotorAlignmentValue alignment) {}

  private final Kraken leader;
  private final List<Follower> followers = new ArrayList<>();

  Followers(Kraken leader) {
    this.leader = leader;
  }

  /**
   * Adds a follower.
   *
   * @throws IllegalArgumentException if it's the leader, or not on the leader's CAN bus (a follower
   *     can only hear a leader on its own bus)
   */
  void add(Kraken motor, MotorAlignmentValue alignment) {
    if (motor == leader) {
      throw new IllegalArgumentException(motor.name + " can't follow itself");
    }
    if (!motor.busName().equals(leader.busName())) {
      throw new IllegalArgumentException(
          motor.name
              + " is on bus \""
              + motor.busName()
              + "\" but its leader "
              + leader.name
              + " is on \""
              + leader.busName()
              + "\": a follower must be on its leader's bus");
    }
    if (followers.isEmpty()) {
      leader.talon.getMotorVoltage().setUpdateFrequency(Kraken.SIGNAL_HZ);
      leader.talon.getTorqueCurrent().setUpdateFrequency(Kraken.SIGNAL_HZ);
    }
    followers.add(new Follower(motor, alignment));
    motor.follow(leader, alignment);
  }

  /** Reads and logs every follower, and makes sure each one is following. */
  void update() {
    for (Follower f : followers) {
      f.motor().refresh();
      f.motor().follow(leader, f.alignment());
      f.motor().logReadings();
    }
  }

  /** One reading (for example supply or stator current) added up over every follower. */
  double total(ToDoubleFunction<Kraken> reading) {
    double total = 0;
    for (Follower f : followers) {
      total += reading.applyAsDouble(f.motor());
    }
    return total;
  }

  boolean isConfigured() {
    for (Follower f : followers) {
      if (!f.motor().isConfigured()) {
        return false;
      }
    }
    return true;
  }

  /** "OK", or the first follower that couldn't be read and why. */
  String status() {
    for (Follower f : followers) {
      if (!f.motor().readStatus().equals("OK")) {
        return f.motor().name + ": " + f.motor().readStatus();
      }
    }
    return "OK";
  }
}
