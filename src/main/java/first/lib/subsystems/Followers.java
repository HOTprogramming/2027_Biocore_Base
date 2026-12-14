package first.lib.subsystems;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import java.util.ArrayList;
import java.util.List;
import java.util.function.ToDoubleFunction;

/**
 * The follower motors of one component. Each follower copies its leader's output inside the motor
 * controller and is only ever told to follow (or, while a song plays, to play its tone). {@code
 * Aligned}/{@code Opposed} replaces the follower's Inverted setting; a working follower reads the
 * same velocity sign as its leader.
 */
final class Followers {
  private record Follower(Kraken motor, MotorAlignmentValue alignment) {}

  private final Kraken leader;
  private final List<Follower> followers = new ArrayList<>();
  private boolean playing;

  Followers(Kraken leader) {
    this.leader = leader;
  }

  void add(Kraken motor, MotorAlignmentValue alignment) {
    if (followers.isEmpty()) {
      leader.talon.getMotorVoltage().setUpdateFrequency(Kraken.SIGNAL_HZ);
      leader.talon.getTorqueCurrent().setUpdateFrequency(Kraken.SIGNAL_HZ);
    }
    followers.add(new Follower(motor, alignment));
    motor.follow(leader, alignment);
  }

  void update() {
    for (Follower f : followers) {
      f.motor().refresh();
      if (!playing) {
        f.motor().follow(leader, f.alignment());
      }
      f.motor().logReadings();
    }
  }

  /** Plays a tone on every follower (hz); 0 ends it, and they follow the leader again. */
  void tone(double hz) {
    playing = hz > 0;
    for (Follower f : followers) {
      if (playing) {
        f.motor().tone(hz);
      } else {
        f.motor().follow(leader, f.alignment());
      }
    }
  }

  double total(ToDoubleFunction<Kraken> reading) {
    double total = 0;
    for (Follower f : followers) {
      total += reading.applyAsDouble(f.motor());
    }
    return total;
  }

  void setCurrentLimits(CurrentLimitsConfigs limits) {
    for (Follower f : followers) {
      f.motor().setCurrentLimits(limits);
    }
  }

  boolean isConfigured() {
    for (Follower f : followers) {
      if (!f.motor().isConfigured()) {
        return false;
      }
    }
    return true;
  }

  String status() {
    for (Follower f : followers) {
      if (!f.motor().readStatus().equals("OK")) {
        return f.motor().name + ": " + f.motor().readStatus();
      }
    }
    return "OK";
  }
}
