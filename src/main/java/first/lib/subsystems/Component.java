package first.lib.subsystems;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;

/**
 * One motor group inside a subsystem, such as an intake's pivot or roller (Maya's component
 * pattern). Components own their motors and don't share them.
 */
public interface Component {
  /** Reads the motors. The subsystem calls this once per loop, before anything uses the values. */
  void update();

  /**
   * Goes to a position or speed. A target the component can't safely do is refused and logged.
   *
   * @param target in the component's units (label them in the constants file)
   */
  void setTarget(double target);

  /** The current position or speed. */
  double getState();

  /** The last accepted target. */
  double getTarget();

  /** True while the component is trying to reach a target (false after {@link #stop()}). */
  boolean isActive();

  /** True while active and within tolerance of the target. */
  boolean atTarget();

  /** True if every motor's configuration applied. */
  boolean isConfigured();

  /** Supply current of all the component's motors together (amps, from the battery). */
  double supplyAmps();

  /** Stator current of all the component's motors together (amps, through the motor windings). */
  double statorAmps();

  /** "OK", or why the last read of the motors failed (CAN trouble). */
  String getStatus();

  /** No output on any motor in the component. */
  void stop();

  /** Plays a tone (hz, 0 for silence) instead of following a target. Followers stay silent. */
  void tone(double hz);

  /** Changes only the current limits, on every motor in the component. */
  void setCurrentLimits(CurrentLimitsConfigs limits);
}
