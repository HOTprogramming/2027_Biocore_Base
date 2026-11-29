package first.lib.subsystems;

/**
 * One motor group inside a subsystem: for example an intake has a pivot component and a roller
 * component. (Maya's component pattern, from Base2025 {@code mayas_rewrite}.)
 *
 * <p>Every component offers the same methods, so every subsystem reads the same way. Components own
 * their motors; subsystems don't share components, and components don't share data with each other.
 * Most subsystems use {@link PositionComponent} or {@link VelocityComponent}; a part that neither
 * fits can implement this interface itself.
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
}
