package first.robot.constants;

/** Controller ports and driving feel. */
public final class ControllerConstants {
  private ControllerConstants() {}

  public static final int DRIVER_CONTROLLER_PORT = 0;
  public static final int OPERATOR_CONTROLLER_PORT = 1;

  /** Stick deadband, as a fraction of full stick. */
  public static final double DEADBAND = 0.025;

  /** How fast the drive speed can change, in fractions of full speed per second. */
  public static final double TRANSLATION_SLEW = 3.5;

  public static final double ROTATION_SLEW = 5.0;

  /** Top turning rate with the stick fully over (rotations per second). */
  public static final double MAX_ROTATION_RPS = 0.75;
}
