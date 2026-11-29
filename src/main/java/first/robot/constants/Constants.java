package first.robot.constants;

/** Robot-wide settings: which robot this code is running on, and its CAN bus names. */
public final class Constants {
  private Constants() {}

  /** Our robots. Set {@link #ROBOT} before deploying. */
  public enum RobotType {
    CAMERABOT,
    COMPBOT,
    COMP24,
    COMP25,
    MINIBOT,
    ALPHABOT
  }

  /** The robot this code is deployed to. */
  public static final RobotType ROBOT = RobotType.COMPBOT;

  /** The mechanism CANivore's name on this robot. */
  public static final String CAN_BUS = ROBOT == RobotType.COMPBOT ? "RF" : "PBot";

  /** Systemcore's own CAN port. */
  public static final String SYSTEMCORE_CAN = "can_s0";
}
