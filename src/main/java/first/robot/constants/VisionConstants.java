package first.robot.constants;

import org.wpilib.fields.Fields;

/** Vision settings. Values are from the 2026 Rebuilt robot. */
public final class VisionConstants {
  private VisionConstants() {}

  /** HOTVision camera names: each publishes under {@code HOTVision/<name>/apriltag}. */
  public static final String[] CAMERAS = {"LEFT", "FRONT", "BACK"};

  /** The season's AprilTag layout (change each season). */
  public static final Fields FIELD = Fields.FRC_2026_REBUILT_ANDY_MARK;

  /** How much to trust a pose: standard deviations x (m), y (m), heading (rad). */
  public static final double[] ONE_TAG_STD_DEVS = {4, 4, 8};

  public static final double[] MULTI_TAG_STD_DEVS = {0.6, 0.6, 1};

  /** Farthest average tag distance (m) to accept, for one tag, two tags, and three or more. */
  public static final double MAX_DISTANCE_ONE_TAG = 2.5;

  public static final double MAX_DISTANCE_TWO_TAGS = 8;
  public static final double MAX_DISTANCE_MORE_TAGS = 10;

  /** Trust falls off with distance: standard deviations are multiplied by 1 + d^2 / this. */
  public static final double DISTANCE_FALLOFF = 30.0;

  /** Highest pose ambiguity (0 to 1) to accept. */
  public static final double MAX_AMBIGUITY = 0.2;

  /** Largest jump (m) from this camera's previous pose to accept. */
  public static final double MAX_JUMP = 1.0;

  /** Poses more than this (m) outside the field walls are off the field. */
  public static final double FIELD_MARGIN = 0.5;
}
