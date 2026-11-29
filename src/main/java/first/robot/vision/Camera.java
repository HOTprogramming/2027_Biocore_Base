package first.robot.vision;

import static first.robot.constants.VisionConstants.*;

import com.ctre.phoenix6.Utils;
import first.lib.Logging;
import first.robot.drive.Drivetrain;
import first.robot.util.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N3;
import org.wpilib.networktables.NetworkTable;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StructSubscriber;
import org.wpilib.telemetry.Telemetry;

/**
 * One HOTVision camera. Each loop it reads the camera's latest robot pose from NetworkTables
 * ({@code HOTVision/<name>/apriltag}), decides whether to trust it, and adds trusted poses to the
 * drivetrain's pose estimate.
 *
 * <p>Every reading is logged under {@code Vision/<name>/...} with whether it was accepted and why
 * not. A short status is shown on dashboards at {@code HOT/Vision/<name>}.
 */
public final class Camera {
  /** What the camera saw. */
  public record Measurement(Pose2d pose, int tagCount, double averageDistance, double ambiguity) {}

  /** Whether to use a measurement, and how much to trust it. */
  public record Result(boolean accepted, String reason, Vector<N3> stdDevs) {
    static Result reject(String reason) {
      return new Result(false, reason, null);
    }
  }

  private final String name;
  private final NetworkTable table;
  private final StructSubscriber<Pose2d> poseSubscriber;
  private Pose2d previous;

  public Camera(String name) {
    this.name = name;
    table = NetworkTableInstance.getDefault().getTable("HOTVision").getSubTable(name + "/apriltag");
    poseSubscriber = table.getStructTopic("robot_pose2d", Pose2d.struct).subscribe(new Pose2d());
  }

  /** Reads the camera and adds its pose to the drivetrain if it passes the checks. */
  public void update(Drivetrain drivetrain) {
    if (!table.getEntry("has_pose").getBoolean(false)) {
      previous = null;
      log(false, "no pose");
      return;
    }
    // Read the way the 2026 code did: generic numbers, since HOTVision's exact types may vary.
    double latencySeconds = table.getEntry("latency").getNumber(0).doubleValue() / 1000.0;
    Pose2d pose = poseSubscriber.get();
    int tagCount = (int) table.getEntry("num_tags").getInteger(0);
    Number[] tagIds = table.getEntry("tag_ids").getNumberArray(new Number[0]);
    double ambiguity = table.getEntry("ambiguity").getNumber(0).doubleValue();
    Measurement measurement =
        new Measurement(pose, tagCount, averageDistance(pose, tagIds), ambiguity);

    Result result = check(measurement, previous);
    if (result.accepted()) {
      drivetrain.addVisionMeasurement(
          pose, Utils.getCurrentTimeSeconds() - latencySeconds, result.stdDevs());
    }
    previous = pose;

    Telemetry.log("Vision/" + name + "/Pose", pose, Pose2d.struct);
    Telemetry.log("Vision/" + name + "/TagCount", measurement.tagCount());
    Telemetry.log("Vision/" + name + "/AverageDistance", measurement.averageDistance());
    Telemetry.log("Vision/" + name + "/Ambiguity", ambiguity);
    Telemetry.log("Vision/" + name + "/LatencySeconds", latencySeconds);
    log(result.accepted(), result.reason());
  }

  /**
   * The acceptance rules (from the 2026 robot).
   *
   * @param previous this camera's previous pose, or null if it had none
   */
  public static Result check(Measurement m, Pose2d previous) {
    if (m.tagCount() == 0) {
      return Result.reject("no tags");
    }
    if (!Field.isOnField(m.pose().getTranslation(), FIELD_MARGIN)) {
      return Result.reject("off the field");
    }
    double maxDistance =
        switch (m.tagCount()) {
          case 1 -> MAX_DISTANCE_ONE_TAG;
          case 2 -> MAX_DISTANCE_TWO_TAGS;
          default -> MAX_DISTANCE_MORE_TAGS;
        };
    if (m.averageDistance() > maxDistance) {
      return Result.reject(
          String.format("tags too far (%.1f m > %.1f m)", m.averageDistance(), maxDistance));
    }
    if (m.ambiguity() > MAX_AMBIGUITY) {
      return Result.reject(String.format("ambiguous (%.2f)", m.ambiguity()));
    }
    if (previous != null
        && previous.getTranslation().getDistance(m.pose().getTranslation()) > MAX_JUMP) {
      return Result.reject("jumped from the previous pose");
    }
    double[] base = m.tagCount() == 1 ? ONE_TAG_STD_DEVS : MULTI_TAG_STD_DEVS;
    double scale = 1 + m.averageDistance() * m.averageDistance() / DISTANCE_FALLOFF;
    return new Result(true, "", VecBuilder.fill(base[0] * scale, base[1] * scale, base[2] * scale));
  }

  private static double averageDistance(Pose2d pose, Number[] tagIds) {
    double total = 0;
    int count = 0;
    for (Number id : tagIds) {
      var tag = Field.LAYOUT.getTagPose(id.intValue());
      if (tag.isPresent()) {
        Translation2d tagPosition = tag.get().getTranslation().toTranslation2d();
        total += tagPosition.getDistance(pose.getTranslation());
        count++;
      }
    }
    return count == 0 ? 0 : total / count;
  }

  private void log(boolean accepted, String reason) {
    Telemetry.log("Vision/" + name + "/Accepted", accepted);
    Telemetry.log("Vision/" + name + "/Rejected", reason);
    Logging.live("Vision/" + name, accepted ? "OK" : reason);
  }
}
