package first.robot.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.util.Field;
import first.robot.vision.Camera.Measurement;
import first.robot.vision.Camera.Result;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** Which camera poses are trusted. */
class CameraTest {
  // Built from Field.CENTER, so these tests work with either field origin.
  static final Pose2d MID_FIELD = new Pose2d(Field.CENTER, Rotation2d.ZERO);

  /** A pose {@code dx} meters along x from mid-field. */
  static Pose2d fromMid(double dx) {
    return new Pose2d(Field.CENTER.plus(new Translation2d(dx, 0)), Rotation2d.ZERO);
  }

  static Measurement seen(Pose2d pose, int tags, double distance, double ambiguity) {
    return new Measurement(pose, tags, distance, ambiguity);
  }

  @Test
  void aCloseMultiTagPoseIsTrusted() {
    Result r = Camera.check(seen(MID_FIELD, 2, 3.0, 0.05), null);
    assertTrue(r.accepted(), r.reason());
    // 0.6 m scaled by 1 + 3^2 / 30
    assertEquals(0.6 * 1.3, r.stdDevs().get(0, 0), 1e-9);
  }

  @Test
  void oneTagIsTrustedLessThanSeveral() {
    double oneTag = Camera.check(seen(MID_FIELD, 1, 2.0, 0.05), null).stdDevs().get(0, 0);
    double twoTags = Camera.check(seen(MID_FIELD, 2, 2.0, 0.05), null).stdDevs().get(0, 0);
    assertTrue(oneTag > twoTags);
  }

  @Test
  void badPosesAreRejectedWithAReason() {
    assertEquals("no tags", Camera.check(seen(MID_FIELD, 0, 0, 0), null).reason());
    // 1 m behind the blue wall, and 1 m behind the red wall.
    assertEquals(
        "off the field",
        Camera.check(seen(fromMid(-Field.LENGTH / 2 - 1), 2, 3, 0), null).reason());
    assertEquals(
        "off the field", Camera.check(seen(fromMid(Field.LENGTH / 2 + 1), 2, 3, 0), null).reason());
    // Near a wall but on the field is fine.
    assertTrue(Camera.check(seen(fromMid(-Field.LENGTH / 2 + 0.3), 2, 3, 0), null).accepted());
    assertTrue(
        Camera.check(seen(MID_FIELD, 1, 3.0, 0.05), null).reason().startsWith("tags too far"));
    assertTrue(Camera.check(seen(MID_FIELD, 2, 3.0, 0.5), null).reason().startsWith("ambiguous"));
  }

  @Test
  void aSuddenJumpIsRejected() {
    Pose2d before = fromMid(-2);
    Result r = Camera.check(seen(MID_FIELD, 2, 3.0, 0.05), before);
    assertFalse(r.accepted());
    assertEquals("jumped from the previous pose", r.reason());
  }
}
