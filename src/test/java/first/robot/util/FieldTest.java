package first.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

class FieldTest {
  static final double EPS = 1e-9;

  @Test
  void flippingTwiceGivesTheSamePose() {
    Pose2d p = new Pose2d(2.0, 1.5, Rotation2d.fromDegrees(30));
    Pose2d back = Field.flip(Field.flip(p));
    assertEquals(p.getX(), back.getX(), EPS);
    assertEquals(p.getY(), back.getY(), EPS);
    assertEquals(p.getRotation().getDegrees(), back.getRotation().getDegrees(), EPS);
  }

  @Test
  void theCenterStaysPut() {
    Translation2d c = Field.flip(Field.CENTER);
    assertEquals(Field.CENTER.getX(), c.getX(), EPS);
    assertEquals(Field.CENTER.getY(), c.getY(), EPS);
  }

  @Test
  void rotatedFieldTurnsAroundTheCenter() {
    // 2026 is rotated: a spot 3 m toward blue and 2 m to the right of center ends up 3 m toward
    // red and 2 m to the left, facing the other way. (With the center origin: just a sign change.)
    Translation2d offset = new Translation2d(-3, -2);
    Pose2d blue = new Pose2d(Field.CENTER.plus(offset), Rotation2d.ZERO);
    Pose2d red = Field.flip(blue);
    assertEquals(Field.CENTER.getX() + 3, red.getX(), EPS);
    assertEquals(Field.CENTER.getY() + 2, red.getY(), EPS);
    assertEquals(180, Math.abs(red.getRotation().getDegrees()), EPS);
  }

  @Test
  void heightIsKept() {
    Translation3d goal = new Translation3d(Field.CENTER.getX() - 4, Field.CENTER.getY(), 1.8);
    assertEquals(1.8, Field.flip(goal).getZ(), EPS);
    assertEquals(Field.CENTER.getX() + 4, Field.flip(goal).getX(), EPS);
  }

  @Test
  void theFieldFileUsesOurOrigin() {
    // The robot, HOTVision and the field file must use the same origin (Field.ORIGIN). If every
    // tag isn't on the field, the field file is in the other coordinate system.
    for (var tag : Field.LAYOUT.getTags()) {
      Translation2d p = tagPosition(tag.getID());
      assertTrue(Field.isOnField(p, 0.1), "tag " + tag.getID() + " at " + p + " is off the field");
    }
  }

  @Test
  void blueTagMatchesItsRedTwin() {
    // 2026: tag 1 and tag 17 are the same spot on opposite sides.
    Translation2d tag1 = tagPosition(1);
    Translation2d tag17 = tagPosition(17);
    assertEquals(tag17.getX(), Field.flip(tag1).getX(), 0.02);
    assertEquals(tag17.getY(), Field.flip(tag1).getY(), 0.02);
  }

  static Translation2d tagPosition(int id) {
    return Field.LAYOUT.getTagPose(id).orElseThrow().getTranslation().toTranslation2d();
  }

  @Test
  void driverForwardPointsAwayFromOurWall() {
    // With the blue wall origin +x points toward red; with the center origin, toward blue.
    boolean xTowardRed = Field.ORIGIN == Field.Origin.BLUE_WALL;
    boolean facingRed = !Field.isRed(); // blue drivers face the red wall
    double expected = xTowardRed == facingRed ? 0 : 180;
    assertEquals(expected, Math.abs(Field.driverForward().getDegrees()), EPS);
  }

  @Test
  void onTheFieldCheck() {
    assertTrue(Field.isOnField(Field.CENTER, 0));
    Translation2d pastRedWall = Field.CENTER.plus(new Translation2d(Field.LENGTH / 2 + 0.3, 0));
    assertFalse(Field.isOnField(pastRedWall, 0));
    assertTrue(Field.isOnField(pastRedWall, 0.5));
  }
}
