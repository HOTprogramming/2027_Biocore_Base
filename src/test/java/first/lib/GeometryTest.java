package first.lib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** Geometry helpers, pose tolerance and the energy meter. */
class GeometryTest {
  static final double EPS = 1e-9;

  @Test
  void angleToPointsAtTheTarget() {
    Translation2d robot = new Translation2d(1, 1);
    assertEquals(90, Geometry.angleTo(robot, new Translation2d(1, 3)).getDegrees(), EPS);
    assertEquals(180, Geometry.angleTo(robot, new Translation2d(0, 1)).getDegrees(), EPS);
    assertEquals(0, Geometry.angleTo(robot, robot).getDegrees(), EPS);
  }

  @Test
  void facingKeepsThePositionAndAims() {
    Pose2d p = Geometry.facing(new Translation2d(2, 0), new Translation2d(2, -5));
    assertEquals(2, p.getX(), EPS);
    assertEquals(-90, p.getRotation().getDegrees(), EPS);
  }

  @Test
  void projectKeepsOnlyThePartAlongTheDirection() {
    Translation2d v = new Translation2d(3, 4);
    Translation2d along = Geometry.project(v, new Translation2d(10, 0));
    assertEquals(3, along.getX(), EPS);
    assertEquals(0, along.getY(), EPS);
    assertEquals(Translation2d.ZERO, Geometry.project(v, Translation2d.ZERO));
  }

  @Test
  void withRotationAndTranslation() {
    Pose2d p = new Pose2d(1, 2, Rotation2d.fromDegrees(45));
    assertEquals(
        10, Geometry.withRotation(p, Rotation2d.fromDegrees(10)).getRotation().getDegrees(), EPS);
    assertEquals(1, Geometry.withRotation(p, Rotation2d.ZERO).getX(), EPS);
    assertEquals(
        45, Geometry.withTranslation(p, Translation2d.ZERO).getRotation().getDegrees(), EPS);
  }

  @Test
  void poseToleranceChecksDistanceAndHeading() {
    PoseTolerance close = new PoseTolerance(0.05, 2);
    Pose2d target = new Pose2d(3, 3, Rotation2d.fromDegrees(179));
    assertTrue(close.isNear(target, new Pose2d(3.03, 3, Rotation2d.fromDegrees(-179.5))));
    assertFalse(close.isNear(target, new Pose2d(3.1, 3, Rotation2d.fromDegrees(179))));
    assertFalse(close.isNear(target, new Pose2d(3, 3, Rotation2d.fromDegrees(170))));
  }

  @Test
  void energyMeterAddsAmpHours() {
    EnergyMeter meter = new EnergyMeter("Test");
    meter.add(36, 100); // 36 A for 100 s = 1 Ah
    assertEquals(1.0, meter.ampHours(), EPS);
    meter.add(-18, 100); // braking puts 0.5 Ah back
    assertEquals(0.5, meter.ampHours(), EPS);
  }
}
