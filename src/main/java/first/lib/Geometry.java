package first.lib;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Small geometry helpers WPILib doesn't have. (Ideas from 6328's and 8214's {@code GeomUtil}.)
 *
 * <p>WPILib already has most things: distances ({@code getDistance}), {@code dot}, {@code cross},
 * {@code nearest}, {@code rotateAround}, {@code relativeTo}, {@code interpolate}, and shapes
 * ({@code Rectangle2d}, {@code Ellipse2d}). Look there first.
 */
public final class Geometry {
  private Geometry() {}

  /** The same pose, with a different heading. */
  public static Pose2d withRotation(Pose2d pose, Rotation2d heading) {
    return new Pose2d(pose.getTranslation(), heading);
  }

  /** The same heading, at a different position. */
  public static Pose2d withTranslation(Pose2d pose, Translation2d position) {
    return new Pose2d(position, pose.getRotation());
  }

  /**
   * The heading that points from {@code from} toward {@code to}, for aiming. Zero if the two points
   * are the same.
   */
  public static Rotation2d angleTo(Translation2d from, Translation2d to) {
    Translation2d d = to.minus(from);
    if (d.getNorm() < 1e-9) {
      return Rotation2d.ZERO;
    }
    return new Rotation2d(d.getX(), d.getY());
  }

  /** A pose at {@code position}, facing {@code target}. For "drive here and face the goal". */
  public static Pose2d facing(Translation2d position, Translation2d target) {
    return new Pose2d(position, angleTo(position, target));
  }

  /**
   * The part of {@code v} that points along {@code direction}. For example, how much of the robot's
   * velocity is toward the goal. Zero if {@code direction} has no length.
   */
  public static Translation2d project(Translation2d v, Translation2d direction) {
    double lengthSquared = direction.getSquaredNorm();
    if (lengthSquared < 1e-18) {
      return Translation2d.ZERO;
    }
    return direction.times(v.dot(direction) / lengthSquared);
  }
}
