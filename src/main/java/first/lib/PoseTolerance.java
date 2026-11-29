package first.lib;

import org.wpilib.math.geometry.Pose2d;

/**
 * How close counts as "there" for a pose: a distance and a heading, checked together. (Idea from
 * 1678's {@code PoseErrorTolerance}.)
 *
 * <pre>{@code
 * PoseTolerance CLOSE = new PoseTolerance(0.05, 2); // 5 cm, 2 degrees
 * if (CLOSE.isNear(target, drivetrain.pose())) { ... }
 * }</pre>
 *
 * @param meters how far the position may be off
 * @param degrees how far the heading may be off, either way
 */
public record PoseTolerance(double meters, double degrees) {
  /** True if {@code actual} is within this tolerance of {@code target}, in position and heading. */
  public boolean isNear(Pose2d target, Pose2d actual) {
    double distance = target.getTranslation().getDistance(actual.getTranslation());
    // minus() wraps the difference to -180..180, so 359° and 1° are 2° apart.
    double headingError = target.getRotation().minus(actual.getRotation()).getDegrees();
    return distance <= meters && Math.abs(headingError) <= degrees;
  }
}
