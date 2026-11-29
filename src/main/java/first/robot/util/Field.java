package first.robot.util;

import first.robot.constants.VisionConstants;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;

/**
 * The field and our alliance, in one place. Only this class flips for red.
 *
 * <p><b>Origin.</b> Up to 2026, field (0, 0) was the corner at the blue alliance wall with +x
 * toward the red wall. From 2027 (Systemcore) it's the center of the field with +x toward the
 * <b>blue</b> wall. These are AdvantageScope's "Blue Wall" and "Center/Red (Systemcore)" coordinate
 * systems. {@link #ORIGIN} says which one we use. The robot, HOTVision and the field file (tag
 * poses) must all use the same one; nothing converts between them.
 *
 * <p><b>Alliance.</b> Write every location once, as seen from the <b>blue</b> side, and use {@link
 * #forAlliance} to get the one for our alliance. Flipping turns or mirrors around {@link #CENTER},
 * so it works with either origin (with the center origin, a rotated flip is just a sign change).
 * Set {@link #SYMMETRY} each season.
 */
public final class Field {
  private Field() {}

  /** Where field (0, 0) is, and which way +x points. */
  public enum Origin {
    /**
     * The corner at the blue alliance wall (on the right as the blue drivers see it), +x toward the
     * red wall. FRC 2023 to 2026; AdvantageScope "Blue Wall".
     */
    BLUE_WALL,
    /**
     * The center of the field, +x toward the blue wall (away from the red wall). FRC 2027;
     * AdvantageScope "Center/Red (Systemcore)".
     */
    CENTER
  }

  /**
   * The origin of the robot pose, HOTVision, the field file and every location here. {@code
   * BLUE_WALL} while we use the 2026 field (WPILib alpha-8, the 2026 HOTVision); {@code CENTER}
   * once all of them move to 2027 coordinates.
   */
  public static final Origin ORIGIN = Origin.BLUE_WALL;

  /** How the red half of the field matches the blue half. */
  public enum Symmetry {
    /** Red's side is blue's side turned 180° around the center (2022, 2025, 2026). */
    ROTATED,
    /** Red's side is blue's side mirrored left to right across the center line (2023, 2024). */
    MIRRORED
  }

  /** This season's symmetry (2026 REBUILT: rotated). */
  public static final Symmetry SYMMETRY = Symmetry.ROTATED;

  /** The field file: tag poses and the field's size. */
  public static final org.wpilib.fields.Field LAYOUT =
      org.wpilib.fields.Field.loadField(VisionConstants.FIELD);

  /** Field length (wall to wall) and width, in meters. */
  public static final double LENGTH = LAYOUT.getFieldLength();

  public static final double WIDTH = LAYOUT.getFieldWidth();

  /** The center of the field: (0, 0) with the center origin. */
  public static final Translation2d CENTER =
      ORIGIN == Origin.CENTER ? Translation2d.ZERO : new Translation2d(LENGTH / 2, WIDTH / 2);

  /** Our alliance; red until the driver station says otherwise. */
  public static Alliance alliance() {
    return MatchState.getAlliance().orElse(Alliance.RED);
  }

  public static boolean isRed() {
    return alliance() == Alliance.RED;
  }

  /**
   * The field heading the driver sees as "forward": away from our alliance wall. With the blue wall
   * origin that's 0° for blue; with the center origin (+x toward blue) it's 0° for red.
   */
  public static Rotation2d driverForward() {
    Rotation2d blueForward = ORIGIN == Origin.CENTER ? Rotation2d.k180deg : Rotation2d.ZERO;
    return forAlliance(blueForward);
  }

  /** True if the point is on the field, or within {@code margin} meters outside its walls. */
  public static boolean isOnField(Translation2d p, double margin) {
    // The field's long side is along x with either origin.
    return Math.abs(p.getX() - CENTER.getX()) <= LENGTH / 2 + margin
        && Math.abs(p.getY() - CENTER.getY()) <= WIDTH / 2 + margin;
  }

  // ---------------------------------------------------------------- blue side to our side

  /** A blue-side position, for our alliance (flipped if we're red). */
  public static Translation2d forAlliance(Translation2d blue) {
    return isRed() ? flip(blue) : blue;
  }

  /** A blue-side heading, for our alliance (flipped if we're red). */
  public static Rotation2d forAlliance(Rotation2d blue) {
    return isRed() ? flip(blue) : blue;
  }

  /** A blue-side pose, for our alliance (flipped if we're red). */
  public static Pose2d forAlliance(Pose2d blue) {
    return isRed() ? flip(blue) : blue;
  }

  /** A blue-side 3D position (for example a goal with a height), for our alliance. */
  public static Translation3d forAlliance(Translation3d blue) {
    return isRed() ? flip(blue) : blue;
  }

  // ---------------------------------------------------------------- always flip

  /** The same spot on the other alliance's side. */
  public static Translation2d flip(Translation2d p) {
    double x = 2 * CENTER.getX() - p.getX();
    double y = SYMMETRY == Symmetry.ROTATED ? 2 * CENTER.getY() - p.getY() : p.getY();
    return new Translation2d(x, y);
  }

  /** The same heading on the other alliance's side. */
  public static Rotation2d flip(Rotation2d heading) {
    return SYMMETRY == Symmetry.ROTATED
        ? heading.plus(Rotation2d.k180deg)
        // Mirrored: x points the other way, y stays, so (cos, sin) becomes (-cos, sin).
        : new Rotation2d(-heading.getCos(), heading.getSin());
  }

  /** The same pose on the other alliance's side. */
  public static Pose2d flip(Pose2d pose) {
    return new Pose2d(flip(pose.getTranslation()), flip(pose.getRotation()));
  }

  /** The same 3D position on the other alliance's side (height unchanged). */
  public static Translation3d flip(Translation3d p) {
    Translation2d flat = flip(p.toTranslation2d());
    return new Translation3d(flat.getX(), flat.getY(), p.getZ());
  }
}
