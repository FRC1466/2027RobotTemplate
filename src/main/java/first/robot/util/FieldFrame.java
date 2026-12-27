package first.robot.util;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

/**
 * The robot code uses WPILib's 2027 field frame: the origin is the field center, +X points toward
 * the blue alliance wall, and zero heading faces blue. A blue robot facing the opposing alliance
 * has a heading of 180 degrees.
 *
 * <p>Tools that still use the older frame, with its origin at the blue corner and +X pointing away
 * from blue, must be converted where their data enters the robot code.
 */
public final class FieldFrame {
  private FieldFrame() {}

  /** Heading of a robot whose back is to the blue alliance wall. */
  public static final Rotation2d AWAY_FROM_BLUE = Rotation2d.k180deg;

  /** Converts a pose from the older blue-corner frame. */
  public static Pose3d fromBlueCorner(Pose3d pose, double fieldLength, double fieldWidth) {
    var blueCorner = new Pose3d(fieldLength / 2, fieldWidth / 2, 0, new Rotation3d(0, 0, Math.PI));
    return blueCorner.transformBy(new Transform3d(pose.getTranslation(), pose.getRotation()));
  }

  /** Converts a pose from the older blue-corner frame. */
  public static Pose2d fromBlueCorner(Pose2d pose, double fieldLength, double fieldWidth) {
    return new Pose2d(
        fieldLength / 2 - pose.getX(),
        fieldWidth / 2 - pose.getY(),
        pose.getRotation().plus(Rotation2d.k180deg));
  }

  /** True if the pose is on the field. */
  public static boolean onField(Pose3d pose, double fieldLength, double fieldWidth) {
    return Math.abs(pose.getX()) <= fieldLength / 2 && Math.abs(pose.getY()) <= fieldWidth / 2;
  }
}
