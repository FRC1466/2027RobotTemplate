package first.robot.auto;

import bline.path.Path;
import bline.path.Path.RotationTarget;
import bline.path.Path.TranslationTarget;
import bline.path.Path.Waypoint;
import first.robot.subsystems.vision.VisionConstants;
import first.robot.util.FieldFrame;
import java.io.File;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Loads paths drawn in BLine Web. Its files use the older blue-corner coordinates, so they are
 * converted to {@link FieldFrame} here. Remove the conversion when BLine Web saves center-origin
 * coordinates, or every drawn path will be converted twice.
 */
final class DrawnPaths {
  private DrawnPaths() {}

  static Path load(File autosDirectory, String name) {
    var path = new Path(autosDirectory, name);
    var elements = path.getPathElements();
    for (int i = 0; i < elements.size(); i++) {
      var element = elements.get(i);
      if (element instanceof Waypoint waypoint) {
        path.setElement(
            i,
            new Waypoint(
                convert(waypoint.translationTarget()), convert(waypoint.rotationTarget())));
      } else if (element instanceof TranslationTarget target) {
        path.setElement(i, convert(target));
      } else if (element instanceof RotationTarget target) {
        path.setElement(i, convert(target));
      }
    }
    return path;
  }

  private static TranslationTarget convert(TranslationTarget target) {
    return new TranslationTarget(
        convert(new Pose2d(target.translation(), Rotation2d.ZERO)).getTranslation(),
        target.intermediateHandoffRadiusMeters(),
        target.handoffMode());
  }

  private static RotationTarget convert(RotationTarget target) {
    return new RotationTarget(
        convert(new Pose2d(Translation2d.ZERO, target.rotation())).getRotation(),
        target.t_ratio(),
        target.profiledRotation());
  }

  private static Pose2d convert(Pose2d pose) {
    var field = VisionConstants.aprilTagLayout;
    return FieldFrame.fromBlueCorner(pose, field.getFieldLength(), field.getFieldWidth());
  }
}
