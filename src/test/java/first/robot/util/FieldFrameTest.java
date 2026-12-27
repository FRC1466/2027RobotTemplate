package first.robot.util;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;

class FieldFrameTest {
  private static final double LENGTH = 16;
  private static final double WIDTH = 8;

  @Test
  void convertsBlueCornerPoses() {
    var pose2d =
        FieldFrame.fromBlueCorner(new Pose2d(2, 1, Rotation2d.fromDegrees(30)), LENGTH, WIDTH);
    var pose3d =
        FieldFrame.fromBlueCorner(
            new Pose3d(2, 1, 0.5, new Rotation3d(0, 0.2, Math.toRadians(30))), LENGTH, WIDTH);
    for (var pose : new Pose2d[] {pose2d, pose3d.toPose2d()}) {
      assertEquals(6, pose.getX(), 1e-9);
      assertEquals(3, pose.getY(), 1e-9);
      assertEquals(-150, pose.getRotation().getDegrees(), 1e-9);
    }
    assertEquals(0.5, pose3d.getZ(), 1e-9);
    assertEquals(0.2, pose3d.getRotation().getY(), 1e-9);
  }

  @Test
  void acceptsEveryQuadrantAndRejectsOffField() {
    for (double x : new double[] {-7.9, 7.9}) {
      for (double y : new double[] {-3.9, 3.9}) {
        assertTrue(FieldFrame.onField(new Pose3d(x, y, 0, Rotation3d.ZERO), LENGTH, WIDTH));
      }
    }
    assertFalse(FieldFrame.onField(new Pose3d(8.1, 0, 0, Rotation3d.ZERO), LENGTH, WIDTH));
    assertFalse(FieldFrame.onField(new Pose3d(0, -4.1, 0, Rotation3d.ZERO), LENGTH, WIDTH));
  }
}
