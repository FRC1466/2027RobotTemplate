package first.robot.auto;

import bline.path.Path;
import bline.path.Path.EventTrigger;
import bline.path.Path.PathConstraints;
import bline.path.Path.RotationTarget;
import bline.path.Path.TranslationTarget;
import bline.path.Path.Waypoint;
import first.robot.util.FieldFrame;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Paths defined in Java. Coordinates are meters from the field center, with +X toward the blue
 * alliance wall and +Y to the left when facing blue. Write paths for blue; BLine flips them for
 * red. A blue robot facing the other alliance has a heading of 180 degrees. Speeds, accelerations,
 * and end tolerances default to {@code deploy/autos/config.json}. Override them for one path with
 * {@link PathConstraints}.
 *
 * <p>Add each path as a {@code public static Path name()} method with no parameters. The build's
 * {@code validateAutos} task finds and checks every such method automatically.
 *
 * <p>Element reference:
 *
 * <ul>
 *   <li>{@link Waypoint} - drive to a position and end at a heading. Start a routine's first path
 *       with one, because it sets the starting pose.
 *   <li>{@link TranslationTarget} - pass through a position without a heading goal.
 *   <li>{@link RotationTarget} - reach a heading partway (0 to 1) along the current segment.
 *   <li>{@link EventTrigger} - run a registered event partway along the current segment. See {@link
 *       Autos#registerEvents}.
 * </ul>
 *
 * <p>Tuning a path's speed:
 *
 * <ul>
 *   <li>BLine commands speed = translation kP x remaining distance, then limits acceleration. The
 *       robot stops at the end without overshoot only if max velocity {@literal <=} 2 x max
 *       acceleration / kP, with kP from {@code BLine/TranslationKp} in {@link AutoRoutines}. The
 *       {@code config.json} defaults meet this: 0.8 m/s {@literal <=} 2 x 1.0 / 2 = 1.0 m/s. Change
 *       velocity, acceleration, and kP together, and recheck each path that sets its own
 *       constraints.
 *   <li>A nonzero {@code setMinVelocityMetersPerSec} that covers a path's last element makes BLine
 *       pass through the end at that speed instead of stopping, a rolling handoff into the next
 *       path. Leave it unset on any path that should stop.
 *   <li>BLine slows only for the final stop, not for corners between points. Wrap a fast path with
 *       a sharp corner in {@link PathCorners#limit} to cap the speed into that corner.
 * </ul>
 */
public final class AutoPaths {
  private AutoPaths() {}

  /** Blue-side practice start shared by the starter paths. */
  private static final double START_X = 6.0;

  private static final double START_Y = 0.0;

  public static Path drive1Meter() {
    return new Path(
        new Waypoint(START_X, START_Y, FieldFrame.AWAY_FROM_BLUE),
        new Waypoint(START_X - 1, START_Y, FieldFrame.AWAY_FROM_BLUE));
  }

  public static Path strafe1Meter() {
    return new Path(
        new Waypoint(START_X, START_Y, FieldFrame.AWAY_FROM_BLUE),
        new Waypoint(START_X, START_Y - 1, FieldFrame.AWAY_FROM_BLUE));
  }

  public static Path turn90Degrees() {
    return new Path(
        new Waypoint(START_X, START_Y, FieldFrame.AWAY_FROM_BLUE),
        new Waypoint(START_X, START_Y, Rotation2d.CW_90DEG));
  }

  /** Return leg for the out-and-back example. Starts where {@link #drive1Meter()} ends. */
  public static Path driveBack1Meter() {
    return new Path(
        new PathConstraints().setMaxVelocityMetersPerSec(0.5),
        new Waypoint(START_X - 1, START_Y, FieldFrame.AWAY_FROM_BLUE),
        new Waypoint(START_X, START_Y, FieldFrame.AWAY_FROM_BLUE));
  }
}
