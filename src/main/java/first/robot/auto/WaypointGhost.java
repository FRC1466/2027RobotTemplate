package first.robot.auto;

import java.util.List;
import org.wpilib.math.geometry.Pose3d;

/**
 * A named mechanism pose to display at a BLine waypoint. The component poses are robot-relative and
 * ordered to match the AdvantageScope robot model.
 */
public record WaypointGhost(int waypointIndex, String name, List<Pose3d> componentPoses) {
  static final int LAST = -1;

  public WaypointGhost {
    if (waypointIndex < LAST) {
      throw new IllegalArgumentException("Invalid waypoint index: " + waypointIndex);
    }
    if (name == null || name.isBlank() || name.contains("/")) {
      throw new IllegalArgumentException("Use a nonempty ghost name without '/'");
    }
    componentPoses = List.copyOf(componentPoses);
  }

  /** Indices count authored BLine waypoints from zero. */
  public WaypointGhost(int waypointIndex, String name, Pose3d... componentPoses) {
    this(waypointIndex, name, List.of(componentPoses));
  }

  /** Displays the ghost at the last authored waypoint. */
  public static WaypointGhost end(String name, Pose3d... componentPoses) {
    return new WaypointGhost(LAST, name, componentPoses);
  }
}
