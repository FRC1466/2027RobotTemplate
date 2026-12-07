package first.robot.auto;

import bline.field.FlippingUtil;
import bline.path.Path;
import bline.path.Path.Waypoint;
import java.util.ArrayList;
import java.util.IdentityHashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/** AdvantageScope field objects for one autonomous routine's route. */
final class AutoFieldOverlay {
  private static final String GHOST_LOG_PREFIX = "Auto/MechanismGoals/";

  private record GhostGroup(List<Pose3d> components, List<Pose2d> fieldPoses) {}

  private final List<Path> started = new ArrayList<>();
  private final Map<Path, List<WaypointGhost>> ghostsByPath = new IdentityHashMap<>();
  private List<Path> upcoming = List.of();
  private Set<String> visibleGhosts = Set.of();

  void previewGhosts(boolean redAlliance, Path path, WaypointGhost... ghosts) {
    ghostsByPath.put(path, List.of(ghosts));
    publish(redAlliance);
  }

  void previewRemaining(boolean redAlliance, Path... paths) {
    upcoming = List.of(paths);
    publish(redAlliance);
  }

  void follow(boolean redAlliance, Path path) {
    started.add(path);
    upcoming =
        !upcoming.isEmpty() && upcoming.getFirst() == path
            ? upcoming.subList(1, upcoming.size())
            : List.of();
    publish(redAlliance);
  }

  private void publish(boolean redAlliance) {
    var route = new ArrayList<>(started);
    route.addAll(upcoming);
    var points = new ArrayList<Translation2d>();
    var ghosts = new LinkedHashMap<String, GhostGroup>();
    var warnings = new ArrayList<String>();
    for (var path : route) {
      appendPath(points, path, redAlliance);
      var annotations = ghostsByPath.get(path);
      if (annotations != null && !annotations.isEmpty()) {
        appendGhosts(ghosts, warnings, path, annotations, redAlliance);
      }
    }
    recordPath(points.toArray(Translation2d[]::new));
    recordGhosts(ghosts, String.join(". ", warnings));
  }

  private static void appendGhosts(
      Map<String, GhostGroup> ghosts,
      List<String> warnings,
      Path path,
      List<WaypointGhost> annotations,
      boolean redAlliance) {
    var waypoints =
        path.getPathElements().stream()
            .filter(Waypoint.class::isInstance)
            .map(Waypoint.class::cast)
            .toList();
    for (var annotation : annotations) {
      int index =
          annotation.waypointIndex() == WaypointGhost.LAST
              ? waypoints.size() - 1
              : annotation.waypointIndex();
      if (index < 0 || index >= waypoints.size()) {
        warnings.add(annotation.name() + " refers to a waypoint outside its path");
        continue;
      }
      var group =
          ghosts.computeIfAbsent(
              annotation.name(),
              name -> new GhostGroup(annotation.componentPoses(), new ArrayList<>()));
      if (!group.components().equals(annotation.componentPoses())) {
        warnings.add(annotation.name() + " has conflicting component poses");
        continue;
      }
      var waypoint = waypoints.get(index);
      var authoredPose =
          new Pose2d(
              waypoint.translationTarget().translation(), waypoint.rotationTarget().rotation());
      var fieldPose = redAlliance ? FlippingUtil.flipFieldPose(authoredPose) : authoredPose;
      if (!group.fieldPoses().contains(fieldPose)) {
        group.fieldPoses().add(fieldPose);
      }
    }
  }

  private void recordGhosts(Map<String, GhostGroup> ghosts, String warning) {
    for (var name : visibleGhosts) {
      if (!ghosts.containsKey(name)) {
        Logger.recordOutput(GHOST_LOG_PREFIX + name + "/RobotPoses", new Pose2d[0]);
      }
    }
    ghosts.forEach(
        (name, group) -> {
          String key = GHOST_LOG_PREFIX + name;
          Logger.recordOutput(key + "/RobotPoses", group.fieldPoses().toArray(Pose2d[]::new));
          Logger.recordOutput(key + "/ComponentPoses", group.components().toArray(Pose3d[]::new));
        });
    visibleGhosts = Set.copyOf(ghosts.keySet());
    Logger.recordOutput("Auto/MechanismGoalWarning", warning);
  }

  private static void appendPath(List<Translation2d> points, Path path, boolean redAlliance) {
    boolean first = true;
    for (var point : path.getTranslations()) {
      var fieldPoint = redAlliance ? FlippingUtil.flipFieldPosition(point) : point;
      // Adjacent legs usually share a waypoint. Draw one marker at that joint.
      if (!first || points.isEmpty() || points.getLast().getDistance(fieldPoint) > 1e-9) {
        points.add(fieldPoint);
      }
      first = false;
    }
  }

  private static void recordPath(Translation2d[] points) {
    Logger.recordOutput("Auto/Path", points);
    Logger.recordOutput("Auto/Waypoints", waypointArrows(points));
  }

  void clear() {
    started.clear();
    upcoming = List.of();
    ghostsByPath.clear();
    recordPath(new Translation2d[0]);
    recordGhosts(Map.of(), "");
  }

  private static Pose2d[] waypointArrows(Translation2d[] points) {
    var arrows = new Pose2d[points.length];
    var direction = Rotation2d.ZERO;
    // Use the outgoing leg at each point, and the last travel direction at the endpoint.
    for (int i = 0; i < points.length; i++) {
      if (i + 1 < points.length) {
        direction = points[i + 1].minus(points[i]).getAngle().orElse(direction);
      }
      arrows[i] = new Pose2d(points[i], direction);
    }
    return arrows;
  }
}
