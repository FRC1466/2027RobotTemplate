package first.robot.auto;

import static org.wpilib.units.Units.Seconds;

import bline.commands.FollowPath;
import bline.field.FlippingUtil;
import bline.following.DriveType;
import bline.path.Path;
import first.robot.Constants;
import first.robot.opmode.CommandOpMode;
import first.robot.subsystems.drive.Drive;
import first.robot.util.LoggedTunableNumber;
import java.io.File;
import java.lang.reflect.Method;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashSet;
import java.util.List;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.controller.PIDController;
import org.wpilib.opmode.OpMode;
import org.wpilib.system.Filesystem;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/**
 * Builds an autonomous OpMode for every routine. Routines come from two places:
 *
 * <ul>
 *   <li>Java routines in {@link Autos#routines()}, built from {@link AutoPaths}.
 *   <li>Every path drawn in BLine Web and exported to {@code deploy/autos/paths/}, listed as
 *       "Drawn: name" with no code changes.
 * </ul>
 *
 * <p>Each routine is its own autonomous OpMode, picked in the Driver Station. The selection is a
 * logged Driver Station input. Replay finds it by name, so a renamed routine does not run when
 * replaying older logs.
 */
public final class AutoRoutines {
  /** Drawn paths have no routine of their own, so they get one whole-auto limit. */
  static final double DRAWN_PATH_TIMEOUT_SECONDS = 15;

  static final String DRAWN_PREFIX = "Drawn: ";
  private static final AutoRoutine DO_NOTHING = new AutoRoutine("Do Nothing", 1, auto -> {});

  /** Gradle entry point for checking every Java and drawn path without starting a robot. */
  public static void main(String[] args) {
    var autosDirectory = new File(args[0]);
    Path.setProjectDefaults(Path.loadProjectDefaults(autosDirectory));
    var errors = new ArrayList<String>();

    var names = new HashSet<String>(List.of(DO_NOTHING.name()));
    try {
      for (var routine : Autos.routines()) {
        if (!names.add(routine.name())) {
          errors.add("Duplicate routine name: " + routine.name());
        }
      }
    } catch (RuntimeException error) {
      errors.add("Autos.routines(): " + error.getMessage());
    }

    for (Method method : javaPathMethods()) {
      String label = "AutoPaths." + method.getName() + "()";
      try {
        checkPath((Path) method.invoke(null));
        System.out.println("Validated " + label);
      } catch (ReflectiveOperationException | RuntimeException error) {
        var cause = error.getCause() != null ? error.getCause() : error;
        errors.add(label + ": " + cause.getMessage());
      }
    }

    for (String name : drawnPathNames(autosDirectory)) {
      if (!names.add(DRAWN_PREFIX + name)) {
        errors.add("Duplicate routine name: " + DRAWN_PREFIX + name);
      }
      try {
        var path = DrawnPaths.load(autosDirectory, name);
        checkPath(path);
        if (path.getAuthoredStartPose().isEmpty()) {
          throw new IllegalArgumentException("A drawn auto must start with a waypoint");
        }
        System.out.println("Validated drawn path " + name + ".json");
      } catch (RuntimeException error) {
        errors.add(name + ".json: " + error.getMessage());
      }
    }

    errors.forEach(System.err::println);
    if (!errors.isEmpty()) {
      throw new IllegalStateException("Fix the autonomous paths listed above before continuing.");
    }
  }

  private static void checkPath(Path path) {
    if (!path.isValid()) {
      throw new IllegalArgumentException("Invalid path");
    }
  }

  private static List<Method> javaPathMethods() {
    return Arrays.stream(AutoPaths.class.getDeclaredMethods())
        .filter(m -> Modifier.isPublic(m.getModifiers()) && Modifier.isStatic(m.getModifiers()))
        .filter(m -> m.getParameterCount() == 0 && m.getReturnType() == Path.class)
        .sorted((a, b) -> a.getName().compareTo(b.getName()))
        .toList();
  }

  static List<String> drawnPathNames(File autosDirectory) {
    var files = new File(autosDirectory, "paths").listFiles((dir, name) -> name.endsWith(".json"));
    if (files == null) {
      return List.of();
    }
    return Arrays.stream(files)
        .map(file -> file.getName().substring(0, file.getName().length() - ".json".length()))
        .sorted()
        .toList();
  }

  @AutoLog
  static class AutoInputs {
    public boolean enabled;
    public boolean redAlliance;
  }

  private final Drive drive;
  private final AutoFieldOverlay overlay = new AutoFieldOverlay();
  private final File autosDirectory = new File(Filesystem.getDeployDirectory(), "autos");
  private final AutoInputsAutoLogged inputs = new AutoInputsAutoLogged();
  // Raising this lowers the fastest speed a path can stop from without overshoot. See AutoPaths.
  private final LoggedTunableNumber translationKp =
      new LoggedTunableNumber("BLine/TranslationKp", 2);
  private final LoggedTunableNumber rotationKp = new LoggedTunableNumber("BLine/RotationKp", 3);
  private final LoggedTunableNumber crossTrackKp =
      new LoggedTunableNumber("BLine/CrossTrackKp", 1.5);
  private final PIDController translationController = new PIDController(0, 0, 0);
  private final PIDController rotationController = new PIDController(0, 0, 0);
  private final PIDController crossTrackController = new PIDController(0, 0, 0);
  private final FollowPath.Builder follower;
  private final Alert fault = new Alert("AutonomousFault", "Autonomous stopped.", Level.HIGH);
  private final Alert configFault =
      new Alert("AutonomousConfig", "Autonomous paths unavailable.", Level.HIGH);
  private boolean pathFinished;
  private String lastStatus = "Idle";
  private final List<AutoRoutine> routines = new ArrayList<>();

  public AutoRoutines(Drive drive) {
    this.drive = drive;

    // Java paths use config.json's speed and tolerance defaults, the same as drawn paths.
    try {
      Path.setProjectDefaults(Path.loadProjectDefaults(autosDirectory));
    } catch (RuntimeException error) {
      configFault.setText("Could not load autos/config.json: " + error.getMessage());
      configFault.set(true);
    }

    routines.add(DO_NOTHING);
    routines.addAll(Autos.routines());
    for (String name : drawnPathNames(autosDirectory)) {
      routines.add(
          new AutoRoutine(
              DRAWN_PREFIX + name, DRAWN_PATH_TIMEOUT_SECONDS, auto -> auto.followDrawn(name)));
    }
    Autos.registerEvents();

    // BLine flips x to fieldSizeX - x. With the origin at the field center that must be -x, so the
    // sizes are zero here, not the field's dimensions.
    FlippingUtil.fieldSizeX = 0;
    FlippingUtil.fieldSizeY = 0;
    FlippingUtil.symmetryType = FlippingUtil.FieldSymmetry.kRotational;
    follower =
        new FollowPath.Builder(
                DriveType.SWERVE,
                drive,
                drive::getPose,
                drive::setAutoStartPose,
                drive::getChassisVelocities,
                drive::runVelocity,
                translationController,
                rotationController,
                crossTrackController)
            .withShouldFlip(() -> inputs.redAlliance);

    FollowPath.setPoseLoggingConsumer(
        entry -> Logger.recordOutput(entry.getFirst(), entry.getSecond()));
    FollowPath.setTranslationListLoggingConsumer(
        entry -> Logger.recordOutput(entry.getFirst(), entry.getSecond()));
    FollowPath.setDoubleLoggingConsumer(
        entry -> Logger.recordOutput(entry.getFirst(), entry.getSecond()));
    FollowPath.setBooleanLoggingConsumer(
        entry -> {
          Logger.recordOutput(entry.getFirst(), entry.getSecond());
          if (entry.getFirst().equals("FollowPath/finished")) {
            pathFinished = entry.getSecond();
          }
        });
    overlay.clear();
    // Give the dashboard something to show before the first auto runs.
    Logger.recordOutput("Auto/Selected", "None yet");
    Logger.recordOutput("Auto/Segment", "None yet");
    Logger.recordOutput("Auto/ElapsedSeconds", 0.0);
    status("Idle");
  }

  public boolean updateInputs() {
    if (Constants.currentMode != Constants.Mode.REPLAY) {
      inputs.enabled = RobotState.isAutonomousEnabled();
      inputs.redAlliance = MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED;
    }
    Logger.processInputs("Auto/Mode", inputs);
    return inputs.enabled;
  }

  /** The Driver Station heading a routine is listed under. */
  public static String group(AutoRoutine routine) {
    if (routine == DO_NOTHING) return "";
    return routine.name().startsWith(DRAWN_PREFIX) ? "Drawn" : "Java";
  }

  /** The OpMode that runs one routine. */
  public OpMode opMode(AutoRoutine routine) {
    return new CommandOpMode() {
      @Override
      protected Command command() {
        fault.set(false);
        overlay.clear();
        Logger.recordOutput("Auto/Selected", routine.name());
        Logger.recordOutput("Auto/Segment", "");
        return run(routine);
      }

      @Override
      public void end() {
        super.end();
        FollowPath.clearPendingEventTriggers();
        overlay.clear();
      }
    };
  }

  /** The Driver Station only reports the autonomous selection while it is in autonomous mode. */
  public String selectedName() {
    if (!RobotState.isAutonomous()) return "Set Driver Station to autonomous to check";
    String name = RobotState.getOpMode();
    return name.isEmpty() ? "None: pick an auto OpMode" : name;
  }

  /** Applies the BLine gains. */
  public void periodic() {
    translationController.setP(Math.max(0, translationKp.get()));
    rotationController.setP(Math.max(0, rotationKp.get()));
    crossTrackController.setP(Math.max(0, crossTrackKp.get()));
    Logger.recordOutput("Auto/Tuning/TranslationKp", translationController.getP());
    Logger.recordOutput("Auto/Tuning/RotationKp", rotationController.getP());
    Logger.recordOutput("Auto/Tuning/CrossTrackKp", crossTrackController.getP());
  }

  Command run(AutoRoutine routine) {
    var context = new AutoContext[1];
    var finishedSteps = new boolean[1];
    var steps =
        Command.noRequirements(
                co -> {
                  overlay.clear();
                  var auto =
                      new AutoContext(
                          co,
                          overlay,
                          follower,
                          autosDirectory,
                          () -> pathFinished,
                          () -> pathFinished = false,
                          () -> inputs.redAlliance,
                          drive::setAutoStartPose);
                  context[0] = auto;
                  try {
                    routine.body().run(auto);
                  } catch (RuntimeException error) {
                    auto.fail(error.getClass().getSimpleName() + ": " + error.getMessage());
                  }
                  finishedSteps[0] = true;
                })
            .named(routine.name() + " Steps");

    return Command.noRequirements(
            co -> {
              double startTime = Timer.getTimestamp();
              status("Running");
              co.await(steps.withTimeout(Seconds.of(routine.timeoutSeconds())));
              Logger.recordOutput("Auto/FinalPose", drive.getPose());
              Logger.recordOutput("Auto/ElapsedSeconds", Timer.getTimestamp() - startTime);
              String failure = context[0] == null ? null : context[0].failure();
              if (failure != null) {
                fail(failure);
              } else if (!finishedSteps[0]) {
                fail("Timed out after " + routine.timeoutSeconds() + " s: " + routine.name());
              } else {
                status("Completed");
              }
            })
        .whenCanceled(() -> status("Interrupted"))
        .whenExited(drive::neutral)
        .named(routine.name());
  }

  private void status(String value) {
    lastStatus = value;
    Logger.recordOutput("Auto/Status", value);
  }

  String lastStatus() {
    return lastStatus;
  }

  /** Every routine in Driver Station order, starting with Do Nothing. */
  public List<AutoRoutine> routines() {
    return routines;
  }

  private void fail(String message) {
    status(message);
    fault.setText(message);
    fault.set(true);
    drive.neutral();
  }
}
