package first.robot;

import first.robot.auto.AutoRoutines;
import first.robot.generated.TunerConstants;
import first.robot.subsystems.Choreographer;
import first.robot.subsystems.Choreographer.State;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.GyroIO;
import first.robot.subsystems.drive.GyroIOPigeon2;
import first.robot.subsystems.drive.ModuleIO;
import first.robot.subsystems.drive.ModuleIOSim;
import first.robot.subsystems.drive.ModuleIOTalonFX;
import first.robot.subsystems.example.BenchProfile;
import first.robot.subsystems.example.MechanismBench;
import first.robot.subsystems.vision.Vision;
import first.robot.subsystems.vision.VisionConstants;
import first.robot.subsystems.vision.VisionIO;
import first.robot.subsystems.vision.VisionIOPhotonVision;
import first.robot.subsystems.vision.VisionIOPhotonVisionSim;
import first.robot.util.FullSubsystem;
import java.util.Arrays;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/** Wires up subsystems, their IO, driver controls, and autonomous routines. */
public final class RobotContainer {
  private final Drive drive;
  private final MechanismBench bench;
  private final String benchError;
  private final RobotReadiness readiness = new RobotReadiness();
  private final DriveControls controls;
  private final AutoRoutines autos;
  private final Vision vision;
  private final Choreographer choreographer;
  private final List<FullSubsystem> subsystems;
  private final Alert configurationAlert =
      new Alert(
          "SwerveConfig",
          "Swerve hardware disabled. Verify the Tuner constants before enabling.",
          Level.HIGH);

  public RobotContainer() {
    this(Constants.BENCH_AXIS, Constants.REAL_BENCH_PROFILE);
  }

  RobotContainer(BenchProfile.Axis benchAxis, BenchProfile realBenchProfile) {
    if (benchAxis != null) {
      drive = null;
      controls = null;
      autos = null;
      vision = null;
      choreographer = null;
      MechanismBench selected = null;
      String error = null;
      try {
        if (Constants.currentMode == Constants.Mode.REAL) {
          Constants.validateBenchProfile(benchAxis, realBenchProfile);
        }
        selected = MechanismBench.create(benchAxis, realBenchProfile, Constants.currentMode);
      } catch (IllegalArgumentException invalidProfile) {
        error = invalidProfile.getMessage();
        configurationAlert.setText(error);
        configurationAlert.set(true);
      }
      bench = selected;
      benchError = error;
      subsystems = selected == null ? List.of() : List.of(selected);
      Logger.recordOutput("Drive/Configured", false);
      return;
    }
    bench = null;
    benchError = null;
    drive =
        switch (Constants.currentMode) {
          case REAL ->
              Constants.ENABLE_REAL_DRIVE
                  ? new Drive(
                      new GyroIOPigeon2(),
                      new ModuleIOTalonFX(TunerConstants.FrontLeft),
                      new ModuleIOTalonFX(TunerConstants.FrontRight),
                      new ModuleIOTalonFX(TunerConstants.BackLeft),
                      new ModuleIOTalonFX(TunerConstants.BackRight))
                  : null;
          case SIM ->
              new Drive(
                  new GyroIO() {},
                  new ModuleIOSim(TunerConstants.FrontLeft),
                  new ModuleIOSim(TunerConstants.FrontRight),
                  new ModuleIOSim(TunerConstants.BackLeft),
                  new ModuleIOSim(TunerConstants.BackRight));
          case REPLAY ->
              new Drive(
                  new GyroIO() {},
                  new ModuleIO() {},
                  new ModuleIO() {},
                  new ModuleIO() {},
                  new ModuleIO() {});
        };
    configurationAlert.set(drive == null);
    Logger.recordOutput("Drive/Configured", drive != null);
    controls = drive == null ? null : new DriveControls(drive);
    autos = drive == null ? null : new AutoRoutines(drive);
    vision = drive == null ? null : createVision(drive);
    choreographer = drive == null ? null : new Choreographer(drive);
    subsystems = drive == null ? List.of() : List.of(drive);
  }

  private static Vision createVision(Drive drive) {
    VisionIO[] cameras =
        switch (Constants.currentMode) {
          case REAL ->
              VisionConstants.REAL_CAMERAS.stream()
                  .map(camera -> new VisionIOPhotonVision(camera.name(), camera.robotToCamera()))
                  .toArray(VisionIO[]::new);
          case SIM -> {
            var camera = VisionConstants.SIM_CAMERA;
            yield new VisionIO[] {
              new VisionIOPhotonVisionSim(camera.name(), camera.robotToCamera(), drive::getSimPose)
            };
          }
          case REPLAY -> {
            var replayCameras = new VisionIO[Math.max(1, VisionConstants.REAL_CAMERAS.size())];
            Arrays.setAll(replayCameras, index -> new VisionIO() {});
            yield replayCameras;
          }
        };
    return new Vision(drive::addVisionMeasurement, cameras);
  }

  void periodic() {
    subsystems.forEach(FullSubsystem::periodic);
    if (drive != null) {
      vision.periodic();
      controls.updateInputs();
      State state =
          choreographer.periodic(
              autos.updateInputs(),
              controls.teleopEnabled(),
              controls.testEnabled(),
              controls.connected());
      autos.periodic(state == State.AUTONOMOUS);
      controls.periodic(state);
    }
    readiness.update(drive, controls, vision, autos, bench, benchError);
  }

  void periodicAfterScheduler() {
    if (choreographer != null) {
      choreographer.enforceOutputInterlocks();
      controls.characterize(choreographer.canCharacterize());
    }
    subsystems.forEach(FullSubsystem::periodicAfterScheduler);
  }
}
