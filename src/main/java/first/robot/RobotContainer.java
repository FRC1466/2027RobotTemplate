package first.robot;

import first.robot.auto.AutoRoutines;
import first.robot.generated.TunerConstants;
import first.robot.opmode.DriveCalibrationOpMode;
import first.robot.opmode.TeleopOpMode;
import first.robot.subsystems.Choreographer;
import first.robot.subsystems.Choreographer.State;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.DriveCharacterization;
import first.robot.subsystems.drive.GyroIOBlank;
import first.robot.subsystems.drive.GyroIOPigeon2;
import first.robot.subsystems.drive.ModuleIOBlank;
import first.robot.subsystems.drive.ModuleIOSim;
import first.robot.subsystems.drive.ModuleIOTalonFX;
import first.robot.subsystems.vision.Vision;
import first.robot.subsystems.vision.VisionConstants;
import first.robot.subsystems.vision.VisionIO;
import first.robot.subsystems.vision.VisionIOBlank;
import first.robot.subsystems.vision.VisionIOPhotonVision;
import first.robot.subsystems.vision.VisionIOPhotonVisionSim;
import first.robot.util.FullSubsystem;
import java.util.Arrays;
import java.util.List;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/** Wires up subsystems, their IO, driver controls, and the OpModes the Driver Station lists. */
public final class RobotContainer implements RobotLoop {
  private final Drive drive;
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

  public RobotContainer(LoggedOpModeRobot robot) {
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
                  new GyroIOBlank(),
                  new ModuleIOSim(TunerConstants.FrontLeft),
                  new ModuleIOSim(TunerConstants.FrontRight),
                  new ModuleIOSim(TunerConstants.BackLeft),
                  new ModuleIOSim(TunerConstants.BackRight));
          case REPLAY ->
              new Drive(
                  new GyroIOBlank(),
                  new ModuleIOBlank(),
                  new ModuleIOBlank(),
                  new ModuleIOBlank(),
                  new ModuleIOBlank());
        };
    configurationAlert.set(drive == null);
    Logger.recordOutput("Drive/Configured", drive != null);
    controls = drive == null ? null : new DriveControls(drive);
    autos = drive == null ? null : new AutoRoutines(drive);
    vision = drive == null ? null : createVision(drive);
    choreographer = drive == null ? null : new Choreographer(drive);
    subsystems = drive == null ? List.of() : List.of(drive);
    if (drive != null) {
      addOpModes(robot);
    }
  }

  /** Every OpMode in the Driver Station list. An unconfigured drive lists none. */
  private void addOpModes(LoggedOpModeRobot robot) {
    robot.addOpMode(
        RobotMode.TELEOPERATED, TeleopOpMode.NAME, () -> new TeleopOpMode(drive, controls));
    var characterization = new DriveCharacterization(drive);
    robot.addOpMode(
        RobotMode.UTILITY,
        DriveCalibrationOpMode.NAME,
        () -> new DriveCalibrationOpMode(drive, controls, characterization));
    for (var routine : autos.routines()) {
      robot.addOpMode(
          RobotMode.AUTONOMOUS,
          routine.name(),
          AutoRoutines.group(routine),
          () -> autos.opMode(routine));
    }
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
            Arrays.setAll(replayCameras, index -> new VisionIOBlank());
            yield replayCameras;
          }
        };
    return new Vision(drive::addVisionMeasurement, cameras);
  }

  @Override
  public void periodic() {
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
      autos.periodic();
      if (state == State.AUTONOMOUS) {
        controls.resetHeading();
      }
    }
    readiness.update(drive, controls, vision, autos);
  }

  @Override
  public void periodicAfterScheduler() {
    if (choreographer != null) {
      choreographer.enforceOutputInterlocks();
    }
    subsystems.forEach(FullSubsystem::periodicAfterScheduler);
  }
}
