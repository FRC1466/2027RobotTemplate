package first.robot.opmode;

import first.robot.DriveControls;
import first.robot.Robot;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.DriveCharacterization;
import org.wpilib.command3.Command;
import org.wpilib.opmode.Utility;

/** Utility OpMode for the held-button swerve tests. See Swerve characterization in the README. */
@Utility(name = DriveCalibrationOpMode.NAME)
public final class DriveCalibrationOpMode extends CommandOpMode {
  public static final String NAME = "Drive Calibration";

  private final Drive drive;
  private final DriveControls controls;
  private final DriveCharacterization characterization;

  public DriveCalibrationOpMode(Robot robot) {
    drive = robot.drive;
    controls = robot.controls;
    characterization = robot.characterization;
  }

  @Override
  protected Command command() {
    return drive
        .runRepeatedly(
            () ->
                characterization.periodic(
                    controls.connected(), controls.wheelRadiusTest(), controls.feedforwardTest()))
        .whenExited(
            () -> {
              characterization.periodic(false, false, false);
              drive.neutral();
            })
        .named(NAME);
  }
}
