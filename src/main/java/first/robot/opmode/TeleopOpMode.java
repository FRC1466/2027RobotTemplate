package first.robot.opmode;

import first.robot.DriveControls;
import first.robot.subsystems.drive.Drive;
import org.wpilib.command3.Command;

/** Driver control. Add teleop default commands and button bindings here. */
public final class TeleopOpMode extends CommandOpMode {
  public static final String NAME = "Teleop";

  private final Drive drive;
  private final DriveControls controls;

  public TeleopOpMode(Drive drive, DriveControls controls) {
    this.drive = drive;
    this.controls = controls;
  }

  @Override
  protected Command command() {
    return Command.noRequirements(
            co -> {
              drive.setDefaultCommand(controls.driveWithSticks());
              controls.xLockButton().whileTrue(drive.xLock());
              controls.zeroHeadingButton().onTrue(controls.zeroHeading());
              co.park();
            })
        .whenExited(drive::neutral)
        .named(NAME);
  }
}
