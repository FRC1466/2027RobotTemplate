package first.robot;

import first.robot.subsystems.drive.Drive;
import first.robot.util.FieldFrame;
import java.util.function.BooleanSupplier;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.MathUtil;

/** Logged gamepad inputs and the driver commands built from them. */
public final class DriveControls {
  private static final double DEADBAND = 0.10;
  private final Drive drive;
  private final Gamepad controller = new Gamepad(0);
  private final DriverInputsAutoLogged inputs = new DriverInputsAutoLogged();
  private Rotation2d driverHeadingOffset = FieldFrame.AWAY_FROM_BLUE;

  @AutoLog
  static class DriverInputs {
    public boolean teleopEnabled;
    public boolean testEnabled;
    public boolean connected;
    public double forward;
    public double left;
    public double rotation;
    public boolean xLock;
    public boolean zeroHeading;
    public boolean wheelRadiusTest;
    public boolean feedforwardTest;
  }

  public DriveControls(Drive drive) {
    this.drive = drive;
    controller.setLeftXDeadband(0);
    controller.setLeftYDeadband(0);
    controller.setRightXDeadband(0);
  }

  void updateInputs() {
    if (Constants.currentMode != Constants.Mode.REPLAY) {
      inputs.teleopEnabled = RobotState.isTeleopEnabled();
      inputs.testEnabled = RobotState.isUtilityEnabled();
      inputs.connected = controller.isConnected();
      if (inputs.connected) {
        inputs.forward = -controller.getLeftY();
        inputs.left = -controller.getLeftX();
        inputs.rotation = -controller.getRightX();
        inputs.xLock = controller.getFaceLeftButton();
        inputs.zeroHeading = controller.getBackButton();
        inputs.wheelRadiusTest = controller.getLeftBumperButton();
        inputs.feedforwardTest = controller.getRightBumperButton();
      } else {
        inputs.forward = 0;
        inputs.left = 0;
        inputs.rotation = 0;
        inputs.xLock = false;
        inputs.zeroHeading = false;
        inputs.wheelRadiusTest = false;
        inputs.feedforwardTest = false;
      }
    }
    Logger.processInputs("Drive/Driver", inputs);
  }

  boolean teleopEnabled() {
    return inputs.teleopEnabled;
  }

  public boolean connected() {
    return inputs.connected;
  }

  boolean testEnabled() {
    return inputs.testEnabled;
  }

  public boolean wheelRadiusTest() {
    return inputs.wheelRadiusTest;
  }

  public boolean feedforwardTest() {
    return inputs.feedforwardTest;
  }

  /** X-lock button. Create it inside a command so its bindings end with that command. */
  public Trigger xLockButton() {
    return freshPress(() -> inputs.xLock);
  }

  /** Zero-heading button. Create it inside a command so its bindings end with that command. */
  public Trigger zeroHeadingButton() {
    return freshPress(() -> inputs.zeroHeading);
  }

  /**
   * A button that must be seen released before it counts as pressed. A button held while enabling
   * or while the controller reconnects does nothing until it is pressed again.
   */
  private Trigger freshPress(BooleanSupplier button) {
    var released = new boolean[1];
    return new Trigger(
        () -> {
          if (!inputs.connected) {
            released[0] = false;
          } else if (!button.getAsBoolean()) {
            released[0] = true;
          }
          return released[0] && button.getAsBoolean();
        });
  }

  /** Makes the current heading the driver's forward direction. */
  public Command zeroHeading() {
    return Command.noRequirements(co -> driverHeadingOffset = drive.getRotation())
        .named("Zero Driver Heading");
  }

  /** Makes away from the blue wall the driver's forward direction, as every auto start assumes. */
  void resetHeading() {
    driverHeadingOffset = FieldFrame.AWAY_FROM_BLUE;
  }

  /** Field-relative driving. Lowest priority, so any other drive command interrupts it. */
  public Command driveWithSticks() {
    return drive
        .runRepeatedly(
            () -> {
              var fieldRelative =
                  new ChassisVelocities(
                      shape(inputs.forward) * drive.getMaxLinearSpeedMetersPerSec(),
                      shape(inputs.left) * drive.getMaxLinearSpeedMetersPerSec(),
                      shape(inputs.rotation) * drive.getMaxAngularSpeedRadPerSec());
              drive.runVelocity(
                  fieldRelative.toRobotRelative(drive.getRotation().minus(driverHeadingOffset)));
            })
        .withPriority(Command.LOWEST_PRIORITY)
        .named("Drive With Sticks");
  }

  private static double shape(double value) {
    double scaled = MathUtil.applyDeadband(value, DEADBAND);
    return Math.copySign(scaled * scaled, scaled);
  }
}
