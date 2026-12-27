package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.opmode.TeleopOpMode;
import first.robot.subsystems.drive.Drive;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.GamepadSim;

/** Teleop bindings across disable, re-enable, and controller loss. */
class TeleopOpModeTest {
  private static final String STICKS = "Drive With Sticks";
  private static final String X_LOCK = "X-Lock";

  private static final Scheduler scheduler = Scheduler.getDefault();
  private static Drive drive;
  private static DriveControls controls;
  private static GamepadSim gamepad;
  private static long opModeId;

  private TeleopOpMode opMode;

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize());
    RobotState.observeUserProgramStarting(); // OpModes read as 0 before this.
    drive = SimDrive.get();
    controls = new DriveControls(drive);
    gamepad = new GamepadSim(0);
    opModeId = RobotState.addOpMode(RobotMode.TELEOPERATED, "Teleop Test");
  }

  @BeforeEach
  void select() {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setOpMode(opModeId);
    connect(true);
    gamepad.setFaceLeftButton(false);
  }

  @AfterEach
  void deselect() {
    disable();
    DriverStationSim.setOpMode(0);
    loop();
  }

  private static void connect(boolean connected) {
    DriverStationSim.setJoystickAxesAvailable(0, connected ? 0x3f : 0);
    DriverStationSim.setJoystickButtonsAvailable(0, connected ? 0xffff : 0);
    DriverStationSim.setJoystickPOVsAvailable(0, connected ? 1 : 0);
  }

  /** The same order the robot uses: a new OpMode per enable, start, then inputs and scheduler. */
  private void enable() {
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    opMode = new TeleopOpMode(drive, controls);
    opMode.start();
    loop();
  }

  private void disable() {
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
    if (opMode != null) opMode.end();
    opMode = null;
    loop();
  }

  private static void loop() {
    DriverStationSim.notifyNewData();
    drive.periodic();
    controls.updateInputs();
    scheduler.run();
    drive.periodicAfterScheduler();
  }

  private static List<String> running() {
    return scheduler.getRunningCommands().stream().map(Command::name).sorted().toList();
  }

  @Test
  void xLockInterruptsDrivingWhileHeld() {
    enable();
    loop();
    assertEquals(List.of(STICKS, TeleopOpMode.NAME), running());
    gamepad.setFaceLeftButton(true);
    loop();
    assertEquals(List.of(TeleopOpMode.NAME, X_LOCK), running());
    gamepad.setFaceLeftButton(false);
    loop();
    assertEquals(List.of(STICKS, TeleopOpMode.NAME), running());
  }

  @Test
  void bindingsDoNotAccumulateAcrossEnables() {
    for (int i = 0; i < 3; i++) {
      enable();
      loop();
      gamepad.setFaceLeftButton(true);
      loop();
      assertEquals(List.of(TeleopOpMode.NAME, X_LOCK), running(), "enable " + i);
      gamepad.setFaceLeftButton(false);
      loop();
      disable();
      assertEquals(List.of(), running(), "disable " + i);
    }
  }

  @Test
  void buttonHeldThroughEnableNeedsAFreshPress() {
    gamepad.setFaceLeftButton(true);
    enable();
    loop();
    loop();
    assertEquals(List.of(STICKS, TeleopOpMode.NAME), running());
    gamepad.setFaceLeftButton(false);
    loop();
    gamepad.setFaceLeftButton(true);
    loop();
    assertEquals(List.of(TeleopOpMode.NAME, X_LOCK), running());
  }

  @Test
  void buttonHeldThroughReconnectNeedsAFreshPress() {
    enable();
    gamepad.setFaceLeftButton(true);
    loop();
    connect(false);
    loop();
    assertFalse(controls.connected());
    assertEquals(List.of(STICKS, TeleopOpMode.NAME), running(), "disconnect releases X-lock");
    connect(true);
    gamepad.setFaceLeftButton(true);
    loop();
    loop();
    assertEquals(List.of(STICKS, TeleopOpMode.NAME), running(), "still held after reconnect");
  }
}
