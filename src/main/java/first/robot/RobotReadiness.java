package first.robot;

import first.robot.auto.AutoRoutines;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.example.MechanismBench;
import first.robot.subsystems.vision.Vision;
import first.robot.subsystems.vision.VisionConstants;
import java.util.StringJoiner;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.Gamepad;

/** Read-only drive-team status. It does not participate in output interlocks. */
final class RobotReadiness {
  private static final String KEY = "Readiness/";
  private static final String[] MODULES = {"FrontLeft", "FrontRight", "BackLeft", "BackRight"};

  @AutoLog
  static class ReadinessInputs {
    public boolean controllerConnected;
  }

  private Gamepad standaloneController;
  private final ReadinessInputsAutoLogged inputs = new ReadinessInputsAutoLogged();

  private String standaloneControllerStatus() {
    if (Constants.currentMode != Constants.Mode.REPLAY) {
      if (standaloneController == null) standaloneController = new Gamepad(0);
      inputs.controllerConnected = standaloneController.isConnected();
    }
    Logger.processInputs(KEY + "UnconfiguredRobot", inputs);
    return inputs.controllerConnected ? "Connected" : "Disconnected";
  }

  void update(
      Drive drive,
      DriveControls controls,
      Vision vision,
      AutoRoutines autos,
      MechanismBench bench,
      String benchError) {
    boolean benchSelected = bench != null || benchError != null;
    boolean simulation = Constants.currentMode == Constants.Mode.SIM;
    Logger.recordOutput(
        KEY + "Profile",
        (benchSelected
                ? "Bench " + (bench == null ? Constants.BENCH_AXIS : bench.axis())
                : "Full robot")
            + " / "
            + Constants.currentMode.name());
    Logger.recordOutput(
        KEY + "Drive",
        drive != null
            ? (simulation ? "Simulated" : "Configured")
            : benchSelected ? "Unavailable in bench mode" : "Disabled in configuration");
    String controller =
        controls == null
            ? (bench == null ? standaloneControllerStatus() : bench.controllerStatus())
            : controls.connected() ? "Connected" : "Disconnected";
    Logger.recordOutput(KEY + "Controller", controller);
    Logger.recordOutput(
        KEY + "AutoSelection", autos == null ? "Unavailable" : autos.selectedName());
    String blocker = drive == null ? "Drive disabled in configuration" : null;
    boolean gyroConnected = drive != null && drive.gyroConnected();
    Logger.recordOutput(
        KEY + "Gyro",
        drive == null
            ? "Unavailable"
            : simulation ? "Simulated heading" : gyroConnected ? "Connected" : "Disconnected");
    for (int i = 0; i < MODULES.length; i++) {
      String status =
          drive == null
              ? "Unavailable"
              : simulation ? "Simulated" : drive.moduleConnectionStatus(i);
      Logger.recordOutput(KEY + MODULES[i], status);
      if (blocker == null && status.startsWith("Disconnected")) blocker = MODULES[i] + " " + status;
    }
    if (blocker == null && !gyroConnected && !simulation) blocker = "Gyro disconnected";
    if (blocker == null && !controller.equals("Connected")) blocker = "Connect gamepad on port 0";

    boolean cameraWarning = false;
    var cameras = new StringJoiner(", ");
    if (vision != null) {
      for (int i = 0; i < vision.cameraCount(); i++) {
        String name =
            simulation
                ? VisionConstants.SIM_CAMERA.name()
                : i < VisionConstants.REAL_CAMERAS.size()
                    ? VisionConstants.REAL_CAMERAS.get(i).name()
                    : "Camera " + i;
        boolean connected = vision.cameraConnected(i);
        cameras.add(name + (connected ? " connected" : " disconnected"));
        cameraWarning |= !connected;
      }
    }
    Logger.recordOutput(
        KEY + "Cameras",
        vision == null
            ? "Unavailable"
            : cameras.length() == 0 ? "Not configured" : cameras.toString());
    String summary;
    if (benchError != null) summary = benchError;
    else if (bench != null) summary = bench.status();
    else if (blocker != null) summary = blocker;
    else if (cameraWarning) summary = "Drive ready; check camera connections";
    else summary = simulation ? "Simulation ready" : "Drive ready";
    Logger.recordOutput(KEY + "Summary", summary);
  }
}
