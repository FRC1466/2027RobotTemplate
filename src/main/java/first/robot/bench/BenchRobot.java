package first.robot.bench;

import first.robot.Constants;
import first.robot.RobotLoop;
import first.robot.subsystems.mechanism.MechanismProfile;
import first.robot.subsystems.mechanism.MechanismProfile.Axis;
import org.littletonrobotics.junction.Logger;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/** The robot loop in bench mode. Only the selected mechanism is constructed. */
final class BenchRobot implements RobotLoop {
  private static final String READINESS = "Readiness/";
  private static final String[] UNAVAILABLE = {
    "Drive", "Gyro", "FrontLeft", "FrontRight", "BackLeft", "BackRight", "Cameras"
  };

  private final Axis axis;
  private final MechanismBench bench;
  private final String error;

  BenchRobot(Axis axis, MechanismProfile realProfile, Constants.Mode mode) {
    this.axis = axis;
    MechanismBench created = null;
    String problem = null;
    try {
      if (mode == Constants.Mode.REAL) Bench.validateReal(axis, realProfile);
      created = MechanismBench.create(axis, realProfile, mode);
    } catch (IllegalArgumentException invalid) {
      problem = invalid.getMessage();
      new Alert("BenchConfig", problem, Level.HIGH).set(true);
    }
    bench = created;
    error = problem;
    Logger.recordOutput("Drive/Configured", false);
  }

  @Override
  public void periodic() {
    if (bench != null) bench.periodic();
    // Keep the Readiness tab meaningful in bench mode.
    Logger.recordOutput(READINESS + "Profile", "Bench " + axis + " / " + Constants.currentMode);
    for (String key : UNAVAILABLE) {
      Logger.recordOutput(READINESS + key, "Unavailable in bench mode");
    }
    Logger.recordOutput(READINESS + "AutoSelection", "Unavailable");
    Logger.recordOutput(
        READINESS + "Controller", bench == null ? "Unavailable" : bench.controllerStatus());
    Logger.recordOutput(READINESS + "Summary", bench == null ? error : bench.status());
  }

  @Override
  public void periodicAfterScheduler() {
    if (bench != null) bench.periodicAfterScheduler();
  }
}
