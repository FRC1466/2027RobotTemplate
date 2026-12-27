package first.robot.bench;

import first.robot.Constants;
import first.robot.subsystems.mechanism.MechanismProfile.Axis;
import org.littletonrobotics.junction.Logger;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/** The robot loop in bench mode. Only the selected mechanism is constructed. */
public final class BenchRobot {
  private static final String READINESS = "Readiness/";
  private static final String[] UNAVAILABLE = {
    "Drive", "Gyro", "FrontLeft", "FrontRight", "BackLeft", "BackRight", "Cameras"
  };

  private final Axis axis;
  private final MechanismBench bench;
  private final String error;

  BenchRobot(BenchSetup setup, Constants.Mode mode) {
    axis = setup.axis();
    MechanismBench created = null;
    String problem = null;
    try {
      setup.validate();
      created = MechanismBench.create(setup, mode);
    } catch (IllegalArgumentException invalid) {
      problem = invalid.getMessage();
      new Alert("BenchConfig", problem, Level.HIGH).set(true);
    }
    bench = created;
    error = problem;
  }

  /** Read inputs, before commands run. */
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

  /** Apply outputs, after commands run. */
  public void periodicAfterScheduler() {
    if (bench != null) bench.periodicAfterScheduler();
  }
}
