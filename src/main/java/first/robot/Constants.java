package first.robot;

import first.robot.bench.Bench;
import org.wpilib.framework.RobotBase;

public final class Constants {
  private Constants() {}

  // Replace the example Tuner constants with verified values before enabling hardware.
  public static final boolean ENABLE_REAL_DRIVE = false;
  public static final boolean TUNING_MODE = false;
  // Logs channel currents. Check the module type, port, and ID in Robot.java before enabling.
  public static final boolean LOG_POWER_DISTRIBUTION = false;

  public static final class CheckDeploy {
    public static void main(String... args) {
      if (Bench.checkDeploy()) return; // Bench mode checks only its mechanism profile.
      if (!ENABLE_REAL_DRIVE) {
        throw new IllegalStateException(
            "SystemCore deploy blocked. Verify the Tuner constants and set ENABLE_REAL_DRIVE in Constants.java.");
      }
    }
  }

  public enum Mode {
    REAL,
    SIM,
    REPLAY
  }

  public static final Mode currentMode =
      RobotBase.isReal()
          ? Mode.REAL
          : System.getenv("AKIT_LOG_PATH") == null ? Mode.SIM : Mode.REPLAY;
}
