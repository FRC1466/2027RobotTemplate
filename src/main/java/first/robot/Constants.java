package first.robot;

import first.robot.subsystems.example.BenchProfile;
import org.wpilib.framework.RobotBase;

public final class Constants {
  private Constants() {}

  // Replace the example Tuner constants with verified values before enabling hardware.
  public static final boolean ENABLE_REAL_DRIVE = false;
  public static final boolean TUNING_MODE = false;

  // Set an axis to boot only that mechanism. Null boots the normal robot.
  public static final BenchProfile.Axis BENCH_AXIS = null;
  // Required for real bench hardware. See docs/robot/bench.md.
  public static final BenchProfile REAL_BENCH_PROFILE = null;

  static void validateBenchProfile(BenchProfile.Axis axis, BenchProfile profile) {
    if (profile == null || profile.axis() != axis) {
      throw new IllegalArgumentException("Supply the verified real profile for " + axis);
    }
    profile.validateReal();
  }

  public static final class CheckDeploy {
    public static void main(String... args) {
      if (BENCH_AXIS != null) {
        validateBenchProfile(BENCH_AXIS, REAL_BENCH_PROFILE);
        return;
      }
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
