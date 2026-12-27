package first.robot.bench;

import first.robot.Constants;
import first.robot.RobotLoop;
import first.robot.subsystems.mechanism.MechanismProfile;
import first.robot.subsystems.mechanism.MechanismProfile.Axis;
import java.util.Locale;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.opmode.OpMode;

/**
 * Bench mode boots one elevator, pivot or roller and nothing else: no drivetrain, gyro, cameras or
 * autos are constructed. Every test setting, limit and gain is edited live from the Bench tab in
 * Elastic. See docs/robot/bench.md.
 *
 * <p>Everything for bench mode lives in this package. It touches the rest of the robot in two
 * places: the {@code Bench} lines in {@code Robot} and in {@code Constants.CheckDeploy}. To remove
 * bench mode, delete this package (and its tests), those lines, and the Bench tab in
 * src/main/deploy/elastic-layout.json.
 */
public final class Bench {
  /** ELEVATOR, PIVOT or ROLLER boots only that mechanism. Null boots the full robot. */
  public static final Axis AXIS = null;

  /**
   * The real mechanism, required on hardware. In simulation it is optional; when it is set for the
   * selected axis, the simulator uses its feedforward gains as the plant, so characterized gains
   * make the sim match the real mechanism.
   */
  public static final MechanismProfile REAL_PROFILE = null;

  /**
   * In simulation and replay, this environment variable selects the axis without editing code, as
   * {@code tools/sim/watch.ps1 -Bench PIVOT} does. {@link #AXIS} wins when both are set.
   */
  static final String SIM_AXIS_VARIABLE = "FRC_BENCH";

  private Bench() {}

  /** The selected axis, or null for the full robot. */
  public static Axis axis() {
    if (AXIS != null) return AXIS;
    if (Constants.currentMode == Constants.Mode.REAL) return null;
    String value = System.getenv(SIM_AXIS_VARIABLE);
    if (value == null || value.isBlank()) return null;
    try {
      return Axis.valueOf(value.strip().toUpperCase(Locale.ROOT));
    } catch (IllegalArgumentException unknown) {
      throw new IllegalArgumentException(
          SIM_AXIS_VARIABLE + " must be ELEVATOR, PIVOT or ROLLER, not " + value);
    }
  }

  public static boolean selected() {
    return axis() != null;
  }

  /**
   * Starts bench mode for the selected axis. The Driver Station can only enable a listed OpMode, so
   * this lists one. {@link MechanismBench} does the work whenever Utility is enabled.
   */
  public static RobotLoop start(LoggedOpModeRobot robot) {
    robot.addOpMode(RobotMode.UTILITY, "Bench " + axis(), () -> new OpMode() {});
    return new BenchRobot(axis(), REAL_PROFILE, Constants.currentMode);
  }

  /**
   * Called by {@code Constants.CheckDeploy}. Returns true after checking the bench profile when
   * bench mode is selected, so the full-robot checks are skipped.
   */
  public static boolean checkDeploy() {
    if (AXIS == null) return false;
    validateReal(AXIS, REAL_PROFILE);
    return true;
  }

  static void validateReal(Axis axis, MechanismProfile profile) {
    if (profile == null || profile.axis() != axis) {
      throw new IllegalArgumentException(
          "Set Bench.REAL_PROFILE to the verified " + axis + " profile");
    }
    profile.validateReal();
  }
}
