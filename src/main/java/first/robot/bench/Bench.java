package first.robot.bench;

import static first.robot.bench.BenchSetup.*;

import first.robot.Constants;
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
  /**
   * The mechanism on the bench. Null boots the full robot. All it needs is the mechanism, the motor
   * and its CAN ID:
   *
   * <pre>
   * elevator(kraken(20))                       Kraken or Falcon
   * pivot(neo(20))                             NEO on a SPARK MAX
   * roller(vortex(20))                         NEO Vortex on a SPARK Flex
   * elevator(kraken(20)).followerOpposed(21)   a second motor facing the first
   * pivot(kraken(20)).bus("canivore")          not on CAN_S0
   * </pre>
   *
   * The dashboard's Setup line is this line with everything measured so far added. Paste it here to
   * keep it.
   */
  public static final BenchSetup SETUP = null;

  /**
   * In simulation and replay, this environment variable selects the axis without editing code, as
   * {@code tools/sim/watch.ps1 -Bench PIVOT} does. {@link #SETUP} wins when both are set.
   */
  static final String SIM_AXIS_VARIABLE = "FRC_BENCH";

  private Bench() {}

  /** The selected mechanism, or null for the full robot. */
  private static BenchSetup setup() {
    if (SETUP != null) return SETUP;
    if (Constants.currentMode == Constants.Mode.REAL) return null;
    String value = System.getenv(SIM_AXIS_VARIABLE);
    if (value == null || value.isBlank()) return null;
    try {
      return BenchSetup.of(Axis.valueOf(value.strip().toUpperCase(Locale.ROOT)), kraken(20));
    } catch (IllegalArgumentException unknown) {
      throw new IllegalArgumentException(
          SIM_AXIS_VARIABLE + " must be ELEVATOR, PIVOT or ROLLER, not " + value);
    }
  }

  /** The selected axis, or null for the full robot. */
  public static Axis axis() {
    var setup = setup();
    return setup == null ? null : setup.axis();
  }

  public static boolean selected() {
    return axis() != null;
  }

  /**
   * Starts bench mode for the selected axis. The Driver Station can only enable a listed OpMode, so
   * this lists one. {@link MechanismBench} does the work whenever Utility is enabled.
   */
  public static BenchRobot start(LoggedOpModeRobot robot) {
    robot.addOpMode(RobotMode.UTILITY, "Bench " + axis(), () -> new OpMode() {});
    return new BenchRobot(setup(), Constants.currentMode);
  }

  /**
   * Called by {@code Constants.CheckDeploy}. Returns true after checking the setup line when bench
   * mode is selected, so the full-robot checks are skipped.
   */
  public static boolean checkDeploy() {
    if (SETUP == null) return false;
    SETUP.validate();
    return true;
  }
}
