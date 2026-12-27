package first.robot.bench;

import first.robot.Constants;
import first.robot.bench.MechanismCharacterization.Pass;
import first.robot.subsystems.mechanism.MechanismIO;
import first.robot.subsystems.mechanism.MechanismIOBlank;
import first.robot.subsystems.mechanism.MechanismIOInputsAutoLogged;
import first.robot.subsystems.mechanism.MechanismIOSim;
import first.robot.subsystems.mechanism.MechanismProfile;
import first.robot.subsystems.mechanism.MechanismProfile.Axis;
import first.robot.subsystems.mechanism.MechanismProfile.Gains;
import first.robot.subsystems.mechanism.MechanismProfile.Limits;
import first.robot.util.FullSubsystem;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/**
 * Runs the single selected mechanism in bench mode. Settings come from {@link BenchDashboard} and
 * apply without a redeploy:
 *
 * <ul>
 *   <li>Gains apply as soon as they change, including during a run.
 *   <li>Session limits apply while disabled. A change made while enabled waits until disable.
 *   <li>The test and its numbers are read when the left bumper is pressed. A setpoint target keeps
 *       following edits while the bumper is held.
 *   <li>Set lower stop and Set upper stop (disabled only) say the mechanism is at that hard stop.
 *       Doing both measures the gearing, direction and travel. Until then only Jog works, without
 *       travel limits, and it ends when the mechanism stops moving. Once measured, one stop is
 *       enough to set the position after a power cycle.
 *   <li>Auto home arms a slow move down to the lower stop for the next bumper hold. Use fitted
 *       gains copies the characterization result into the gain fields.
 * </ul>
 *
 * <p>Motion needs Utility mode, a connected gamepad on port 0, healthy feedback, and a fresh press
 * of the left bumper (the deadman). Releasing it stops. A bounded axis that has been measured needs
 * its position set for every test except Auto home.
 */
public final class MechanismBench extends FullSubsystem {
  enum Action {
    JOG,
    STEP,
    RAMP,
    SETPOINT,
    HOME
  }

  /** A move into a stop ignores the first moments, then needs this long at near-zero speed. */
  static final double STALL_SETTLE_SECONDS = 0.2;

  static final double STALL_SECONDS = 0.25;

  /** Fraction of the speed limit that counts as not moving. */
  private static final double STILL = 0.02;

  /**
   * The motor controller already holds each motor at the current limit. Measured current this far
   * above it means the limit is not working.
   */
  private static final double OVERCURRENT = 1.5;

  /** Smallest motor movement between the stops that counts as travel. */
  private static final double MIN_TURNS = 0.05;

  /** Largest stop-to-stop travel error, as a fraction, that still counts as the same travel. */
  static final double TRAVEL_TOLERANCE = 0.02;

  record Setup(Action action, double target, double rampRate) {
    Pass pass() {
      return switch (action) {
        case RAMP -> target > 0 ? Pass.RAMP_FORWARD : Pass.RAMP_REVERSE;
        case STEP -> target > 0 ? Pass.STEP_FORWARD : Pass.STEP_REVERSE;
        default -> null;
      };
    }

    String describe(Axis axis) {
      return switch (action) {
        case JOG -> MechanismProfile.format("Jog at %.2f V", target);
        case STEP -> MechanismProfile.format("Step to %.2f V", target);
        case RAMP -> MechanismProfile.format("Ramp at %.2f V/s up to %.2f V", rampRate, target);
        case SETPOINT ->
            MechanismProfile.format(
                "Setpoint %.3f %s", target, axis.bounded() ? axis.units : axis.units + "/s");
        case HOME -> MechanismProfile.format("Auto home at %.2f V", target);
      };
    }
  }

  @AutoLog
  static class OperatorInputs {
    public boolean enabled;
    public boolean utility;
    public boolean connected;
    public boolean deadman;
  }

  private BenchSetup mechanism;
  private MechanismProfile profile;
  private final Axis axis;
  private final MechanismIO io;
  private final BenchDashboard dashboard;
  private final Gamepad controller = new Gamepad(0);
  private final OperatorInputsAutoLogged operator = new OperatorInputsAutoLogged();
  private final MechanismIOInputsAutoLogged inputs = new MechanismIOInputsAutoLogged();
  private final Alert fault = new Alert("BenchFault", "Bench operation blocked.", Level.HIGH);
  private final MechanismCharacterization fit = new MechanismCharacterization();
  private final ArrayList<MechanismCharacterization.Sample> samples = new ArrayList<>();
  private BenchDashboard.State request;
  private Limits limits;
  private Limits lastLimitRequest;
  private Gains gains;
  private Gains lastGainRequest;
  private Gains gainsToShow;
  private Limits limitsToShow;
  private Setup setup;
  private String nextRun = "";
  private String status = "Set up the test while disabled";
  private String settingsStatus = "";
  private boolean configured;
  private boolean configurationAttempted;
  private boolean referenced;

  /** The stop that was set last, or null when the encoder has reset since. */
  private Boolean lastStopUpper;

  /** Encoder position at that stop, in the units in use now. */
  private double lastStopPosition;

  private boolean homeArmed;
  private boolean armed;
  private boolean active;
  private boolean fitPending;
  private double start;
  private double stallSince = Double.NaN;
  private int runId;
  private double requestedVolts;
  private MechanismCharacterization.Result result =
      new MechanismCharacterization.Result(null, "0/4 runs collected");

  static MechanismBench create(BenchSetup setup, Constants.Mode mode) {
    var profile = setup.profile();
    return new MechanismBench(
        setup,
        selectIO(
            mode,
            () -> MechanismIO.bench(profile),
            () -> new MechanismIOSim(setup.simulated(), profile),
            MechanismIOBlank::new),
        new BenchDashboard(setup));
  }

  static MechanismIO selectIO(
      Constants.Mode mode,
      Supplier<MechanismIO> real,
      Supplier<MechanismIO> sim,
      Supplier<MechanismIO> replay) {
    return switch (mode) {
      case REAL -> real.get();
      case SIM -> sim.get();
      case REPLAY -> replay.get();
    };
  }

  /** {@code dashboard} may be null in tests, which pass dashboard states to {@link #update}. */
  MechanismBench(BenchSetup setup, MechanismIO io, BenchDashboard dashboard) {
    mechanism = setup;
    profile = setup.profile();
    axis = setup.axis();
    this.io = io;
    this.dashboard = dashboard;
    limits = setup.startingLimits();
    lastLimitRequest = limits;
    gains = setup.gains() == null ? Gains.ZERO : setup.gains();
    lastGainRequest = gains;
    if (!setup.measured()) {
      settingsStatus = "Jog to a hard stop, disable, then press the button for that stop";
    }
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Bench/Mechanism", inputs);
    if (Constants.currentMode != Constants.Mode.REPLAY) {
      operator.enabled = RobotState.isEnabled();
      operator.utility = RobotState.isUtilityEnabled();
      operator.connected = controller.isConnected();
      operator.deadman = operator.connected && controller.getLeftBumperButton();
    }
    Logger.processInputs("Bench/Operator", operator);
    request = dashboard.read();
  }

  @Override
  public void periodicAfterScheduler() {
    update(operator, inputs, request, Timer.getTimestamp());
    dashboard.release(request);
    if (gainsToShow != null) dashboard.showGains(gainsToShow);
    if (limitsToShow != null) dashboard.showLimits(limitsToShow);
    double unitsPerRotation = profile.wiring().unitsPerMechanismRotation();
    var candidate = result.gains();
    Logger.recordOutput("Bench/Target", axis.name());
    Logger.recordOutput("Bench/Position", inputs.position);
    Logger.recordOutput("Bench/Velocity", inputs.velocity);
    Logger.recordOutput("Bench/AppliedVolts", inputs.volts.length == 0 ? 0 : inputs.volts[0]);
    Logger.recordOutput("Bench/Status", status);
    Logger.recordOutput("Bench/SettingsStatus", settingsStatus);
    Logger.recordOutput("Bench/NextRun", nextRun);
    Logger.recordOutput("Bench/EffectiveLimits", limits.display(axis));
    Logger.recordOutput("Bench/Setup", setupLine());
    Logger.recordOutput("Bench/Measured", mechanism.measured());
    Logger.recordOutput("Bench/Active", active);
    Logger.recordOutput("Bench/Referenced", !axis.bounded() || referenced);
    Logger.recordOutput("Bench/HomeArmed", homeArmed);
    Logger.recordOutput("Bench/RunId", runId);
    Logger.recordOutput("Bench/Action", setup == null ? "" : setup.action().name());
    Logger.recordOutput("Bench/RequestedTarget", setup == null ? 0 : setup.target());
    Logger.recordOutput("Bench/RequestedVolts", requestedVolts);
    Logger.recordOutput("Bench/Fit", result.summary());
    Logger.recordOutput("Bench/CandidatePIDF", candidate == null ? "" : candidate.display());
    Logger.recordOutput("Bench/Gains", gains.display());
    Logger.recordOutput("Bench/GainsJava", gains.java());
    boolean talon = profile.wiring().controller() == MechanismProfile.Controller.TALON_FX;
    Logger.recordOutput(
        "Bench/TalonVoltageSlot",
        talon
            ? gains.forTalon(unitsPerRotation).slot()
            : "Not used: MechanismIOSpark converts the mechanism-unit gains for the SPARK");
    Logger.recordOutput("Bench/GainUnits", "V, " + axis.units + ", seconds");
  }

  void update(
      OperatorInputs operator,
      MechanismIO.MechanismIOInputs inputs,
      BenchDashboard.State request,
      double now) {
    requestedVolts = 0;
    gainsToShow = null;
    limitsToShow = null;
    if (inputs.referenceLost) {
      configured = false;
      configurationAttempted = false;
      referenced = false;
      lastStopUpper = null;
    }
    boolean healthy = healthy(inputs);

    // Settings that apply in any mode.
    applyGains(request.gains());
    if (request.useFittedGains()) {
      if (result.gains() == null) {
        reject("No fitted gains yet: " + result.summary());
      } else {
        gainsToShow = result.gains();
        settingsStatus = "Copied the fitted gains into the gain fields";
      }
    }
    if (request.clearRuns()) {
      clearRuns();
      settingsStatus = "Characterization runs cleared";
    }
    if (request.home()) toggleHome();
    nextRun = describeNextRun(request);

    if (!operator.enabled) {
      stop("Disabled", false, false);
      if (!configurationAttempted && healthy) {
        configurationAttempted = true;
        configured = io.configure(profile, limits, gains);
        if (!configured) reject("Motor configuration failed; edit a limit to retry");
      }
      applyLimits(requestedLimits(request), healthy);
      if (request.setLowerStop()) setStop(false, request, inputs, healthy);
      else if (request.setUpperStop()) setStop(true, request, inputs, healthy);
      if (fitPending) {
        result = fit.fit(axis, limits.speed());
        fitPending = false;
      }
      return;
    }
    if (!requestedLimits(request).equals(lastLimitRequest)) {
      settingsStatus = "Limit changes apply when disabled";
    }
    if (request.setLowerStop() || request.setUpperStop()) reject("Disable before setting a stop");

    if (!operator.utility || !operator.connected || !healthy || !configured) {
      stop(
          !operator.utility
              ? "Use Utility mode"
              : !operator.connected
                  ? "Gamepad disconnected"
                  : !healthy ? "Device fault or stale feedback" : "Device configuration required",
          false,
          true);
      return;
    }
    if (!operator.deadman) {
      stop("Deadman released", false, false);
      armed = true;
      return;
    }
    if (!active) {
      if (!armed) return;
      armed = false;
      if (!begin(request, inputs, now)) return;
    }

    if (setup.action() == Action.HOME) {
      runHome(inputs, now);
      return;
    }
    if (setup.action() == Action.SETPOINT && request.setpoint() != setup.target()) {
      // Follow a new target while held, if it is valid.
      var moved = new Setup(Action.SETPOINT, request.setpoint(), 0);
      try {
        validateSetup(moved);
        setup = moved;
        settingsStatus = "Setpoint moved to " + request.setpoint();
      } catch (IllegalArgumentException error) {
        reject(error.getMessage());
      }
    }

    double elapsed = now - start;
    double direction =
        setup.action() == Action.SETPOINT && axis.bounded()
            ? setup.target() - inputs.position
            : setup.target();
    double margin = profile.stoppingMargin();
    // Ignore encoder noise: at rest on a stop, a run away from it must be able to start.
    double velocity = Math.abs(inputs.velocity) <= limits.speed() * STILL ? 0 : inputs.velocity;
    boolean travelStop =
        axis.bounded()
            && ((Math.max(direction, velocity) > 0 && inputs.position >= limits.upper() - margin)
                || (Math.min(direction, velocity) < 0
                    && inputs.position <= limits.lower() + margin));
    boolean speedStop = Math.abs(inputs.velocity) > limits.speed();
    if (overCurrent(inputs)) {
      stop("Current limit exceeded", false, true);
    } else if (!mechanism.measured() && stalled(inputs, now)) {
      stop("Stopped moving. If this is a hard stop, disable and set it", false, false);
    } else if (travelStop || speedStop || elapsed >= limits.seconds()) {
      stop(
          travelStop
              ? "Travel margin reached"
              : speedStop ? "Speed limit reached" : "Run time reached",
          true,
          false);
    } else {
      if (setup.pass() != null && elapsed > 0) {
        samples.add(
            new MechanismCharacterization.Sample(
                elapsed, inputs.position, inputs.velocity, inputs.volts[0]));
      }
      requestedVolts =
          switch (setup.action()) {
            case SETPOINT, HOME -> 0;
            case JOG, STEP -> setup.target();
            case RAMP ->
                Math.copySign(
                    Math.min(Math.abs(setup.target()), elapsed * setup.rampRate()), setup.target());
          };
      boolean ok =
          setup.action() == Action.SETPOINT
              ? io.setpoint(setup.target())
              : io.voltage(requestedVolts);
      if (!ok) stop("Motor rejected command", false, true);
    }
  }

  /** Starts a run on a fresh deadman press. Returns false when the run is refused. */
  private boolean begin(
      BenchDashboard.State request, MechanismIO.MechanismIOInputs inputs, double now) {
    Setup candidate = homeArmed ? homeSetup(request) : requestedSetup(request);
    try {
      validateSetup(candidate);
    } catch (IllegalArgumentException error) {
      stop(error.getMessage(), false, true);
      return false;
    }
    if (candidate.action() == Action.HOME) {
      // The position is unknown until the stall. Give the encoder a value on the far side of the
      // travel so the controller's soft limits cannot block the move toward the stop.
      double away = 2 * mechanism.stop(true) - mechanism.stop(false);
      referenced = false;
      if (!io.reference(away)) {
        stop("Motor rejected the homing start", false, true);
        return false;
      }
      lastStopUpper = null;
    } else {
      if (axis.bounded() && mechanism.measured() && !referenced) {
        stop("Set one stop, or press Auto home, first", false, true);
        return false;
      }
      // The margin allows for a stop that gives a little.
      double margin = profile.stoppingMargin();
      if (axis.bounded()
          && (inputs.position < limits.lower() - margin
              || inputs.position > limits.upper() + margin)) {
        stop("Position is outside the travel limits", false, true);
        return false;
      }
    }
    setup = candidate;
    start = now;
    active = true;
    stallSince = Double.NaN;
    samples.clear();
    if (setup.pass() != null) {
      fit.discard(setup.pass());
      result = new MechanismCharacterization.Result(null, fit.completed() + "/4 runs collected");
    }
    runId++;
    fault.set(false);
    status = "Running: " + setup.describe(axis);
    return true;
  }

  private void runHome(MechanismIO.MechanismIOInputs inputs, double now) {
    double elapsed = now - start;
    if (overCurrent(inputs)) {
      stop("Current limit exceeded while homing", false, true);
      return;
    }
    if (Math.abs(inputs.velocity) > limits.speed()) {
      stop("Speed limit reached while homing; lower the homing voltage", false, true);
      return;
    }
    if (elapsed >= limits.seconds()) {
      stop("Homing timed out before reaching the stop", false, true);
      return;
    }
    if (stalled(inputs, now)) {
      io.neutral();
      referenced = io.reference(mechanism.stop(false));
      if (referenced) {
        homeArmed = false;
        lastStopUpper = false;
        lastStopPosition = mechanism.stop(false);
      }
      stop(
          referenced
              ? "Homed at the lower stop"
              : "Reached the stop but the motor rejected the position",
          false,
          !referenced);
      return;
    }
    requestedVolts = setup.target();
    if (!io.voltage(requestedVolts)) stop("Motor rejected command", false, true);
  }

  /** True once the mechanism has stayed still long enough to be against a stop. */
  private boolean stalled(MechanismIO.MechanismIOInputs inputs, double now) {
    if (now - start < STALL_SETTLE_SECONDS || Math.abs(inputs.velocity) > limits.speed() * STILL) {
      stallSince = Double.NaN;
      return false;
    }
    if (Double.isNaN(stallSince)) stallSince = now;
    return now - stallSince >= STALL_SECONDS;
  }

  /** Auto home uses the test voltage, always downward. */
  private static Setup homeSetup(BenchDashboard.State request) {
    return new Setup(Action.HOME, -Math.abs(request.volts()), 0);
  }

  private static Setup requestedSetup(BenchDashboard.State request) {
    return switch (request.test()) {
      case SETPOINT -> new Setup(Action.SETPOINT, request.setpoint(), 0);
      case RAMP -> new Setup(Action.RAMP, request.volts(), request.rampRate());
      default -> new Setup(request.test(), request.volts(), 0);
    };
  }

  private String describeNextRun(BenchDashboard.State request) {
    Setup next = homeArmed ? homeSetup(request) : requestedSetup(request);
    try {
      validateSetup(next);
      return "Next bumper hold: " + next.describe(axis);
    } catch (IllegalArgumentException error) {
      return "Blocked: " + error.getMessage();
    }
  }

  private void applyGains(Gains requested) {
    if (requested.equals(lastGainRequest)) return;
    lastGainRequest = requested;
    if (!requested.valid() || (axis == Axis.ROLLER && requested.kG() != 0)) {
      reject("Gains must be finite with kP, kI, kD, kS, kV, kA ≥ 0 (and kG = 0 for a roller)");
      return;
    }
    gains = requested;
    if (!configured) {
      settingsStatus = "Gains saved; they apply when the motor is configured";
    } else if (io.updateGains(gains)) {
      settingsStatus = "Gains applied: " + gains.display();
    } else {
      reject("Motor rejected the gains; edit one to retry");
    }
  }

  /** The travel fields mean nothing until the travel is measured. */
  private Limits requestedLimits(BenchDashboard.State request) {
    var l = request.limits();
    if (mechanism.measured()) return l;
    return new Limits(
        limits.lower(),
        limits.upper(),
        l.speed(),
        l.acceleration(),
        l.volts(),
        l.amps(),
        l.seconds());
  }

  private void applyLimits(Limits requested, boolean healthy) {
    if (requested.equals(lastLimitRequest)) return;
    if (!healthy) {
      reject("Restore device feedback before changing limits");
      return;
    }
    lastLimitRequest = requested;
    if (!requested.within(profile.limits(), axis, profile.stoppingMargin())) {
      reject("Limits must stay within " + profile.limits().display(axis));
      return;
    }
    configurationAttempted = true;
    configured = io.configure(requested, gains);
    if (!configured) {
      reject("Motor rejected the limits; edit a limit to retry");
      return;
    }
    if (!requested.equals(limits)) {
      clearRuns();
      limits = requested;
    }
    settingsStatus = "Limits applied";
  }

  /**
   * Declares that the mechanism is at a hard stop. With both stops, the motor turns between them
   * and the typed stop positions give the gearing and direction. Once those are known, one stop is
   * enough to set the position.
   */
  private void setStop(
      boolean upper,
      BenchDashboard.State request,
      MechanismIO.MechanismIOInputs inputs,
      boolean healthy) {
    if (!axis.bounded()) {
      reject("A roller has no hard stops");
      return;
    }
    if (!configured || !healthy || Math.abs(inputs.velocity) > limits.speed() * STILL) {
      reject("Stop not set: the motor must be connected and still");
      return;
    }
    double turns = mechanism.turns();
    boolean checked = lastStopUpper != null && lastStopUpper != upper;
    if (checked) {
      double moved = (inputs.position - lastStopPosition) / mechanism.unitsPerTurn();
      if (Math.abs(moved) < Math.max(MIN_TURNS, TRAVEL_TOLERANCE * Math.abs(turns))) {
        reject("The motor has not turned since the other stop. Move to this stop first");
        return;
      }
      // Positive when the encoder counts up from the lower stop to the upper one.
      if (!upper) moved = -moved;
      if (turns < 0) moved = -moved;
      // Keep the earlier number when it agrees, so runs and gains stay comparable.
      if (Math.abs(moved - turns) > TRAVEL_TOLERANCE * Math.abs(turns)) turns = moved;
    }
    if (turns == 0) {
      lastStopUpper = upper;
      lastStopPosition = inputs.position;
      settingsStatus =
          upper
              ? "Upper stop saved. Now jog to the lower stop and set it"
              : "Lower stop saved. Now jog to the upper stop and set it";
      return;
    }
    double low = request.lowerStop();
    double high = request.upperStop();
    if (!Double.isFinite(low) || !Double.isFinite(high) || high <= low) {
      reject("Type where both stops are, with the upper one higher, then press this again");
      return;
    }
    if (axis == Axis.PIVOT && high - low > 720) {
      reject("Stop positions for a pivot are in degrees, no more than 720 apart");
      return;
    }
    var next = mechanism.travel(low, high, turns);
    boolean changed = !next.equals(mechanism);
    if (changed && !remeasure(next)) return;
    referenced = io.reference(mechanism.stop(upper));
    if (!referenced) {
      lastStopUpper = null;
      reject("Motor rejected the position; press this again");
      return;
    }
    lastStopUpper = upper;
    lastStopPosition = mechanism.stop(upper);
    settingsStatus =
        changed
            ? "Travel measured: " + travelSummary() + ". Copy the Setup line to keep it"
            : checked
                ? "Travel matches: " + travelSummary()
                : "Position set at the " + (upper ? "upper" : "lower") + " stop";
  }

  /** Switches to newly measured travel, converting the session's speeds and gains to match. */
  private boolean remeasure(BenchSetup next) {
    double scale = next.unitsPerTurn() / mechanism.unitsPerTurn();
    var travel = next.startingLimits();
    var nextLimits =
        new Limits(
            travel.lower(),
            travel.upper(),
            BenchSetup.round(limits.speed() * scale),
            BenchSetup.round(limits.acceleration() * scale),
            limits.volts(),
            limits.amps(),
            limits.seconds());
    var nextGains =
        new Gains(
            BenchSetup.round(gains.kP() / scale),
            BenchSetup.round(gains.kI() / scale),
            BenchSetup.round(gains.kD() / scale),
            gains.kS(),
            BenchSetup.round(gains.kV() / scale),
            BenchSetup.round(gains.kA() / scale),
            gains.kG());
    referenced = false;
    configurationAttempted = true;
    configured = io.configure(next.profile(), nextLimits, nextGains);
    if (!configured) {
      // Fall back to the old setup on the next loop; the encoder reading is no longer trusted.
      configurationAttempted = false;
      lastStopUpper = null;
      reject("Motor rejected the new travel; set both stops again");
      return false;
    }
    mechanism = next;
    profile = next.profile();
    limits = nextLimits;
    lastLimitRequest = nextLimits;
    limitsToShow = nextLimits;
    gains = nextGains;
    lastGainRequest = nextGains;
    gainsToShow = nextGains;
    clearRuns();
    return true;
  }

  private String travelSummary() {
    String turns = MechanismProfile.number(Math.abs(mechanism.turns())) + " motor turns, ";
    return axis == Axis.PIVOT
        ? turns
            + "gear ratio "
            + MechanismProfile.number(profile.wiring().motorRotationsPerMechanismRotation())
            + ":1"
        : turns + MechanismProfile.number(mechanism.unitsPerTurn()) + " m per turn";
  }

  /** The line for Bench.java with everything known now. */
  String setupLine() {
    return mechanism.gains(gains).java();
  }

  private void toggleHome() {
    if (!axis.bounded() || !mechanism.measured()) {
      reject(
          axis.bounded()
              ? "Set both stops once before using Auto home"
              : "A roller has no stop to home to");
      return;
    }
    homeArmed = !homeArmed;
    settingsStatus =
        homeArmed
            ? "Auto home armed: enable Utility and hold the left bumper"
            : "Auto home cancelled; the next hold runs the selected test";
  }

  private void validateSetup(Setup candidate) {
    if (!mechanism.measured() && candidate.action() != Action.JOG)
      throw new IllegalArgumentException("Set both stops first. Until then only Jog works");
    switch (candidate.action()) {
      case HOME -> {
        if (candidate.target() == 0)
          throw new IllegalArgumentException("Set a nonzero test voltage");
        if (Math.abs(candidate.target()) > limits.volts())
          throw new IllegalArgumentException("Homing voltage exceeds the session voltage limit");
      }
      case SETPOINT -> {
        if (!(gains.kP() > 0 || gains.kV() > 0))
          throw new IllegalArgumentException(
              "Set kP or kV before a setpoint test (Use fitted gains after characterizing)");
        double margin = profile.stoppingMargin();
        boolean inRange =
            Double.isFinite(candidate.target())
                && (axis.bounded()
                    ? candidate.target() > limits.lower() + margin
                        && candidate.target() < limits.upper() - margin
                    : Math.abs(candidate.target()) <= limits.profileSpeed());
        if (!inRange)
          throw new IllegalArgumentException(
              axis.bounded()
                  ? MechanismProfile.format(
                      "Setpoint must be between %.3f and %.3f %s",
                      limits.lower() + margin, limits.upper() - margin, axis.units)
                  : MechanismProfile.format(
                      "Setpoint must be within ±%.3f %s/s (90%% of the speed limit)",
                      limits.profileSpeed(), axis.units));
      }
      default -> {
        if (!Double.isFinite(candidate.target()) || candidate.target() == 0)
          throw new IllegalArgumentException("Set a nonzero test voltage");
        if (Math.abs(candidate.target()) > limits.volts())
          throw new IllegalArgumentException("Test voltage exceeds the session voltage limit");
        if (candidate.action() == Action.RAMP
            && !(Double.isFinite(candidate.rampRate()) && candidate.rampRate() > 0))
          throw new IllegalArgumentException("Set a positive ramp rate");
      }
    }
  }

  private boolean overCurrent(MechanismIO.MechanismIOInputs inputs) {
    return Arrays.stream(inputs.currentAmps)
        .anyMatch(amps -> Math.abs(amps) > limits.amps() * OVERCURRENT);
  }

  private boolean healthy(MechanismIO.MechanismIOInputs inputs) {
    int expected = profile.motorCount();
    if (inputs.referenceLost
        || inputs.connected.length != expected
        || inputs.faults.length != expected
        || inputs.volts.length != expected
        || inputs.currentAmps.length != expected
        || !Double.isFinite(inputs.position)
        || !Double.isFinite(inputs.velocity)) return false;
    for (int i = 0; i < expected; i++) {
      if (!inputs.connected[i]
          || inputs.faults[i] != 0
          || !Double.isFinite(inputs.volts[i])
          || !Double.isFinite(inputs.currentAmps[i])) return false;
    }
    return true;
  }

  private void clearRuns() {
    fit.clear();
    fitPending = false;
    result = new MechanismCharacterization.Result(null, "0/4 runs collected");
  }

  private void reject(String reason) {
    settingsStatus = reason;
  }

  private void stop(String reason, boolean normalEnd, boolean abnormal) {
    io.neutral();
    requestedVolts = 0;
    armed = false;
    if (active) {
      active = false;
      if (normalEnd && setup.pass() != null) {
        fit.finish(setup.pass(), samples);
        fitPending = true;
      }
      status = reason;
    } else if (abnormal) {
      status = reason;
    }
    if (abnormal) {
      fault.setText(reason);
      fault.set(true);
    }
  }

  String status() {
    return status;
  }

  String settingsStatus() {
    return settingsStatus;
  }

  boolean referenced() {
    return referenced;
  }

  boolean homeArmed() {
    return homeArmed;
  }

  Limits limits() {
    return limits;
  }

  BenchSetup mechanism() {
    return mechanism;
  }

  /** Limits the dashboard should show after this loop, or null. */
  Limits limitsToShow() {
    return limitsToShow;
  }

  Gains gains() {
    return gains;
  }

  /** Gains the dashboard should show after this loop, or null. */
  Gains gainsToShow() {
    return gainsToShow;
  }

  MechanismCharacterization.Result result() {
    return result;
  }

  /** Releases the alert so tests can build another bench in the same process. */
  void close() {
    fault.close();
  }

  String controllerStatus() {
    return operator.connected ? "Connected" : "Disconnected";
  }
}
