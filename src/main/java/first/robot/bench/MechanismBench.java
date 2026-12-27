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
 *   <li>Set reference (disabled only) declares the mechanism is at the profile reference. Set lower
 *       stop and Set upper stop declare it is at that end of the profile travel; doing both also
 *       checks the gear ratio against the measured travel. Auto home arms hard-stop homing for the
 *       next bumper hold. Use fitted gains copies the characterization result into the gain fields.
 * </ul>
 *
 * <p>Motion needs Utility mode, a connected gamepad on port 0, healthy feedback, and a fresh press
 * of the left bumper (the deadman). Releasing it stops. A bounded axis needs a position reference
 * for every test except Auto home.
 */
public final class MechanismBench extends FullSubsystem {
  enum Action {
    JOG,
    STEP,
    RAMP,
    SETPOINT,
    HOME
  }

  /** Homing ignores the first moments of motion, then needs this long at near-zero speed. */
  static final double HOME_SETTLE_SECONDS = 0.2;

  static final double HOME_STALL_SECONDS = 0.25;

  /** Largest stop-to-stop travel error, as a fraction, that still counts as a correct ratio. */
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

  private final MechanismProfile profile;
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
  private Setup setup;
  private String nextRun = "";
  private String status = "Set up the test while disabled";
  private String settingsStatus = "";
  private boolean configured;
  private boolean configurationAttempted;
  private boolean referenced;

  /** The hard stop the position was last set at, or NaN when it was set somewhere else. */
  private double knownStop = Double.NaN;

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

  static MechanismBench create(Axis axis, MechanismProfile realProfile, Constants.Mode mode) {
    MechanismProfile profile;
    if (realProfile != null && realProfile.axis() == axis) {
      profile = realProfile;
    } else if (mode == Constants.Mode.REAL) {
      throw new IllegalArgumentException("Set Bench.REAL_PROFILE to the verified " + axis);
    } else {
      profile = MechanismProfile.simulation(axis);
    }
    return new MechanismBench(
        profile,
        selectIO(
            mode,
            () -> MechanismIO.hardware(profile),
            () -> new MechanismIOSim(profile),
            MechanismIOBlank::new),
        new BenchDashboard(profile));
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
  MechanismBench(MechanismProfile profile, MechanismIO io, BenchDashboard dashboard) {
    this.profile = profile;
    this.axis = profile.axis();
    this.io = io;
    this.dashboard = dashboard;
    var verified = profile.limits();
    // A roller has no travel; the dashboard reports its travel fields as zero.
    limits =
        axis.bounded()
            ? verified
            : new Limits(
                0,
                0,
                verified.speed(),
                verified.acceleration(),
                verified.volts(),
                verified.amps(),
                verified.seconds());
    lastLimitRequest = limits;
    gains = profile.gains() == null ? Gains.ZERO : profile.gains();
    lastGainRequest = gains;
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
    double unitsPerRotation =
        profile.wiring() == null
            ? (axis == Axis.PIVOT ? 2 * Math.PI : 1.0)
            : profile.wiring().unitsPerMechanismRotation();
    var candidate = result.gains();
    Logger.recordOutput("Bench/Target", axis.name());
    Logger.recordOutput("Bench/Position", inputs.position);
    Logger.recordOutput("Bench/Velocity", inputs.velocity);
    Logger.recordOutput("Bench/AppliedVolts", inputs.volts.length == 0 ? 0 : inputs.volts[0]);
    Logger.recordOutput("Bench/Status", status);
    Logger.recordOutput("Bench/SettingsStatus", settingsStatus);
    Logger.recordOutput("Bench/NextRun", nextRun);
    Logger.recordOutput("Bench/EffectiveLimits", limits.display(axis));
    Logger.recordOutput("Bench/VerifiedLimits", profile.limits().display(axis));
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
    boolean talon =
        profile.wiring() == null
            || profile.wiring().controller() == MechanismProfile.Controller.TALON_FX;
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
    if (inputs.referenceLost) {
      configured = false;
      configurationAttempted = false;
      referenced = false;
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
        configured = io.configure(limits, gains);
        if (!configured) reject("Motor configuration failed; edit a limit to retry");
      }
      applyLimits(request.limits(), healthy);
      if (request.setReference()) setReference(profile.reference(), inputs, healthy);
      if (request.setLowerStop()) setStop(profile.limits().lower(), inputs, healthy);
      if (request.setUpperStop()) setStop(profile.limits().upper(), inputs, healthy);
      if (fitPending) {
        result = fit.fit(axis, limits.speed());
        fitPending = false;
      }
      return;
    }
    if (!request.limits().equals(lastLimitRequest)) {
      settingsStatus = "Limit changes apply when disabled";
    }
    if (request.setReference() || request.setLowerStop() || request.setUpperStop())
      reject("Disable before setting the reference");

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
    boolean travelStop =
        axis.bounded()
            && ((Math.max(direction, inputs.velocity) > 0
                    && inputs.position >= limits.upper() - margin)
                || (Math.min(direction, inputs.velocity) < 0
                    && inputs.position <= limits.lower() + margin));
    boolean speedStop = Math.abs(inputs.velocity) > limits.speed();
    if (overCurrent(inputs)) {
      stop("Current limit exceeded", false, true);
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
    Setup candidate = homeArmed ? homeSetup() : requestedSetup(request);
    try {
      validateSetup(candidate);
    } catch (IllegalArgumentException error) {
      stop(error.getMessage(), false, true);
      return false;
    }
    if (candidate.action() == Action.HOME) {
      // The position is unknown until the stall. Give the encoder a value on the far side of the
      // travel so the controller's soft limits cannot block the move toward the stop.
      double span = profile.limits().upper() - profile.limits().lower();
      double away =
          candidate.target() < 0
              ? profile.limits().upper() + span
              : profile.limits().lower() - span;
      referenced = false;
      if (!io.reference(away)) {
        stop("Motor rejected the homing start", false, true);
        return false;
      }
      stallSince = Double.NaN;
    } else {
      if (axis.bounded() && !referenced) {
        stop("Set the position reference or press Auto home first", false, true);
        return false;
      }
      if (axis.bounded()
          && (inputs.position < limits.lower() || inputs.position > limits.upper())) {
        stop("Measured position is outside the session bounds", false, true);
        return false;
      }
    }
    setup = candidate;
    start = now;
    active = true;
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
    double stallSpeed = Math.max(1e-3, profile.limits().speed() * 0.02);
    boolean stalled = elapsed >= HOME_SETTLE_SECONDS && Math.abs(inputs.velocity) <= stallSpeed;
    if (!stalled) {
      stallSince = Double.NaN;
    } else if (Double.isNaN(stallSince)) {
      stallSince = now;
    }
    if (stalled && now - stallSince >= HOME_STALL_SECONDS) {
      io.neutral();
      referenced = io.reference(profile.reference());
      if (referenced) homeArmed = false;
      rememberStop(profile.reference());
      stop(
          referenced
              ? "Homed at " + profile.reference() + " " + axis.units
              : "Reached the stop but the motor rejected the reference",
          false,
          !referenced);
      return;
    }
    requestedVolts = setup.target();
    if (!io.voltage(requestedVolts)) stop("Motor rejected command", false, true);
  }

  private Setup homeSetup() {
    return new Setup(Action.HOME, profile.homing() == null ? 0 : profile.homing().volts(), 0);
  }

  private static Setup requestedSetup(BenchDashboard.State request) {
    return switch (request.test()) {
      case SETPOINT -> new Setup(Action.SETPOINT, request.setpoint(), 0);
      case RAMP -> new Setup(Action.RAMP, request.volts(), request.rampRate());
      default -> new Setup(request.test(), request.volts(), 0);
    };
  }

  private String describeNextRun(BenchDashboard.State request) {
    Setup next = homeArmed ? homeSetup() : requestedSetup(request);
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

  private void applyLimits(Limits requested, boolean healthy) {
    if (requested.equals(lastLimitRequest)) return;
    if (!healthy) {
      reject("Restore device feedback before changing limits");
      return;
    }
    lastLimitRequest = requested;
    if (!requested.within(profile.limits(), axis, profile.stoppingMargin())) {
      reject("Limits must stay inside the verified profile: " + profile.limits().display(axis));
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

  private void setReference(
      double position, MechanismIO.MechanismIOInputs inputs, boolean healthy) {
    if (!axis.bounded()) {
      reject("A roller has no position reference");
      return;
    }
    referenced = canReference(inputs, healthy) && io.reference(position);
    rememberStop(position);
    settingsStatus =
        referenced
            ? "Reference set: position is now " + position + " " + axis.units
            : "Reference rejected: the motor must be configured, healthy and still";
  }

  /**
   * Declares that the mechanism is at one end of the profile travel. When the position was already
   * set at the other end, the distance measured between them must match the profile first. A
   * mismatch means every position away from the stop is wrong, so it clears the reference.
   */
  private void setStop(double stop, MechanismIO.MechanismIOInputs inputs, boolean healthy) {
    boolean checkTravel = referenced && !Double.isNaN(knownStop) && knownStop != stop;
    if (!checkTravel || !canReference(inputs, healthy)) {
      setReference(stop, inputs, healthy);
      return;
    }
    double measured = Math.abs(inputs.position - knownStop);
    double expected = Math.abs(stop - knownStop);
    double scale = (inputs.position - knownStop) / (stop - knownStop);
    if (Math.abs(scale) < TRAVEL_TOLERANCE) {
      reject("Position has not changed since the other stop. Move to this stop first");
      return;
    }
    String travel =
        MechanismProfile.format("%.3f of %.3f %s travel", measured, expected, axis.units);
    if (Math.abs(scale - 1) <= TRAVEL_TOLERANCE) {
      setReference(stop, inputs, healthy);
      if (referenced) settingsStatus = "Gear ratio OK: measured " + travel;
      return;
    }
    referenced = false;
    if (scale < 0) {
      reject("Wrong direction: position moved away from this stop. Flip clockwisePositive");
    } else if (profile.wiring() == null) {
      reject(MechanismProfile.format("Wrong gear ratio: measured %s", travel));
    } else {
      double ratio = profile.wiring().motorRotationsPerMechanismRotation();
      reject(
          MechanismProfile.format(
              "Wrong gear ratio: measured %s. Try %.4g instead of %.4g",
              travel, ratio * scale, ratio));
    }
  }

  private boolean canReference(MechanismIO.MechanismIOInputs inputs, boolean healthy) {
    return configured && healthy && Math.abs(inputs.velocity) <= limits.speed() * 0.02;
  }

  private void rememberStop(double position) {
    var travel = profile.limits();
    boolean atStop = position == travel.lower() || position == travel.upper();
    knownStop = referenced && atStop ? position : Double.NaN;
  }

  private void toggleHome() {
    if (!axis.bounded() || profile.homing() == null) {
      reject("Auto home needs MechanismProfile.Homing in the profile, at the reference hard stop");
      return;
    }
    homeArmed = !homeArmed;
    settingsStatus =
        homeArmed
            ? "Auto home armed: enable Utility and hold the left bumper"
            : "Auto home cancelled; the next hold runs the selected test";
  }

  private void validateSetup(Setup candidate) {
    switch (candidate.action()) {
      case HOME -> {
        if (candidate.target() == 0)
          throw new IllegalArgumentException("Profile has no homing voltage");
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
    return Arrays.stream(inputs.currentAmps).anyMatch(amps -> Math.abs(amps) > limits.amps());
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
