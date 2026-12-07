package first.robot.subsystems.example;

import first.robot.Constants;
import first.robot.subsystems.example.BenchProfile.Axis;
import first.robot.subsystems.example.MechanismCharacterization.Pass;
import first.robot.util.FullSubsystem;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Locale;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkString;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.driverstation.RobotState;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/** Owns the single selected mechanism while the robot is running the bench profile. */
public final class MechanismBench extends FullSubsystem {
  enum Action {
    JOG,
    SETPOINT,
    RAMP,
    STEP
  }

  record Setup(Action action, double target, double rampRate) {
    static Setup parse(String value) {
      var fields = value.strip().split("\\s+");
      Action action = Action.valueOf(fields[0].toUpperCase(Locale.ROOT));
      if (fields.length != (action == Action.RAMP ? 3 : 2)) {
        throw new IllegalArgumentException("Expected action, target and ramp rate for RAMP only");
      }
      double target = Double.parseDouble(fields[1]);
      double rampRate = action == Action.RAMP ? Double.parseDouble(fields[2]) : 0;
      if (!Double.isFinite(target)
          || (action != Action.SETPOINT && target == 0)
          || (action == Action.RAMP && (!Double.isFinite(rampRate) || rampRate <= 0))) {
        throw new IllegalArgumentException("Invalid test target or ramp rate");
      }
      return new Setup(action, target, rampRate);
    }

    Pass pass() {
      return switch (action) {
        case RAMP -> target > 0 ? Pass.RAMP_FORWARD : Pass.RAMP_REVERSE;
        case STEP -> target > 0 ? Pass.STEP_FORWARD : Pass.STEP_REVERSE;
        default -> null;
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

  private final BenchProfile profile;
  private final BenchIO io;
  private final Gamepad controller = new Gamepad(0);
  private final OperatorInputsAutoLogged operator = new OperatorInputsAutoLogged();
  private final BenchIOInputsAutoLogged inputs = new BenchIOInputsAutoLogged();
  private final LoggedNetworkString limitsEntry;
  private final LoggedNetworkString setupEntry = new LoggedNetworkString("/Bench/TestRequest", "");
  private final LoggedNetworkString referenceEntry =
      new LoggedNetworkString("/Bench/ReferenceRequest", "");
  private final Alert fault = new Alert("BenchFault", "Bench operation blocked.", Level.HIGH);
  private final MechanismCharacterization fit = new MechanismCharacterization();
  private final ArrayList<MechanismCharacterization.Sample> samples = new ArrayList<>();
  private BenchProfile.Limits limits;
  private Setup setup;
  private String lastLimits;
  private String lastSetup = "";
  private String lastReference = "";
  private String status = "Set up the test while disabled";
  private String settingsStatus = "";
  private boolean configured;
  private boolean configurationAttempted;
  private boolean referenced;
  private boolean armed;
  private boolean active;
  private boolean fitPending;
  private double start;
  private int runId;
  private double requestedVolts;
  private MechanismCharacterization.Result result =
      new MechanismCharacterization.Result(null, "0/4 runs collected");

  public static MechanismBench create(Axis axis, BenchProfile realProfile, Constants.Mode mode) {
    BenchProfile profile = realProfile;
    if (profile == null) {
      if (mode == Constants.Mode.REAL)
        throw new IllegalArgumentException("Set the selected real bench profile");
      profile = BenchProfile.simulation(axis);
    }
    if (profile.axis() != axis)
      throw new IllegalArgumentException("Bench axis and profile must match");
    BenchProfile selected = profile;
    return new MechanismBench(
        selected,
        selectIO(
            mode,
            () -> BenchIO.hardware(selected),
            () -> new MechanismIOSim(selected),
            () -> new BenchIO() {}));
  }

  static BenchIO selectIO(
      Constants.Mode mode,
      Supplier<BenchIO> real,
      Supplier<BenchIO> sim,
      Supplier<BenchIO> replay) {
    return switch (mode) {
      case REAL -> real.get();
      case SIM -> sim.get();
      case REPLAY -> replay.get();
    };
  }

  MechanismBench(BenchProfile profile, BenchIO io) {
    this.profile = profile;
    this.io = io;
    limits = profile.limits();
    lastLimits = limits.display(profile.axis());
    limitsEntry = new LoggedNetworkString("/Bench/LimitRequest", lastLimits);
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
  }

  @Override
  public void periodicAfterScheduler() {
    update(
        operator,
        inputs,
        limitsEntry.get(),
        setupEntry.get(),
        referenceEntry.get(),
        Timer.getTimestamp());
    var gains = result.gains();
    double unitsPerRotation =
        profile.wiring() == null
            ? (profile.axis() == Axis.PIVOT ? 2 * Math.PI : 1.0)
            : profile.wiring().unitsPerMechanismRotation();
    Logger.recordOutput("Bench/Target", profile.axis().name());
    Logger.recordOutput("Bench/Position", inputs.position);
    Logger.recordOutput("Bench/Velocity", inputs.velocity);
    Logger.recordOutput("Bench/AppliedVolts", inputs.volts.length == 0 ? 0 : inputs.volts[0]);
    Logger.recordOutput("Bench/Status", status);
    Logger.recordOutput("Bench/SettingsStatus", settingsStatus);
    Logger.recordOutput("Bench/EffectiveLimits", limits.display(profile.axis()));
    Logger.recordOutput("Bench/LimitFields", limits.fields(profile.axis()));
    Logger.recordOutput("Bench/Active", active);
    Logger.recordOutput("Bench/Referenced", !profile.axis().bounded() || referenced);
    Logger.recordOutput("Bench/RunId", runId);
    Logger.recordOutput("Bench/Action", setup == null ? "" : setup.action().name());
    Logger.recordOutput("Bench/RequestedTarget", setup == null ? 0 : setup.target());
    Logger.recordOutput("Bench/RequestedVolts", requestedVolts);
    Logger.recordOutput("Bench/Fit", result.summary());
    Logger.recordOutput("Bench/CandidatePIDF", gains == null ? "" : gains.display());
    boolean talon =
        profile.wiring() == null
            || profile.wiring().controller() == BenchProfile.Controller.TALON_FX;
    Logger.recordOutput(
        "Bench/TalonVoltageSlot",
        gains == null
            ? ""
            : talon
                ? gains.forTalon(unitsPerRotation).slot()
                : "Not used: MechanismIOSpark converts the mechanism-unit gains for the SPARK");
    Logger.recordOutput("Bench/GainUnits", "V, " + profile.axis().units + ", seconds");
  }

  void update(
      OperatorInputs operator,
      BenchIO.BenchIOInputs inputs,
      String limitRequest,
      String testRequest,
      String referenceRequest,
      double now) {
    requestedVolts = 0;
    if (inputs.referenceLost) {
      configured = false;
      configurationAttempted = false;
      referenced = false;
    }
    boolean healthy = healthy(inputs);
    String previousLimitRequest = lastLimits;
    String previousTestRequest = lastSetup;
    String previousReferenceRequest = lastReference;
    lastLimits = limitRequest;
    lastSetup = testRequest;
    lastReference = referenceRequest;

    if (!operator.enabled) {
      stop("Disabled", false, false);
      if (!configurationAttempted && healthy) {
        configurationAttempted = true;
        configured = io.configure(limits, profile.reviewedGains());
        if (!configured) reject("Motor configuration failed; resubmit limits to retry");
      }
      if (!limitRequest.equals(previousLimitRequest)) applyLimits(limitRequest, healthy);
      if (!testRequest.equals(previousTestRequest)) {
        try {
          Setup candidate = Setup.parse(testRequest);
          validateSetup(candidate);
          setup = candidate;
          settingsStatus = "Accepted " + testRequest;
        } catch (IllegalArgumentException error) {
          setup = null;
          reject(error.getMessage());
        }
      }
      if (!referenceRequest.equals(previousReferenceRequest)) {
        if (referenceRequest.equalsIgnoreCase("clear runs")) {
          clearRuns();
          settingsStatus = "Characterization runs cleared";
        } else if (profile.axis().bounded()
            && referenceRequest.startsWith("REF ")
            && referenceRequest.length() > 4) {
          referenced =
              configured
                  && healthy
                  && Math.abs(inputs.velocity) <= limits.speed() * 0.02
                  && io.reference(profile.reference());
          settingsStatus =
              referenced ? "Reference accepted at " + profile.reference() : "Reference rejected";
        } else {
          reject("Use REF followed by a new number, or CLEAR RUNS");
        }
      }
      if (fitPending) {
        result = fit.fit(profile.axis(), limits.speed());
        fitPending = false;
      }
      return;
    }
    if (!limitRequest.equals(previousLimitRequest)
        || !testRequest.equals(previousTestRequest)
        || !referenceRequest.equals(previousReferenceRequest)) {
      reject("Disable before submitting settings; edit and resubmit while disabled");
    }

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
      if (setup == null || (profile.axis().bounded() && !referenced)) {
        stop(
            setup == null ? "Submit a test while disabled" : "Set a verified position reference",
            false,
            true);
        return;
      }
      try {
        validateSetup(setup);
      } catch (IllegalArgumentException error) {
        stop(error.getMessage(), false, true);
        return;
      }
      if (profile.axis().bounded()
          && (inputs.position < limits.lower() || inputs.position > limits.upper())) {
        stop("Measured position is outside the session bounds", false, true);
        return;
      }
      start = now;
      active = true;
      samples.clear();
      if (setup.pass() != null) {
        fit.discard(setup.pass());
        result = new MechanismCharacterization.Result(null, fit.completed() + "/4 runs collected");
      }
      runId++;
      fault.set(false);
      status = "Running " + setup.action();
    }

    double elapsed = now - start;
    double direction =
        setup.action() == Action.SETPOINT && profile.axis().bounded()
            ? setup.target() - inputs.position
            : setup.target();
    double margin = profile.stoppingMargin();
    boolean travelStop =
        profile.axis().bounded()
            && ((Math.max(direction, inputs.velocity) > 0
                    && inputs.position >= limits.upper() - margin)
                || (Math.min(direction, inputs.velocity) < 0
                    && inputs.position <= limits.lower() + margin));
    boolean speedStop = Math.abs(inputs.velocity) > limits.speed();
    boolean overCurrent =
        Arrays.stream(inputs.currentAmps).anyMatch(amps -> Math.abs(amps) > limits.amps());
    if (overCurrent) {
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
            case SETPOINT -> 0;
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

  private void applyLimits(String request, boolean healthy) {
    try {
      var candidate = BenchProfile.Limits.parse(request, profile.axis());
      if (!candidate.within(profile.limits(), profile.axis(), profile.stoppingMargin())) {
        throw new IllegalArgumentException("Session limits must stay inside the verified envelope");
      }
      if (!healthy)
        throw new IllegalArgumentException("Restore device feedback before applying limits");
      if (!candidate.equals(limits) || !configured) {
        configurationAttempted = true;
        configured = io.configure(candidate, profile.reviewedGains());
        if (!configured)
          throw new IllegalArgumentException("Device rejected limits; resubmit to retry");
        if (!candidate.equals(limits)) clearRuns();
        limits = candidate;
      }
      settingsStatus = "Limits accepted";
    } catch (IllegalArgumentException error) {
      reject(error.getMessage());
    }
  }

  private void validateSetup(Setup candidate) {
    if (candidate.action() != Action.SETPOINT) {
      if (Math.abs(candidate.target()) > limits.volts())
        throw new IllegalArgumentException("Test exceeds voltage limit");
      return;
    }
    if (profile.reviewedGains() == null)
      throw new IllegalArgumentException("Setpoint needs reviewed gains in code");
    double margin = profile.stoppingMargin();
    boolean inRange =
        profile.axis().bounded()
            ? candidate.target() > limits.lower() + margin
                && candidate.target() < limits.upper() - margin
            : Math.abs(candidate.target()) <= limits.speed();
    if (!inRange) throw new IllegalArgumentException("Setpoint exceeds the session envelope");
  }

  private boolean healthy(BenchIO.BenchIOInputs inputs) {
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

  public String status() {
    return status;
  }

  public Axis axis() {
    return profile.axis();
  }

  public String controllerStatus() {
    return operator.connected ? "Connected" : "Disconnected";
  }
}
