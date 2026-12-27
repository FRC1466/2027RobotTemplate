package first.robot.subsystems.mechanism;

import java.util.Arrays;

/**
 * Simulated elevator, pivot or roller.
 *
 * <p>The plant is the profile's feedforward model: {@code V = kS·sign(v) + kV·v + kA·a + gravity}.
 * When those gains come from bench characterization, the simulator moves like the measured
 * mechanism, so simulated auto timing reflects it. The plant is fixed when this object is built;
 * gains changed later (for example from the bench dashboard) only change the simulated controller,
 * the way they would on the robot.
 *
 * <p>Closed-loop control matches {@link MechanismIOSpark}: a robot-side {@link ProfiledReference}
 * with feedforward and PID on the profiled state. The profile's verified travel limits are hard
 * stops. Like a relative encoder, a bounded axis reads zero at startup until {@link #reference}
 * declares where it is. Each motor's current follows {@code (V - kV·v)} scaled by the motor's stall
 * current and is held to the current limit.
 */
public final class MechanismIOSim implements MechanismIO {
  private static final double PERIOD = 0.020;
  private static final int SUBSTEPS = 20;

  /** The simulated mechanism's voltage model in mechanism units. */
  public record Plant(double kS, double kV, double kA, double kG) {
    /**
     * The profile's feedforward when it has a usable kV and kA, otherwise a generic mechanism. A
     * roller never has gravity.
     */
    public static Plant of(MechanismProfile profile) {
      var gains = profile.gains();
      var axis = profile.axis();
      if (gains != null && gains.valid() && gains.kV() > 0 && gains.kA() > 0) {
        return new Plant(gains.kS(), gains.kV(), gains.kA(), axis.bounded() ? gains.kG() : 0);
      }
      return new Plant(
          0.2,
          1.0,
          0.15,
          switch (axis) {
            case ELEVATOR -> 0.7;
            case PIVOT -> 0.6;
            case ROLLER -> 0;
          });
    }
  }

  private final MechanismProfile profile;
  private final Plant plant;
  private final double ampsPerVolt;
  private final ProfiledReference reference;
  private MechanismProfile.Limits limits;
  private MechanismProfile.Gains gains;
  private double position;
  private double velocity;
  private double encoderOffset;
  private double scale;
  private double request;
  private double integral;
  private boolean active;
  private boolean closedLoop;

  public MechanismIOSim(MechanismProfile profile) {
    this(profile, profile);
  }

  /**
   * Simulates {@code profile} while the robot believes {@code assumed}. Bench mode starts without
   * the gearing, direction or travel, so its encoder and voltage differ from the true mechanism
   * until {@link #configure(MechanismProfile, MechanismProfile.Limits, MechanismProfile.Gains)}.
   */
  public MechanismIOSim(MechanismProfile profile, MechanismProfile assumed) {
    this.profile = profile;
    scale = scale(assumed);
    plant = Plant.of(profile);
    ampsPerVolt = stallAmps(profile.wiring()) / 12.0;
    reference = new ProfiledReference(profile.axis());
    limits = assumed.limits();
    gains = assumed.gains();
    reference.limits(limits);
    position = profile.reference();
    encoderOffset = profile.axis().bounded() ? position * scale : 0;
  }

  /** Reported units per true unit; negative when the assumed direction is backward. */
  private double scale(MechanismProfile assumed) {
    if (assumed == profile || assumed.wiring() == null || profile.wiring() == null) return 1;
    return unitsPerTurn(assumed.wiring()) / unitsPerTurn(profile.wiring());
  }

  private static double unitsPerTurn(MechanismProfile.Wiring wiring) {
    double units = wiring.unitsPerMechanismRotation() / wiring.motorRotationsPerMechanismRotation();
    return wiring.clockwisePositive() ? -units : units;
  }

  /** Stall current at 12 V for one motor of the profile's type. Kraken X60 when unknown. */
  private static double stallAmps(MechanismProfile.Wiring wiring) {
    if (wiring == null) return 366;
    return switch (wiring.controller()) {
      case TALON_FX -> 366;
      case SPARK_MAX -> 105;
      case SPARK_FLEX -> 211;
    };
  }

  public Plant plant() {
    return plant;
  }

  private double measured() {
    return position * scale - encoderOffset;
  }

  @Override
  public void updateInputs(MechanismIOInputs inputs) {
    double volts = 0;
    double measuredVelocity = velocity * scale;
    if (active && closedLoop) {
      var axis = profile.axis();
      var next = reference.step(request, measured(), measuredVelocity, PERIOD);
      double error = axis.bounded() ? next.position - measured() : next.velocity - measuredVelocity;
      integral += error * PERIOD;
      volts =
          gains.feedforward(axis, next.position, next.velocity, reference.acceleration())
              + gains.kP() * error
              + gains.kI() * integral
              + (axis.bounded() ? gains.kD() * (next.velocity - measuredVelocity) : 0);
    } else if (active) {
      volts = request;
    }
    volts = Math.clamp(volts, -limits.volts(), limits.volts());

    double amps = 0;
    double applied = 0;
    double direction = Math.signum(scale);
    if (active) {
      double maxDrive = limits.amps() / ampsPerVolt;
      for (int i = 0; i < SUBSTEPS; i++) {
        double backEmf = plant.kV() * velocity;
        double drive = Math.clamp(volts * direction - backEmf, -maxDrive, maxDrive);
        amps = Math.min(Math.abs(drive) * ampsPerVolt, limits.amps());
        applied += (backEmf + drive) * direction / SUBSTEPS;
        step(backEmf + drive, PERIOD / SUBSTEPS);
      }
    } else {
      // Brake mode with a safe neutral: the mechanism holds where it is.
      velocity = 0;
    }

    int count = profile.motorCount();
    inputs.connected = new boolean[count];
    inputs.faults = new int[count];
    Arrays.fill(inputs.connected, true);
    inputs.referenceLost = false;
    inputs.position = measured();
    inputs.velocity = velocity * scale;
    var state = reference.state();
    inputs.setpoint =
        active && closedLoop
            ? (profile.axis().bounded() ? state.position : state.velocity)
            : (profile.axis().bounded() ? inputs.position : inputs.velocity);
    inputs.volts = new double[count];
    inputs.currentAmps = new double[count];
    inputs.temperatureCelsius = new double[count];
    // A motor controller at its current limit lowers the voltage, and reports the lowered value.
    Arrays.fill(inputs.volts, applied);
    Arrays.fill(inputs.currentAmps, amps);
    Arrays.fill(inputs.temperatureCelsius, 25);
  }

  /** Advances the plant. The velocity update is exact for the linear part, so it stays stable. */
  private void step(double volts, double dt) {
    double gravity =
        switch (profile.axis()) {
          case ELEVATOR -> plant.kG();
          case PIVOT -> plant.kG() * Math.cos(position);
          case ROLLER -> 0;
        };
    double drive = volts - gravity;
    if (velocity == 0 && Math.abs(drive) <= plant.kS()) return; // static friction holds it
    double direction = velocity != 0 ? Math.signum(velocity) : Math.signum(drive);
    double steady = (drive - plant.kS() * direction) / plant.kV();
    double next = steady + (velocity - steady) * Math.exp(-dt * plant.kV() / plant.kA());
    // Friction cannot reverse the motion by itself; stop at zero and re-evaluate.
    if (velocity != 0 && Math.signum(next) != Math.signum(velocity)) next = 0;
    position += 0.5 * (velocity + next) * dt;
    velocity = next;
    if (profile.axis().bounded()) {
      double clamped = Math.clamp(position, profile.limits().lower(), profile.limits().upper());
      if (clamped != position) velocity = 0;
      position = clamped;
    }
  }

  @Override
  public boolean configure(
      MechanismProfile profile, MechanismProfile.Limits limits, MechanismProfile.Gains gains) {
    scale = scale(profile);
    return configure(limits, gains);
  }

  @Override
  public boolean configure(MechanismProfile.Limits limits, MechanismProfile.Gains gains) {
    neutral();
    this.limits = limits;
    this.gains = gains;
    reference.limits(limits);
    return true;
  }

  @Override
  public boolean updateGains(MechanismProfile.Gains gains) {
    this.gains = gains;
    return true;
  }

  @Override
  public boolean reference(double position) {
    encoderOffset = this.position * scale - position;
    return true;
  }

  @Override
  public boolean voltage(double volts) {
    request = volts;
    closedLoop = false;
    reference.reset();
    active = true;
    return true;
  }

  @Override
  public boolean setpoint(double target) {
    if (gains == null || !Double.isFinite(target)) return false;
    if (!active || !closedLoop) {
      reference.reset();
      integral = 0;
    }
    request = target;
    closedLoop = true;
    active = true;
    return true;
  }

  @Override
  public void neutral() {
    active = false;
    closedLoop = false;
    reference.reset();
  }
}
