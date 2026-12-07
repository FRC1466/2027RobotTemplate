package first.robot.subsystems.example;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkClosedLoopController.ArbFFUnits;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.trajectory.TrapezoidProfile;

/**
 * SPARK MAX (NEO, NEO 550) or SPARK Flex (NEO Vortex) leader and optional follower for an elevator,
 * pivot, or roller. It exposes the same mechanism-side quantities as {@link MechanismIOTalonFX}.
 *
 * <p>Motion is profiled on the robot controller, not with MAXMotion: a WPILib {@link
 * TrapezoidProfile} (or an acceleration-limited velocity ramp for a roller) advances one loop at a
 * time, the feedforward {@code kS + kV·v + kA·a + kG} is computed here in volts, and the SPARK's
 * onboard PID tracks the profiled position or velocity with that feedforward added. The profile is
 * visible in {@code Bench/Mechanism/Setpoint} and starts from the measured state.
 *
 * <p>REVLib 2027 removed encoder conversion factors, so the SPARK reports motor rotations and RPM.
 * This class applies the gear ratio and mechanism units exactly once, here. Feedback gains in the
 * profile are in mechanism units and are converted by {@link #sparkGains}.
 */
public final class MechanismIOSpark implements BenchIO {
  /** Voltage compensation makes the SPARK's duty-cycle PID output equal volts / NOMINAL_VOLTS. */
  static final double NOMINAL_VOLTS = 12.0;

  /** REV runs the onboard PID loop every 1 ms; kI and kD act per loop, not per second. */
  static final double PID_PERIOD_SECONDS = 0.001;

  /** The robot loop period. Each setpoint call advances the profile by one loop. */
  static final double LOOP_PERIOD_SECONDS = 0.020;

  private static final SparkBase.Faults NO_FAULTS = new SparkBase.Faults(0);
  private static final SparkBase.Warnings NO_WARNINGS = new SparkBase.Warnings(0);

  private final BenchProfile profile;
  private final BenchProfile.Controller controllerType;
  private final SparkBase leader;
  private final SparkBase[] motors;
  private final RelativeEncoder encoder;
  private final SparkClosedLoopController controller;
  private final double unitsPerMotorRotation;
  private boolean configured;
  private boolean referenceValid;
  private BenchProfile.Limits limits;
  private BenchProfile.Gains gains;
  private double position;
  private double velocity;
  private TrapezoidProfile trapezoid;
  private TrapezoidProfile.State state = new TrapezoidProfile.State();
  private boolean tracking;

  public MechanismIOSpark(BenchProfile profile) {
    profile.validateReal();
    var wiring = profile.wiring();
    if (!wiring.controller().rev())
      throw new IllegalArgumentException("Expected a SPARK MAX or SPARK Flex profile");
    this.profile = profile;
    controllerType = wiring.controller();
    CANPort port = CANPort.valueOf(wiring.bus());
    leader = create(controllerType, port, wiring.leader());
    motors =
        wiring.follower() < 0
            ? new SparkBase[] {leader}
            : new SparkBase[] {leader, create(controllerType, port, wiring.follower())};
    encoder = leader.getEncoder();
    controller = leader.getClosedLoopController();
    unitsPerMotorRotation =
        wiring.unitsPerMechanismRotation() / wiring.motorRotationsPerMechanismRotation();
    configure(profile.limits(), profile.reviewedGains());
  }

  private static SparkBase create(BenchProfile.Controller type, CANPort port, int id) {
    return type == BenchProfile.Controller.SPARK_FLEX
        ? new SparkFlex(port, id, MotorType.kBrushless)
        : new SparkMax(port, id, MotorType.kBrushless);
  }

  private SparkBaseConfig newConfig() {
    return controllerType == BenchProfile.Controller.SPARK_FLEX
        ? new SparkFlexConfig()
        : new SparkMaxConfig();
  }

  @Override
  public void updateInputs(BenchIOInputs inputs) {
    if (inputs.connected.length != motors.length) {
      inputs.connected = new boolean[motors.length];
      inputs.faults = new int[motors.length];
      inputs.volts = new double[motors.length];
      inputs.currentAmps = new double[motors.length];
      inputs.temperatureCelsius = new double[motors.length];
    }
    var positionSignal = encoder.getPosition();
    var velocitySignal = encoder.getVelocity();
    boolean sensorHealthy = positionSignal.isValid() && velocitySignal.isValid();
    position = positionSignal.get(Double.NaN) * unitsPerMotorRotation;
    velocity = velocitySignal.get(Double.NaN) / 60.0 * unitsPerMotorRotation;
    inputs.position = position;
    inputs.velocity = velocity;
    boolean bounded = profile.axis().bounded();
    inputs.setpoint =
        tracking ? (bounded ? state.position : state.velocity) : (bounded ? position : velocity);

    // A SPARK that rebooted loses its non-persisted configuration, follower mode, and encoder
    // position. Report it once, like Phoenix's hasResetOccurred(), and clear the sticky flag so the
    // bench can reconfigure and require a new reference.
    inputs.referenceLost = false;
    for (int i = 0; i < motors.length; i++) {
      SparkBase motor = motors[i];
      if (motor.getStickyWarnings().get(NO_WARNINGS).hasReset) {
        motor.clearFaults();
        inputs.referenceLost = true;
      }
      var current = motor.getOutputCurrent();
      var faults = motor.getFaults();
      inputs.connected[i] = current.isValid() && faults.isValid() && (i != 0 || sensorHealthy);
      inputs.faults[i] = faults.get(NO_FAULTS).rawBits;
      inputs.volts[i] = motor.getAppliedOutput().get(0.0) * motor.getBusVoltage().get(0.0);
      inputs.currentAmps[i] = current.get(0.0);
      inputs.temperatureCelsius[i] = motor.getMotorTemperature().get(0.0);
    }
    if (inputs.referenceLost) {
      referenceValid = false;
      configured = false;
    }
  }

  @Override
  public boolean configure(BenchProfile.Limits limits, BenchProfile.Gains gains) {
    neutral();
    configured = false;
    this.limits = limits;
    this.gains = gains;
    trapezoid =
        new TrapezoidProfile(
            new TrapezoidProfile.Constraints(limits.speed(), limits.acceleration()));
    var wiring = profile.wiring();
    int amps = (int) Math.floor(limits.amps());

    if (motors.length == 2) {
      var follower = newConfig();
      follower
          .idleMode(IdleMode.kBrake)
          .smartCurrentLimit(amps)
          .voltageCompensation(NOMINAL_VOLTS)
          .follow(leader, wiring.followerOpposed());
      if (!ok(
          motors[1].configure(
              follower, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters)))
        return false;
    }

    var config = newConfig();
    config
        .idleMode(IdleMode.kBrake)
        .inverted(wiring.clockwisePositive())
        .smartCurrentLimit(amps)
        .voltageCompensation(NOMINAL_VOLTS);
    config
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .outputRange(-limits.volts() / NOMINAL_VOLTS, limits.volts() / NOMINAL_VOLTS);
    boolean bounded = profile.axis().bounded();
    config
        .softLimit
        .forwardSoftLimitEnabled(bounded)
        .reverseSoftLimitEnabled(bounded)
        .forwardSoftLimit(bounded ? limits.upper() / unitsPerMotorRotation : 0)
        .reverseSoftLimit(bounded ? limits.lower() / unitsPerMotorRotation : 0);
    if (gains != null) {
      // Feedforward stays on the robot controller; the SPARK runs feedback only.
      var feedback = sparkGains(gains, unitsPerMotorRotation, bounded);
      config.closedLoop.pid(feedback.kP(), feedback.kI(), feedback.kD());
    }
    configured =
        ok(
            leader.configure(
                config, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters));
    if (configured) {
      for (SparkBase motor : motors) motor.clearFaults();
    }
    return configured;
  }

  /**
   * Converts mechanism-unit feedback gains (volts per mechanism unit of error) to SPARK native
   * units. Position error is in motor rotations and velocity error in RPM. PID output is a duty
   * cycle that voltage compensation scales to {@link #NOMINAL_VOLTS}; kI and kD act per 1 ms loop.
   * The feedforward gains are returned unchanged because {@link #feedforward} applies them in
   * mechanism units.
   */
  static BenchProfile.Gains sparkGains(
      BenchProfile.Gains gains, double unitsPerMotorRotation, boolean positionControl) {
    double unitsPerNativeError =
        positionControl ? unitsPerMotorRotation : unitsPerMotorRotation / 60.0;
    double pid = unitsPerNativeError / NOMINAL_VOLTS;
    return new BenchProfile.Gains(
        gains.kP() * pid,
        gains.kI() * pid * PID_PERIOD_SECONDS,
        gains.kD() * pid / PID_PERIOD_SECONDS,
        gains.kS(),
        gains.kV(),
        gains.kA(),
        gains.kG());
  }

  /**
   * Feedforward volts for a profiled state in mechanism units. Pivot zero is horizontal, so gravity
   * follows cos(angle); an elevator sees a constant kG; a roller has none.
   */
  static double feedforward(
      BenchProfile.Gains gains,
      BenchProfile.Axis axis,
      double position,
      double velocity,
      double acceleration) {
    if (gains == null) return 0;
    double gravity =
        switch (axis) {
          case PIVOT -> gains.kG() * Math.cos(position);
          case ELEVATOR -> gains.kG();
          case ROLLER -> 0;
        };
    return gains.kS() * Math.signum(velocity)
        + gains.kV() * velocity
        + gains.kA() * acceleration
        + gravity;
  }

  @Override
  public boolean reference(double position) {
    referenceValid =
        configured
            && profile.axis().bounded()
            && ok(encoder.setPosition(position / unitsPerMotorRotation));
    return referenceValid;
  }

  private boolean canRun() {
    return configured && (!profile.axis().bounded() || referenceValid);
  }

  @Override
  public boolean voltage(double volts) {
    tracking = false;
    return Double.isFinite(volts)
        && canRun()
        && ok(
            controller.setSetpoint(
                Math.clamp(volts, -limits.volts(), limits.volts()), ControlType.kVoltage));
  }

  @Override
  public boolean setpoint(double target) {
    if (!Double.isFinite(target) || !canRun()) {
      tracking = false;
      return false;
    }
    if (!tracking) {
      // Start the profile from where the mechanism actually is.
      state = new TrapezoidProfile.State(position, velocity);
      tracking = true;
    }
    var axis = profile.axis();
    TrapezoidProfile.State next;
    if (axis.bounded()) {
      var goal = new TrapezoidProfile.State(Math.clamp(target, limits.lower(), limits.upper()), 0);
      next = trapezoid.calculate(LOOP_PERIOD_SECONDS, state, goal);
    } else {
      double speed = Math.clamp(target, -limits.speed(), limits.speed());
      double step = limits.acceleration() * LOOP_PERIOD_SECONDS;
      next =
          new TrapezoidProfile.State(
              0, state.velocity + Math.clamp(speed - state.velocity, -step, step));
    }
    double acceleration = (next.velocity - state.velocity) / LOOP_PERIOD_SECONDS;
    double volts = feedforward(gains, axis, next.position, next.velocity, acceleration);
    state = next;
    return ok(
        axis.bounded()
            ? controller.setSetpoint(
                next.position / unitsPerMotorRotation,
                ControlType.kPosition,
                ClosedLoopSlot.kSlot0,
                volts,
                ArbFFUnits.kVoltage)
            : controller.setSetpoint(
                next.velocity / unitsPerMotorRotation * 60.0,
                ControlType.kVelocity,
                ClosedLoopSlot.kSlot0,
                volts,
                ArbFFUnits.kVoltage));
  }

  @Override
  public void neutral() {
    tracking = false;
    // The follower mirrors the leader, so stopping the leader stops both.
    leader.stopMotor();
  }

  private static boolean ok(REVLibError error) {
    return error == REVLibError.kOk;
  }
}
