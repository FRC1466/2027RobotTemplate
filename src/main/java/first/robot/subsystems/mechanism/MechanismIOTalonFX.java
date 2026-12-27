package first.robot.subsystems.mechanism;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import org.wpilib.hardware.bus.CANPort;

/** Talon FX leader and optional follower for an elevator, pivot, or roller. */
public final class MechanismIOTalonFX implements MechanismIO {
  private static final double MAX_SIGNAL_AGE = 0.10;

  private record Motor(
      TalonFX device,
      StatusSignal<?> volts,
      StatusSignal<?> current,
      StatusSignal<?> temperature,
      StatusSignal<Integer> faults) {
    Motor(TalonFX device) {
      this(
          device,
          device.getMotorVoltage(),
          device.getStatorCurrent(),
          device.getDeviceTemp(),
          device.getFaultField());
      BaseStatusSignal.setUpdateFrequencyForAll(50, volts, current, temperature, faults);
    }
  }

  private MechanismProfile profile;
  private final Motor[] motors;
  private final TalonFX leader;
  private double unitsPerRotation;
  private final StatusSignal<?> position;
  private final StatusSignal<?> velocity;
  private final StatusSignal<Double> closedLoopReference;
  private final NeutralOut neutral = new NeutralOut();
  private final VoltageOut voltage = new VoltageOut(0);
  private final MotionMagicVoltage positionControl = new MotionMagicVoltage(0);
  private final MotionMagicVelocityVoltage velocityControl = new MotionMagicVelocityVoltage(0);
  private final Follower followerControl;
  private boolean following;
  private boolean referenceValid;
  private boolean configured;
  private MechanismProfile.Limits limits;

  public MechanismIOTalonFX(MechanismProfile profile) {
    profile.validate();
    this.profile = profile;
    var wiring = profile.wiring();
    CANBus bus = bus(wiring.bus());
    leader = new TalonFX(wiring.leader(), bus);
    motors =
        wiring.follower() < 0
            ? new Motor[] {new Motor(leader)}
            : new Motor[] {new Motor(leader), new Motor(new TalonFX(wiring.follower(), bus))};
    unitsPerRotation = wiring.unitsPerMechanismRotation();
    position = leader.getPosition();
    velocity = leader.getVelocity();
    closedLoopReference = leader.getClosedLoopReference();
    BaseStatusSignal.setUpdateFrequencyForAll(50, position, velocity, closedLoopReference);
    followerControl =
        new Follower(
            wiring.leader(),
            wiring.followerOpposed() ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned);
    configure(profile.limits(), profile.gains());
  }

  /** A SystemCore port such as {@code CAN_S0}, or the name of a CANivore. */
  private static CANBus bus(String name) {
    try {
      return new CANBus(CANPort.valueOf(name));
    } catch (IllegalArgumentException notAPort) {
      return new CANBus(name);
    }
  }

  @Override
  public void updateInputs(MechanismIOInputs inputs) {
    if (inputs.connected.length != motors.length) {
      inputs.connected = new boolean[motors.length];
      inputs.faults = new int[motors.length];
      inputs.volts = new double[motors.length];
      inputs.currentAmps = new double[motors.length];
      inputs.temperatureCelsius = new double[motors.length];
    }
    boolean sensorHealthy =
        BaseStatusSignal.refreshAll(position, velocity).isOK()
            && position.getTimestamp().getLatency() <= MAX_SIGNAL_AGE
            && velocity.getTimestamp().getLatency() <= MAX_SIGNAL_AGE;
    inputs.position = position.getValueAsDouble() * unitsPerRotation;
    inputs.velocity = velocity.getValueAsDouble() * unitsPerRotation;
    inputs.setpoint = closedLoopReference.refresh().getValueAsDouble() * unitsPerRotation;
    inputs.referenceLost = leader.hasResetOccurred();
    if (inputs.referenceLost) {
      referenceValid = false;
      configured = false;
    }
    for (int i = 0; i < motors.length; i++) {
      Motor motor = motors[i];
      boolean refreshed =
          BaseStatusSignal.refreshAll(motor.volts, motor.current, motor.temperature, motor.faults)
              .isOK();
      boolean reset = i > 0 && motor.device.hasResetOccurred();
      if (reset) {
        following = false;
        configured = false;
        inputs.referenceLost = true;
      }
      inputs.connected[i] =
          refreshed
              && motor.current.getTimestamp().getLatency() <= MAX_SIGNAL_AGE
              && (i != 0 || sensorHealthy);
      inputs.faults[i] = motor.faults.getValue();
      inputs.volts[i] = motor.volts.getValueAsDouble();
      inputs.currentAmps[i] = motor.current.getValueAsDouble();
      inputs.temperatureCelsius[i] = motor.temperature.getValueAsDouble();
    }
  }

  @Override
  public boolean configure(
      MechanismProfile profile, MechanismProfile.Limits limits, MechanismProfile.Gains gains) {
    profile.validate();
    neutral();
    referenceValid = false;
    this.profile = profile;
    unitsPerRotation = profile.wiring().unitsPerMechanismRotation();
    return configure(limits, gains);
  }

  /** True once an elevator or pivot has a measured travel to protect. */
  private boolean travelLimited() {
    return profile.axis().bounded() && limits.travelKnown();
  }

  @Override
  public boolean configure(MechanismProfile.Limits limits, MechanismProfile.Gains gains) {
    neutral();
    configured = false;
    this.limits = limits;
    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.MotorOutput.Inverted =
        profile.wiring().clockwisePositive()
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
    config.CurrentLimits.StatorCurrentLimit = limits.amps();
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.Voltage.PeakForwardVoltage = limits.volts();
    config.Voltage.PeakReverseVoltage = -limits.volts();
    if (motors.length == 2 && !motors[1].device.getConfigurator().apply(config, 0.1).isOK())
      return false;

    config.Feedback.SensorToMechanismRatio = profile.wiring().motorRotationsPerMechanismRotation();
    config.MotionMagic.MotionMagicCruiseVelocity = limits.profileSpeed() / unitsPerRotation;
    config.MotionMagic.MotionMagicAcceleration = limits.acceleration() / unitsPerRotation;
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = travelLimited();
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = travelLimited();
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
        travelLimited() ? limits.upper() / unitsPerRotation : 0;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold =
        travelLimited() ? limits.lower() / unitsPerRotation : 0;
    writeSlot(config.Slot0, gains);
    configured = leader.getConfigurator().apply(config, 0.1).isOK();
    return configured;
  }

  @Override
  public boolean updateGains(MechanismProfile.Gains gains) {
    // Applying only Slot0 leaves the active control request running.
    var slot = new Slot0Configs();
    writeSlot(slot, gains);
    return leader.getConfigurator().apply(slot, 0.05).isOK();
  }

  private void writeSlot(Slot0Configs slot, MechanismProfile.Gains gains) {
    slot.GravityType =
        profile.axis() == MechanismProfile.Axis.PIVOT
            ? GravityTypeValue.Arm_Cosine
            : GravityTypeValue.Elevator_Static;
    if (gains == null) return;
    var talon = gains.forTalon(unitsPerRotation);
    slot.withKP(talon.kP())
        .withKI(talon.kI())
        .withKD(talon.kD())
        .withKS(talon.kS())
        .withKV(talon.kV())
        .withKA(talon.kA())
        .withKG(talon.kG());
  }

  @Override
  public boolean reference(double position) {
    referenceValid =
        configured
            && profile.axis().bounded()
            && leader.setPosition(position / unitsPerRotation, 0.1).isOK();
    return referenceValid;
  }

  private boolean canRun() {
    if (!configured || (travelLimited() && !referenceValid)) return false;
    if (motors.length == 2 && !following) {
      following = motors[1].device.setControl(followerControl).isOK();
      return following;
    }
    return true;
  }

  @Override
  public boolean voltage(double volts) {
    return Double.isFinite(volts)
        && canRun()
        && leader
            .setControl(voltage.withOutput(Math.clamp(volts, -limits.volts(), limits.volts())))
            .isOK();
  }

  @Override
  public boolean setpoint(double target) {
    if (!Double.isFinite(target) || !canRun()) return false;
    if (profile.axis().bounded()) {
      double position = Math.clamp(target, limits.lower(), limits.upper());
      return leader.setControl(positionControl.withPosition(position / unitsPerRotation)).isOK();
    }
    double speed = Math.clamp(target, -limits.profileSpeed(), limits.profileSpeed());
    return leader
        .setControl(
            velocityControl
                .withVelocity(speed / unitsPerRotation)
                .withAcceleration(limits.acceleration() / unitsPerRotation))
        .isOK();
  }

  @Override
  public void neutral() {
    leader.setControl(neutral);
    if (motors.length == 2) motors[1].device.setControl(neutral);
    following = false;
  }
}
