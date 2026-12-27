package first.robot.subsystems.example;

import first.robot.subsystems.mechanism.MechanismIO;
import first.robot.subsystems.mechanism.MechanismProfile;

/** Adapts the real mechanism IO (Talon FX or SPARK, from the profile) to the pivot template. */
public final class ExamplePivotIOHardware implements ExamplePivotIO {
  private final MechanismProfile profile;
  private final MechanismIO io;
  private final MechanismIO.MechanismIOInputs motor = new MechanismIO.MechanismIOInputs();
  private boolean healthy;

  public ExamplePivotIOHardware(MechanismProfile profile) {
    if (profile.axis() != MechanismProfile.Axis.PIVOT)
      throw new IllegalArgumentException("Expected pivot profile");
    this.profile = profile;
    io = MechanismIO.hardware(profile);
  }

  /** Call while disabled, with the pivot secured at the known angle above horizontal. */
  public boolean referenceAtKnownPosition() {
    return io.configure(profile.limits(), profile.gains()) && io.reference(profile.reference());
  }

  @Override
  public int motorCount() {
    return profile.wiring().follower() < 0 ? 1 : 2;
  }

  @Override
  public void updateInputs(ExamplePivotIOInputs inputs) {
    io.updateInputs(motor);
    inputs.positionRad = motor.position;
    inputs.velocityRadPerSec = motor.velocity;
    inputs.setpointRad = motor.setpoint;
    inputs.connected = motor.connected.clone();
    healthy =
        !motor.referenceLost
            && inputs.connected.length > 0
            && Double.isFinite(motor.position)
            && Double.isFinite(motor.velocity);
    for (int i = 0; i < inputs.connected.length; i++) {
      inputs.connected[i] &= motor.faults[i] == 0;
      healthy &= inputs.connected[i];
    }
    inputs.appliedVolts = motor.volts;
    inputs.statorCurrentAmps = motor.currentAmps;
    inputs.tempCelsius = motor.temperatureCelsius;
  }

  @Override
  public void runPosition(double positionRad) {
    if (!healthy || profile.gains() == null || !io.setpoint(positionRad)) io.neutral();
  }

  /** Does nothing: gains and limits come from the verified profile. Tune them in bench mode. */
  @Override
  public void configure(
      double kP, double kD, double cruiseRadPerSec, double accelerationRadPerSecSq) {}

  @Override
  public void neutral() {
    io.neutral();
  }
}
