package first.robot.subsystems.example;

import first.robot.subsystems.mechanism.MechanismIO;
import first.robot.subsystems.mechanism.MechanismProfile;

/** Adapts the real mechanism IO (Talon FX or SPARK, from the profile) to roller piece detection. */
public final class ExampleRollersIOHardware implements ExampleRollersIO {
  private final MechanismProfile profile;
  private final MechanismIO io;
  private final MechanismIO.MechanismIOInputs motor = new MechanismIO.MechanismIOInputs();
  private boolean healthy;

  public ExampleRollersIOHardware(MechanismProfile profile) {
    if (profile.axis() != MechanismProfile.Axis.ROLLER)
      throw new IllegalArgumentException("Expected roller profile");
    this.profile = profile;
    io = MechanismIO.hardware(profile);
  }

  @Override
  public void updateInputs(ExampleRollersIOInputs inputs) {
    io.updateInputs(motor);
    healthy = !motor.referenceLost && motor.connected.length > 0;
    for (int i = 0; i < motor.connected.length; i++)
      healthy &= motor.connected[i] && motor.faults[i] == 0;
    inputs.connected = healthy;
    if (motor.volts.length > 0) {
      inputs.velocityRotPerSec = motor.velocity;
      inputs.appliedVolts = motor.volts[0];
      inputs.statorCurrentAmps = motor.currentAmps[0];
      inputs.tempCelsius = java.util.Arrays.stream(motor.temperatureCelsius).max().orElse(0);
    }
  }

  @Override
  public void setVoltage(double volts) {
    if (!healthy || volts == 0 || !io.voltage(volts)) io.neutral();
  }

  /** Optional profiled velocity control using reviewed gains in the real profile. */
  @Override
  public void runVelocity(double rotationsPerSecond) {
    if (!healthy || profile.gains() == null || !io.setpoint(rotationsPerSecond)) io.neutral();
  }
}
