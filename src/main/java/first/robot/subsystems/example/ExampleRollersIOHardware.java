package first.robot.subsystems.example;

/** Adapts the real mechanism IO (Talon FX or SPARK, from the profile) to roller piece detection. */
public final class ExampleRollersIOHardware implements ExampleRollersIO {
  private final BenchProfile profile;
  private final BenchIO io;
  private final BenchIO.BenchIOInputs motor = new BenchIO.BenchIOInputs();
  private boolean healthy;

  public ExampleRollersIOHardware(BenchProfile profile) {
    if (profile.axis() != BenchProfile.Axis.ROLLER)
      throw new IllegalArgumentException("Expected roller profile");
    this.profile = profile;
    io = BenchIO.hardware(profile);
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
    if (!healthy || profile.reviewedGains() == null || !io.setpoint(rotationsPerSecond))
      io.neutral();
  }
}
