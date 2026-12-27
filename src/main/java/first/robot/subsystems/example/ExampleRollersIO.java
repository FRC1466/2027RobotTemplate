package first.robot.subsystems.example;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.GenerateBlank;

/** Roller hardware boundary. Velocity is roller-side, after the gear ratio. */
@GenerateBlank
public interface ExampleRollersIO {
  @AutoLog
  public static class ExampleRollersIOInputs {
    public boolean connected = false;
    public double velocityRotPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double statorCurrentAmps = 0.0;
    public double tempCelsius = 0.0;
  }

  void updateInputs(ExampleRollersIOInputs inputs);

  void setVoltage(double volts);

  /** Optional velocity control; implementations without it stop. */
  default void runVelocity(double rotationsPerSecond) {
    setVoltage(0);
  }
}
