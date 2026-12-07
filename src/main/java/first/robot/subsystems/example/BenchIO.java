package first.robot.subsystems.example;

import org.littletonrobotics.junction.AutoLog;

/** Shared mechanism-side IO for the templates and the isolated Utility controller. */
public interface BenchIO {
  @AutoLog
  class BenchIOInputs {
    public boolean[] connected = {};
    public int[] faults = {};
    public boolean referenceLost;
    public double position;
    public double velocity;
    public double setpoint;
    public double[] volts = {};
    public double[] currentAmps = {};
    public double[] temperatureCelsius = {};
  }

  default void updateInputs(BenchIOInputs inputs) {}

  default boolean configure(BenchProfile.Limits limits, BenchProfile.Gains gains) {
    return true;
  }

  default boolean reference(double position) {
    return true;
  }

  default boolean voltage(double volts) {
    return true;
  }

  default boolean setpoint(double reference) {
    return true;
  }

  default void neutral() {}
}
