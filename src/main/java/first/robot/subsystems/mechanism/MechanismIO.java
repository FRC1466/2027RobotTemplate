package first.robot.subsystems.mechanism;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.GenerateBlank;

/**
 * Hardware boundary for one elevator, pivot or roller in mechanism units. Used by the example
 * subsystems and by bench mode. {@link #hardware} picks the adapter for the profile's controller.
 */
@GenerateBlank
public interface MechanismIO {
  @AutoLog
  class MechanismIOInputs {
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

  void updateInputs(MechanismIOInputs inputs);

  /** Applies limits and gains. Stops the motor first. */
  default boolean configure(MechanismProfile.Limits limits, MechanismProfile.Gains gains) {
    return true;
  }

  /**
   * Replaces the gearing, direction and travel, then applies limits and gains. Bench mode uses this
   * after measuring the mechanism. The position must be declared again with {@link #reference}.
   */
  default boolean configure(
      MechanismProfile profile, MechanismProfile.Limits limits, MechanismProfile.Gains gains) {
    return configure(limits, gains);
  }

  /** Changes gains without stopping the motor, so they can be tuned during a run. */
  default boolean updateGains(MechanismProfile.Gains gains) {
    return true;
  }

  /** Declares the current position to be {@code position}. */
  default boolean reference(double position) {
    return true;
  }

  default boolean voltage(double volts) {
    return true;
  }

  /** Profiled move to a position (elevator, pivot) or velocity (roller). */
  default boolean setpoint(double reference) {
    return true;
  }

  void neutral();

  /** Real IO for the profile's motor controller: Talon FX (Kraken) or SPARK (NEO, Vortex). */
  static MechanismIO hardware(MechanismProfile profile) {
    profile.validateReal();
    return bench(profile);
  }

  /**
   * Real IO for bench mode, which may not know the travel yet. Until it does, there are no soft
   * limits and the motor runs without a position reference.
   */
  static MechanismIO bench(MechanismProfile profile) {
    profile.validate();
    return switch (profile.wiring().controller()) {
      case TALON_FX -> new MechanismIOTalonFX(profile);
      case SPARK_MAX, SPARK_FLEX -> new MechanismIOSpark(profile);
    };
  }
}
