package first.robot.subsystems.example;

import java.util.Locale;
import org.wpilib.hardware.bus.CANPort;

/** Verified limits and wiring for a mechanism. All motion values use mechanism units. */
public record BenchProfile(
    Axis axis,
    Wiring wiring,
    Limits limits,
    double reference,
    double stoppingMargin,
    boolean neutralIsSafe,
    Gains reviewedGains) {
  public enum Axis {
    ELEVATOR("m"),
    PIVOT("rad"),
    ROLLER("rot");
    public final String units;

    Axis(String units) {
      this.units = units;
    }

    public boolean bounded() {
      return this != ROLLER;
    }
  }

  /**
   * Motor controller family. Each one has a real IO adapter selected by {@link BenchIO#hardware}.
   */
  public enum Controller {
    /** Kraken X60/X44 or Falcon 500 through Phoenix 6. The bus is a Phoenix CAN bus name. */
    TALON_FX,
    /** NEO or NEO 550 through REVLib. The bus is a SystemCore port name such as {@code CAN_S0}. */
    SPARK_MAX,
    /** NEO Vortex through REVLib. The bus is a SystemCore port name such as {@code CAN_S0}. */
    SPARK_FLEX;

    public boolean rev() {
      return this != TALON_FX;
    }
  }

  /**
   * Leader and optional same-bus follower. Talon FX scales its sensor to mechanism rotations in
   * Phoenix; REVLib 2027 reports motor rotations and RPM, so the SPARK adapter converts in Java.
   */
  public record Wiring(
      Controller controller,
      String bus,
      int leader,
      boolean clockwisePositive,
      int follower,
      boolean followerOpposed,
      double motorRotationsPerMechanismRotation,
      double unitsPerMechanismRotation) {
    /** Talon FX wiring. */
    public Wiring(
        String bus,
        int leader,
        boolean clockwisePositive,
        int follower,
        boolean followerOpposed,
        double motorRotationsPerMechanismRotation,
        double unitsPerMechanismRotation) {
      this(
          Controller.TALON_FX,
          bus,
          leader,
          clockwisePositive,
          follower,
          followerOpposed,
          motorRotationsPerMechanismRotation,
          unitsPerMechanismRotation);
    }

    boolean validBus() {
      if (bus == null || bus.isBlank() || controller == null) return false;
      if (!controller.rev()) return true;
      try {
        CANPort.valueOf(bus);
        return true;
      } catch (IllegalArgumentException notAPort) {
        return false;
      }
    }

    boolean validId(int id) {
      // Phoenix accepts 0-62. REV reserves 0 for unconfigured devices.
      return id >= (controller != null && controller.rev() ? 1 : 0) && id <= 62;
    }
  }

  public record Limits(
      double lower,
      double upper,
      double speed,
      double acceleration,
      double volts,
      double amps,
      double seconds) {
    boolean within(Limits hard, Axis axis, double margin) {
      return (!axis.bounded()
              || (Double.isFinite(lower)
                  && Double.isFinite(upper)
                  && lower >= hard.lower
                  && upper <= hard.upper
                  && upper - lower > 2 * margin))
          && positiveWithin(speed, hard.speed)
          && positiveWithin(acceleration, hard.acceleration)
          && positiveWithin(volts, hard.volts)
          && positiveWithin(amps, hard.amps)
          && positiveWithin(seconds, hard.seconds);
    }

    String display(Axis axis) {
      String motion = speed + ", " + acceleration + ", " + volts + ", " + amps + ", " + seconds;
      return axis.bounded() ? lower + ", " + upper + ", " + motion : motion;
    }

    String fields(Axis axis) {
      String motion = axis.units + "/s, " + axis.units + "/s², V, A, s";
      return axis.bounded()
          ? "lower " + axis.units + ", upper " + axis.units + ", " + motion
          : motion;
    }

    static Limits parse(String value, Axis axis) {
      var fields = value.split(",", -1);
      int offset = axis.bounded() ? 2 : 0;
      if (fields.length != offset + 5)
        throw new IllegalArgumentException("Expected " + (offset + 5) + " values");
      double[] v = new double[fields.length];
      for (int i = 0; i < v.length; i++) v[i] = Double.parseDouble(fields[i].strip());
      return new Limits(
          offset == 0 ? 0 : v[0],
          offset == 0 ? 0 : v[1],
          v[offset],
          v[offset + 1],
          v[offset + 2],
          v[offset + 3],
          v[offset + 4]);
    }
  }

  public record Gains(double kP, double kI, double kD, double kS, double kV, double kA, double kG) {
    boolean valid() {
      for (double value : new double[] {kP, kI, kD, kS, kV, kA, kG}) {
        if (!Double.isFinite(value)) return false;
      }
      return kP >= 0 && kI >= 0 && kD >= 0 && kS >= 0 && kV >= 0 && kA >= 0;
    }

    Gains forTalon(double unitsPerRotation) {
      return new Gains(
          kP * unitsPerRotation,
          kI * unitsPerRotation,
          kD * unitsPerRotation,
          kS,
          kV * unitsPerRotation,
          kA * unitsPerRotation,
          kG);
    }

    String display() {
      return format(
          "kP=%.6g, kI=%.6g, kD=%.6g, kS=%.6g, kV=%.6g, kA=%.6g, kG=%.6g",
          kP, kI, kD, kS, kV, kA, kG);
    }

    String slot() {
      return format(
          "new Slot0Configs().withKP(%.8g).withKI(%.8g).withKD(%.8g).withKS(%.8g).withKV(%.8g).withKA(%.8g).withKG(%.8g)",
          kP, kI, kD, kS, kV, kA, kG);
    }
  }

  int motorCount() {
    return wiring != null && wiring.follower() >= 0 ? 2 : 1;
  }

  public void validateReal() {
    if (wiring == null
        || !wiring.validBus()
        || !wiring.validId(wiring.leader())
        || (wiring.follower() != -1 && !wiring.validId(wiring.follower()))
        || wiring.leader() == wiring.follower()
        || !positiveWithin(wiring.motorRotationsPerMechanismRotation(), Double.MAX_VALUE)
        || !positiveWithin(wiring.unitsPerMechanismRotation(), Double.MAX_VALUE)
        || (axis == Axis.PIVOT && wiring.unitsPerMechanismRotation() != 2 * Math.PI)
        || (axis == Axis.ROLLER && wiring.unitsPerMechanismRotation() != 1.0)) {
      throw new IllegalArgumentException(
          "Specify verified bench CAN wiring, gearing and mechanism units");
    }
    if (!neutralIsSafe
        || limits == null
        || !Double.isFinite(stoppingMargin)
        || stoppingMargin < 0
        || !limits.within(limits, axis, stoppingMargin)
        || limits.volts() > 12
        || (wiring.controller().rev() && limits.amps() < 1)
        || (axis.bounded()
            && (stoppingMargin <= 0
                || !Double.isFinite(reference)
                || reference < limits.lower()
                || reference > limits.upper()))
        || (reviewedGains != null
            && (!reviewedGains.valid() || (axis == Axis.ROLLER && reviewedGains.kG() != 0)))) {
      throw new IllegalArgumentException(
          "Specify verified bench limits, reference and a safe neutral stop");
    }
  }

  static BenchProfile simulation(Axis axis) {
    var limits =
        switch (axis) {
          case ELEVATOR -> new Limits(0, 1.5, 1.8, 4, 6, 40, 6);
          case PIVOT -> new Limits(-1.2, 1.4, 3, 6, 6, 40, 6);
          case ROLLER -> new Limits(0, 0, 25, 60, 6, 40, 6);
        };
    return new BenchProfile(
        axis,
        null,
        limits,
        axis == Axis.ELEVATOR ? 0.75 : 0,
        axis.bounded() ? 0.05 : 0,
        true,
        new Gains(3, 0, 0, 0.2, 1, 0.15, 0));
  }

  private static boolean positiveWithin(double value, double max) {
    return Double.isFinite(value) && value > 0 && value <= max;
  }

  static String format(String format, Object... args) {
    return String.format(Locale.ROOT, format, args);
  }
}
