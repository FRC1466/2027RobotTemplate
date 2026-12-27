package first.robot.subsystems.mechanism;

import java.math.BigDecimal;
import java.math.MathContext;
import java.util.Locale;
import org.wpilib.hardware.bus.CANPort;

/**
 * Verified wiring, limits and gains for one elevator, pivot or roller. All motion values use
 * mechanism units: meters for an elevator, radians for a pivot (zero is horizontal), rotations for
 * a roller.
 *
 * <p>{@code gains} are the starting gains. Bench mode can edit them live from the dashboard; copy
 * the result back here to keep it. When the feedforward terms come from bench characterization,
 * {@link MechanismIOSim} uses them as its plant, so the simulator behaves like the measured
 * mechanism.
 */
public record MechanismProfile(
    Axis axis,
    Wiring wiring,
    Limits limits,
    double reference,
    double stoppingMargin,
    boolean neutralIsSafe,
    Gains gains,
    Homing homing) {

  /** A profile without hard-stop homing. */
  public MechanismProfile(
      Axis axis,
      Wiring wiring,
      Limits limits,
      double reference,
      double stoppingMargin,
      boolean neutralIsSafe,
      Gains gains) {
    this(axis, wiring, limits, reference, stoppingMargin, neutralIsSafe, gains, null);
  }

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
   * Motor controller family. Each one has a real IO adapter selected by {@link
   * MechanismIO#hardware}.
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

  /** Travel (bounded axes only), speed, acceleration, voltage, per-motor current and run time. */
  public record Limits(
      double lower,
      double upper,
      double speed,
      double acceleration,
      double volts,
      double amps,
      double seconds) {
    /**
     * Profiled moves cruise below the speed limit so normal tracking overshoot does not trip the
     * bench's speed stop.
     */
    public static final double PROFILE_SPEED_FRACTION = 0.9;

    /** Cruise speed for profiled moves. */
    public double profileSpeed() {
      return speed * PROFILE_SPEED_FRACTION;
    }

    /** False before bench mode has measured the travel; the ends are then infinite. */
    public boolean travelKnown() {
      return Double.isFinite(lower) && Double.isFinite(upper);
    }

    /** True when these limits are usable and stay inside {@code hard}. */
    public boolean within(Limits hard, Axis axis, double margin) {
      return (!axis.bounded()
              || (lower == Double.NEGATIVE_INFINITY
                  && upper == Double.POSITIVE_INFINITY
                  && hard.lower == lower
                  && hard.upper == upper)
              || (travelKnown()
                  && lower >= hard.lower
                  && upper <= hard.upper
                  && upper - lower > 2 * margin))
          && positiveWithin(speed, hard.speed)
          && positiveWithin(acceleration, hard.acceleration)
          && positiveWithin(volts, hard.volts)
          && positiveWithin(amps, hard.amps)
          && positiveWithin(seconds, hard.seconds);
    }

    public String display(Axis axis) {
      String motion =
          format(
              "speed %s %s/s, accel %s %s/s², %s V, %s A, %s s",
              number(speed),
              axis.units,
              number(acceleration),
              axis.units,
              number(volts),
              number(amps),
              number(seconds));
      if (axis.bounded() && !travelKnown()) return "travel not set, " + motion;
      return axis.bounded()
          ? format("travel %s to %s %s, %s", number(lower), number(upper), axis.units, motion)
          : motion;
    }
  }

  /**
   * Gains in mechanism units: volts per unit of error for kP, kI, kD; volts for kS and kG; volts
   * per unit/s for kV and per unit/s² for kA.
   */
  public record Gains(double kP, double kI, double kD, double kS, double kV, double kA, double kG) {
    public static final Gains ZERO = new Gains(0, 0, 0, 0, 0, 0, 0);

    public boolean valid() {
      for (double value : new double[] {kP, kI, kD, kS, kV, kA, kG}) {
        if (!Double.isFinite(value)) return false;
      }
      return kP >= 0 && kI >= 0 && kD >= 0 && kS >= 0 && kV >= 0 && kA >= 0;
    }

    /**
     * Feedforward volts for a profiled state. Pivot zero is horizontal, so gravity follows
     * cos(angle); an elevator sees a constant kG; a roller has none.
     */
    public double feedforward(Axis axis, double position, double velocity, double acceleration) {
      double gravity =
          switch (axis) {
            case PIVOT -> kG * Math.cos(position);
            case ELEVATOR -> kG;
            case ROLLER -> 0;
          };
      return kS * Math.signum(velocity) + kV * velocity + kA * acceleration + gravity;
    }

    /** The same gains per mechanism rotation, as Phoenix's Slot0 expects. */
    public Gains forTalon(double unitsPerRotation) {
      return new Gains(
          kP * unitsPerRotation,
          kI * unitsPerRotation,
          kD * unitsPerRotation,
          kS,
          kV * unitsPerRotation,
          kA * unitsPerRotation,
          kG);
    }

    public String display() {
      return format(
          "kP=%.6g, kI=%.6g, kD=%.6g, kS=%.6g, kV=%.6g, kA=%.6g, kG=%.6g",
          kP, kI, kD, kS, kV, kA, kG);
    }

    /** Java to paste into a profile. */
    public String java() {
      return format(
          "new MechanismProfile.Gains(%.6g, %.6g, %.6g, %.6g, %.6g, %.6g, %.6g)",
          kP, kI, kD, kS, kV, kA, kG);
    }

    public String slot() {
      return format(
          "new Slot0Configs().withKP(%.8g).withKI(%.8g).withKD(%.8g).withKS(%.8g).withKV(%.8g).withKA(%.8g).withKG(%.8g)",
          kP, kI, kD, kS, kV, kA, kG);
    }
  }

  /**
   * Hard-stop homing for a bounded axis. The mechanism is driven at {@code volts}, signed toward
   * the stop, until it stalls; the position there becomes {@link MechanismProfile#reference}, so
   * the reference must be that hard stop. Choose a voltage that clearly moves the free mechanism:
   * friction or gravity that holds it still looks the same as the stop.
   */
  public record Homing(double volts) {}

  public int motorCount() {
    return wiring != null && wiring.follower() >= 0 ? 2 : 1;
  }

  public void validateReal() {
    validate();
    if (axis.bounded() && !limits.travelKnown()) {
      throw new IllegalArgumentException("Specify the verified mechanism travel");
    }
  }

  /** Checks everything except that the travel is known, which bench mode measures. */
  public void validate() {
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
          "Specify verified mechanism CAN wiring, gearing and mechanism units");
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
        || (gains != null && (!gains.valid() || (axis == Axis.ROLLER && gains.kG() != 0)))) {
      throw new IllegalArgumentException(
          "Specify verified mechanism limits, reference and a safe neutral stop");
    }
    if (homing != null
        && (!axis.bounded()
            || !Double.isFinite(homing.volts())
            || homing.volts() == 0
            || Math.abs(homing.volts()) > limits.volts())) {
      throw new IllegalArgumentException(
          "Homing needs an elevator or pivot and a nonzero voltage within the voltage limit");
    }
  }

  /**
   * A plausible mechanism for simulation when no real profile is supplied. Bounded axes rest on
   * their lower hard stop, which is also the reference, so Auto home works in simulation.
   */
  public static MechanismProfile simulation(Axis axis) {
    return switch (axis) {
      case ELEVATOR ->
          new MechanismProfile(
              axis,
              null,
              new Limits(0, 1.5, 1.8, 4, 6, 40, 6),
              0,
              0.05,
              true,
              new Gains(2.4, 0, 0.2, 0.2, 1, 0.15, 0.7),
              new Homing(-0.5));
      case PIVOT ->
          new MechanismProfile(
              axis,
              null,
              new Limits(-1.2, 1.4, 3, 6, 6, 40, 6),
              -1.2,
              0.05,
              true,
              new Gains(2.4, 0, 0.2, 0.2, 1, 0.15, 0.6),
              new Homing(-1.0));
      case ROLLER ->
          new MechanismProfile(
              axis,
              null,
              new Limits(0, 0, 25, 60, 6, 40, 6),
              0,
              0,
              true,
              new Gains(0.33, 0, 0, 0.2, 1, 0.15, 0),
              null);
    };
  }

  private static boolean positiveWithin(double value, double max) {
    return Double.isFinite(value) && value > 0 && value <= max;
  }

  /** Four significant figures without trailing zeros. */
  public static String number(double value) {
    if (!Double.isFinite(value)) return String.valueOf(value);
    var rounded = new BigDecimal(value).round(new MathContext(4)).stripTrailingZeros();
    return rounded.signum() == 0 ? "0" : rounded.toPlainString();
  }

  public static String format(String format, Object... args) {
    return String.format(Locale.ROOT, format, args);
  }
}
