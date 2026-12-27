package first.robot.bench;

import first.robot.subsystems.mechanism.MechanismProfile;
import first.robot.subsystems.mechanism.MechanismProfile.Axis;
import first.robot.subsystems.mechanism.MechanismProfile.Controller;
import first.robot.subsystems.mechanism.MechanismProfile.Gains;
import first.robot.subsystems.mechanism.MechanismProfile.Limits;
import first.robot.subsystems.mechanism.MechanismProfile.Wiring;

/**
 * The one line that describes a bench mechanism, for example {@code pivot(kraken(20))}. Only the
 * mechanism and its motor are needed. Bench mode measures gearing, direction and travel from the
 * two hard stops, then shows the same line with {@link #travel} and {@link #gains} filled in.
 *
 * <p>Travel is in meters for an elevator and degrees above horizontal for a pivot, so it can be
 * read off a tape measure or a phone level. Everything else in bench mode uses mechanism units.
 *
 * @param reversed positive voltage turns the motor clockwise before the stops are measured
 * @param lower position of the lower hard stop
 * @param upper position of the upper hard stop
 * @param turns motor turns from the lower stop to the upper one, negative when positive voltage
 *     moves it down; zero until it is measured
 * @param gearRatio motor turns per roller turn; not used by an elevator or pivot
 */
public record BenchSetup(
    Axis axis,
    Motor motor,
    String bus,
    int follower,
    boolean followerOpposed,
    boolean reversed,
    double gearRatio,
    double lower,
    double upper,
    double turns,
    Gains gains) {

  /** A motor type and its CAN ID. */
  public record Motor(String name, Controller controller, int id, double freeTurnsPerSecond) {}

  /** Kraken or Falcon on a Talon FX. */
  public static Motor kraken(int id) {
    return new Motor("kraken", Controller.TALON_FX, id, 100);
  }

  /** NEO or NEO 550 on a SPARK MAX. */
  public static Motor neo(int id) {
    return new Motor("neo", Controller.SPARK_MAX, id, 95);
  }

  /** NEO Vortex on a SPARK Flex. */
  public static Motor vortex(int id) {
    return new Motor("vortex", Controller.SPARK_FLEX, id, 113);
  }

  public static BenchSetup elevator(Motor motor) {
    return of(Axis.ELEVATOR, motor);
  }

  public static BenchSetup pivot(Motor motor) {
    return of(Axis.PIVOT, motor);
  }

  public static BenchSetup roller(Motor motor) {
    return of(Axis.ROLLER, motor);
  }

  private static final String DEFAULT_BUS = "CAN_S0";

  static BenchSetup of(Axis axis, Motor motor) {
    return new BenchSetup(axis, motor, DEFAULT_BUS, -1, false, false, 1, 0, 0, 0, null);
  }

  /** A second motor that turns the same way as the first. */
  public BenchSetup follower(int id) {
    return new BenchSetup(
        axis, motor, bus, id, false, reversed, gearRatio, lower, upper, turns, gains);
  }

  /** A second motor that faces the first, so it turns the other way. */
  public BenchSetup followerOpposed(int id) {
    return new BenchSetup(
        axis, motor, bus, id, true, reversed, gearRatio, lower, upper, turns, gains);
  }

  /** CAN bus, when it is not {@code CAN_S0}. */
  public BenchSetup bus(String name) {
    return new BenchSetup(
        axis,
        motor,
        name,
        follower,
        followerOpposed,
        reversed,
        gearRatio,
        lower,
        upper,
        turns,
        gains);
  }

  /** Reverses a roller. An elevator or pivot finds its direction from the stops. */
  public BenchSetup inverted() {
    return new BenchSetup(
        axis, motor, bus, follower, followerOpposed, true, gearRatio, lower, upper, turns, gains);
  }

  /** Motor turns per roller turn. Without it, a roller is measured in motor turns. */
  public BenchSetup gearRatio(double ratio) {
    return new BenchSetup(
        axis, motor, bus, follower, followerOpposed, reversed, ratio, lower, upper, turns, gains);
  }

  /** Travel measured earlier, copied from the dashboard's setup line. */
  public BenchSetup travel(double lower, double upper, double turns) {
    return new BenchSetup(
        axis,
        motor,
        bus,
        follower,
        followerOpposed,
        reversed,
        gearRatio,
        lower,
        upper,
        turns,
        gains);
  }

  public BenchSetup gains(
      double kP, double kI, double kD, double kS, double kV, double kA, double kG) {
    return gains(new Gains(kP, kI, kD, kS, kV, kA, kG));
  }

  BenchSetup gains(Gains gains) {
    return new BenchSetup(
        axis,
        motor,
        bus,
        follower,
        followerOpposed,
        reversed,
        gearRatio,
        lower,
        upper,
        turns,
        gains);
  }

  /** True when positions mean something: always for a roller, after the stops otherwise. */
  boolean measured() {
    return !axis.bounded() || turns != 0;
  }

  /** Stop position in mechanism units (radians for a pivot). */
  double stop(boolean upperStop) {
    double value = upperStop ? upper : lower;
    return axis == Axis.PIVOT ? Math.toRadians(value) : value;
  }

  /** Mechanism units per motor turn, always positive. One pivot turn is 2π before measuring. */
  double unitsPerTurn() {
    var wiring = wiring();
    return wiring.unitsPerMechanismRotation() / wiring.motorRotationsPerMechanismRotation();
  }

  private Wiring wiring() {
    double ratio = axis == Axis.ROLLER ? gearRatio : 1;
    double units = axis == Axis.PIVOT ? 2 * Math.PI : 1;
    if (axis.bounded() && turns != 0) {
      double unitsPerTurn = (stop(true) - stop(false)) / Math.abs(turns);
      if (axis == Axis.PIVOT) ratio = units / unitsPerTurn;
      else units = unitsPerTurn;
    }
    return new Wiring(
        motor.controller(),
        bus,
        motor.id(),
        reversed != (turns < 0),
        follower,
        followerOpposed,
        ratio,
        units);
  }

  /** What the motor code runs. Its limits are the most the dashboard may ask for. */
  MechanismProfile profile() {
    return profile(gains);
  }

  private MechanismProfile profile(Gains gains) {
    double perTurn = unitsPerTurn();
    double margin =
        !axis.bounded() ? 0 : turns == 0 ? 1 : 0.03 * Math.abs(stop(true) - stop(false));
    return new MechanismProfile(
        axis,
        wiring(),
        limits(2 * motor.freeTurnsPerSecond() * perTurn, 20_000 * perTurn, 12, 120, 60),
        turns == 0 ? 0 : stop(false),
        margin,
        true,
        gains);
  }

  /**
   * Gentle limits to start with. The speed limit is what the motor reaches at a little under 3 V.
   */
  Limits startingLimits() {
    // A roller has no gravity to add speed on the way down and nothing to run into.
    double speed = (axis.bounded() ? 0.22 : 0.35) * motor.freeTurnsPerSecond() * unitsPerTurn();
    var start = limits(round(speed), round(speed * 2), 4, 40, 6);
    if (!start.travelKnown()) return start;
    // Shorter numbers for the dashboard, rounded toward the middle of the travel.
    return new Limits(
        Math.ceil(start.lower() * 1000) / 1000,
        Math.floor(start.upper() * 1000) / 1000,
        start.speed(),
        start.acceleration(),
        start.volts(),
        start.amps(),
        start.seconds());
  }

  /** Four significant figures, which is more than these numbers deserve. */
  static double round(double value) {
    return Double.parseDouble(MechanismProfile.number(value));
  }

  private Limits limits(
      double speed, double acceleration, double volts, double amps, double seconds) {
    double low = 0;
    double high = 0;
    if (axis.bounded()) {
      low = turns == 0 ? Double.NEGATIVE_INFINITY : stop(false);
      high = turns == 0 ? Double.POSITIVE_INFINITY : stop(true);
    }
    return new Limits(low, high, speed, acceleration, volts, amps, seconds);
  }

  void validate() {
    if (motor == null) throw new IllegalArgumentException("Bench setup needs a motor");
    profile().validate();
  }

  /**
   * The simulated mechanism. It has gearing and a direction the robot is not told, so the stops can
   * be practiced. With pasted travel and gains, it moves like the measured mechanism instead.
   */
  MechanismProfile simulated() {
    if (axis.bounded() ? measured() && gains != null : gains != null) return profile();
    var generic = MechanismProfile.simulation(axis);
    var known = measured() && axis.bounded();
    var truth =
        switch (axis) {
          case ELEVATOR -> known ? this : travel(0, 1.5, 12.5);
          case PIVOT -> known ? this : travel(-69, 80, -21.7);
          case ROLLER -> gearRatio == 1 ? gearRatio(8) : this;
        };
    return truth.profile(generic.gains());
  }

  /** This line as Java, to paste into Bench.java. */
  String java() {
    var line = new StringBuilder(axis.name().toLowerCase(java.util.Locale.ROOT));
    line.append('(').append(motor.name()).append('(').append(motor.id()).append("))");
    if (follower >= 0) {
      line.append(followerOpposed ? ".followerOpposed(" : ".follower(")
          .append(follower)
          .append(')');
    }
    if (!DEFAULT_BUS.equals(bus)) line.append(".bus(\"").append(bus).append("\")");
    if (reversed) line.append(".inverted()");
    if (gearRatio != 1) line.append(call("gearRatio", gearRatio));
    if (turns != 0) line.append(call("travel", lower, upper, turns));
    if (gains != null && !gains.equals(Gains.ZERO)) {
      line.append(
          call(
              "gains",
              gains.kP(),
              gains.kI(),
              gains.kD(),
              gains.kS(),
              gains.kV(),
              gains.kA(),
              gains.kG()));
    }
    return line.toString();
  }

  private static String call(String name, double... values) {
    var text = new StringBuilder(".").append(name).append('(');
    for (int i = 0; i < values.length; i++) {
      if (i > 0) text.append(", ");
      text.append(MechanismProfile.number(values[i]));
    }
    return text.append(')').toString();
  }
}
