package first.robot.bench;

import first.robot.subsystems.mechanism.MechanismProfile.Gains;
import first.robot.subsystems.mechanism.MechanismProfile.Limits;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

/**
 * The Bench tab's editable values. Each is a WPILib tunable, which AdvantageKit logs, so a log
 * replays exactly what was set. Topics are under {@code /Tunables/Bench/}:
 *
 * <ul>
 *   <li>{@code Test}: Jog, Step, Ramp or Setpoint.
 *   <li>{@code Volts}, {@code RampVoltsPerSecond}, {@code Setpoint}: test parameters.
 *   <li>{@code Stops/Lower}, {@code Stops/Upper}: where the hard stops are, in meters for an
 *       elevator and degrees above horizontal for a pivot.
 *   <li>{@code Limits/*}: limits for this session.
 *   <li>{@code Gains/*}: kP, kI, kD, kS, kV, kA, kG in mechanism units.
 *   <li>{@code Buttons/*}: SetLowerStop, SetUpperStop, Home, ClearRuns, UseFittedGains. The robot
 *       clears each one after handling it.
 * </ul>
 */
final class BenchDashboard {
  /** One loop's dashboard state. Button fields are true only in the loop the button was pressed. */
  record State(
      MechanismBench.Action test,
      double volts,
      double rampRate,
      double setpoint,
      Limits limits,
      Gains gains,
      double lowerStop,
      double upperStop,
      boolean home,
      boolean clearRuns,
      boolean useFittedGains,
      boolean setLowerStop,
      boolean setUpperStop) {}

  private static final String ROOT = "Bench/";
  private final boolean bounded;
  private final Selectable<MechanismBench.Action> test = new Selectable<>();
  private final TunableDouble volts = number("Volts", 1.0);
  private final TunableDouble rampRate = number("RampVoltsPerSecond", 1.0);
  private final TunableDouble setpoint;
  private final TunableDouble lowerStop;
  private final TunableDouble upperStop;
  private final TunableDouble[] limits;
  private final TunableDouble[] gains;
  private final TunableBoolean setLowerStop = button("SetLowerStop");
  private final TunableBoolean setUpperStop = button("SetUpperStop");
  private final TunableBoolean home = button("Home");
  private final TunableBoolean clearRuns = button("ClearRuns");
  private final TunableBoolean useFittedGains = button("UseFittedGains");

  BenchDashboard(BenchSetup setup) {
    bounded = setup.axis().bounded();
    test.addDefault("Jog", MechanismBench.Action.JOG);
    test.add("Step", MechanismBench.Action.STEP);
    test.add("Ramp", MechanismBench.Action.RAMP);
    test.add("Setpoint", MechanismBench.Action.SETPOINT);
    Tunables.publish(ROOT + "Test", test);
    setpoint = number("Setpoint", 0);
    lowerStop = number("Stops/Lower", setup.lower());
    upperStop = number("Stops/Upper", setup.upper());
    String[] limitNames = {"Lower", "Upper", "Speed", "Acceleration", "Volts", "Amps", "Seconds"};
    double[] limitValues = values(setup.startingLimits());
    limits = new TunableDouble[limitNames.length];
    for (int i = 0; i < limits.length; i++) {
      limits[i] = number("Limits/" + limitNames[i], limitValues[i]);
    }
    var g = setup.gains() == null ? Gains.ZERO : setup.gains();
    String[] gainNames = {"kP", "kI", "kD", "kS", "kV", "kA", "kG"};
    gains = new TunableDouble[gainNames.length];
    for (int i = 0; i < gains.length; i++) {
      gains[i] = number("Gains/" + gainNames[i], values(g)[i]);
    }
  }

  State read() {
    return new State(
        test.getSelected(),
        volts.get(),
        rampRate.get(),
        setpoint.get(),
        new Limits(
            bounded ? limits[0].get() : 0,
            bounded ? limits[1].get() : 0,
            limits[2].get(),
            limits[3].get(),
            limits[4].get(),
            limits[5].get(),
            limits[6].get()),
        new Gains(
            gains[0].get(),
            gains[1].get(),
            gains[2].get(),
            gains[3].get(),
            gains[4].get(),
            gains[5].get(),
            gains[6].get()),
        lowerStop.get(),
        upperStop.get(),
        home.get(),
        clearRuns.get(),
        useFittedGains.get(),
        setLowerStop.get(),
        setUpperStop.get());
  }

  /** Clears the buttons that were handled this loop. */
  void release(State state) {
    if (state.setLowerStop()) setLowerStop.set(false);
    if (state.setUpperStop()) setUpperStop.set(false);
    if (state.home()) home.set(false);
    if (state.clearRuns()) clearRuns.set(false);
    if (state.useFittedGains()) useFittedGains.set(false);
  }

  /** Writes gains into the editable fields; they apply on the next loop like a manual edit. */
  void showGains(Gains value) {
    double[] v = values(value);
    for (int i = 0; i < gains.length; i++) gains[i].set(v[i]);
  }

  /** Writes limits into the editable fields after the travel is measured. */
  void showLimits(Limits value) {
    double[] v = values(value);
    for (int i = 0; i < limits.length; i++) limits[i].set(v[i]);
  }

  /** The travel fields read zero until the travel is measured. */
  private static double[] values(Limits l) {
    boolean known = l.travelKnown();
    return new double[] {
      known ? l.lower() : 0,
      known ? l.upper() : 0,
      l.speed(),
      l.acceleration(),
      l.volts(),
      l.amps(),
      l.seconds()
    };
  }

  private static double[] values(Gains g) {
    return new double[] {g.kP(), g.kI(), g.kD(), g.kS(), g.kV(), g.kA(), g.kG()};
  }

  private static TunableDouble number(String key, double defaultValue) {
    return Tunables.addDouble(ROOT + key, defaultValue);
  }

  private static TunableBoolean button(String key) {
    return Tunables.addBoolean(ROOT + "Buttons/" + key, false);
  }
}
