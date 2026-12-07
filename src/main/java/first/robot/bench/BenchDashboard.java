package first.robot.bench;

import first.robot.subsystems.mechanism.MechanismProfile;
import first.robot.subsystems.mechanism.MechanismProfile.Gains;
import first.robot.subsystems.mechanism.MechanismProfile.Limits;
import org.littletonrobotics.junction.networktables.LoggedNetworkBoolean;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/**
 * The Bench tab's editable values. Each is an AdvantageKit-logged NetworkTables input, so a log
 * replays exactly what was set. Topics are under {@code /Bench/}:
 *
 * <ul>
 *   <li>{@code Test}: Jog, Step, Ramp or Setpoint.
 *   <li>{@code Volts}, {@code RampVoltsPerSecond}, {@code Setpoint}: test parameters.
 *   <li>{@code Limits/*}: session limits inside the verified profile.
 *   <li>{@code Gains/*}: kP, kI, kD, kS, kV, kA, kG in mechanism units.
 *   <li>{@code Buttons/*}: SetReference, Home, ClearRuns, UseFittedGains. The robot clears each one
 *       after handling it.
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
      boolean setReference,
      boolean home,
      boolean clearRuns,
      boolean useFittedGains) {}

  private static final String ROOT = "/Bench/";
  private final boolean bounded;
  private final LoggedNetworkChooser<MechanismBench.Action> test =
      new LoggedNetworkChooser<>("Bench/Test");
  private final LoggedNetworkNumber volts = number("Volts", 1.0);
  private final LoggedNetworkNumber rampRate = number("RampVoltsPerSecond", 1.0);
  private final LoggedNetworkNumber setpoint;
  private final LoggedNetworkNumber[] limits;
  private final LoggedNetworkNumber[] gains;
  private final LoggedNetworkBoolean setReference = button("SetReference");
  private final LoggedNetworkBoolean home = button("Home");
  private final LoggedNetworkBoolean clearRuns = button("ClearRuns");
  private final LoggedNetworkBoolean useFittedGains = button("UseFittedGains");

  BenchDashboard(MechanismProfile profile) {
    bounded = profile.axis().bounded();
    test.addDefault("Jog", MechanismBench.Action.JOG);
    test.add("Step", MechanismBench.Action.STEP);
    test.add("Ramp", MechanismBench.Action.RAMP);
    test.add("Setpoint", MechanismBench.Action.SETPOINT);
    setpoint = number("Setpoint", bounded ? profile.reference() : 0);
    var l = profile.limits();
    String[] limitNames = {"Lower", "Upper", "Speed", "Acceleration", "Volts", "Amps", "Seconds"};
    double[] limitValues = {
      l.lower(), l.upper(), l.speed(), l.acceleration(), l.volts(), l.amps(), l.seconds()
    };
    limits = new LoggedNetworkNumber[limitNames.length];
    for (int i = 0; i < limits.length; i++) {
      limits[i] = number("Limits/" + limitNames[i], limitValues[i]);
    }
    var g = profile.gains() == null ? Gains.ZERO : profile.gains();
    String[] gainNames = {"kP", "kI", "kD", "kS", "kV", "kA", "kG"};
    gains = new LoggedNetworkNumber[gainNames.length];
    for (int i = 0; i < gains.length; i++) {
      gains[i] = number("Gains/" + gainNames[i], values(g)[i]);
    }
  }

  State read() {
    var action = test.get();
    return new State(
        action == null ? MechanismBench.Action.JOG : action,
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
        setReference.get(),
        home.get(),
        clearRuns.get(),
        useFittedGains.get());
  }

  /** Clears the buttons that were handled this loop. */
  void release(State state) {
    if (state.setReference()) setReference.set(false);
    if (state.home()) home.set(false);
    if (state.clearRuns()) clearRuns.set(false);
    if (state.useFittedGains()) useFittedGains.set(false);
  }

  /** Writes gains into the editable fields; they apply on the next loop like a manual edit. */
  void showGains(Gains value) {
    double[] v = values(value);
    for (int i = 0; i < gains.length; i++) gains[i].set(v[i]);
  }

  private static double[] values(Gains g) {
    return new double[] {g.kP(), g.kI(), g.kD(), g.kS(), g.kV(), g.kA(), g.kG()};
  }

  private static LoggedNetworkNumber number(String key, double defaultValue) {
    return new LoggedNetworkNumber(ROOT + key, defaultValue);
  }

  private static LoggedNetworkBoolean button(String key) {
    return new LoggedNetworkBoolean(ROOT + "Buttons/" + key, false);
  }
}
