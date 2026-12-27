package first.robot.bench;

import static first.robot.bench.BenchSetup.*;
import static org.junit.jupiter.api.Assertions.*;

import first.robot.Constants.Mode;
import first.robot.bench.MechanismBench.Action;
import first.robot.subsystems.mechanism.MechanismIO;
import first.robot.subsystems.mechanism.MechanismIOBlank;
import first.robot.subsystems.mechanism.MechanismIOSim;
import first.robot.subsystems.mechanism.MechanismProfile;
import first.robot.subsystems.mechanism.MechanismProfile.Axis;
import first.robot.subsystems.mechanism.MechanismProfile.Gains;
import first.robot.subsystems.mechanism.MechanismProfile.Limits;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

class MechanismBenchTest {
  private static final List<MechanismBench> benches = new ArrayList<>();

  private static MechanismBench bench(BenchSetup setup, MechanismIO io) {
    var bench = new MechanismBench(setup, io, null);
    benches.add(bench);
    return bench;
  }

  @AfterEach
  void closeBenches() {
    benches.forEach(MechanismBench::close);
    benches.clear();
  }

  private static BenchDashboard.State state(
      Action test, double volts, double rampRate, double setpoint, Limits limits, Gains gains) {
    return new BenchDashboard.State(
        test, volts, rampRate, setpoint, limits, gains, 0, 0, false, false, false, false, false);
  }

  private static BenchDashboard.State pressed(
      BenchDashboard.State s, boolean home, boolean useFittedGains) {
    return new BenchDashboard.State(
        s.test(),
        s.volts(),
        s.rampRate(),
        s.setpoint(),
        s.limits(),
        s.gains(),
        s.lowerStop(),
        s.upperStop(),
        home,
        false,
        useFittedGains,
        false,
        false);
  }

  /** Types the stop positions and presses one stop button. */
  private static BenchDashboard.State atStop(
      BenchDashboard.State s, boolean upper, double lowerStop, double upperStop) {
    return new BenchDashboard.State(
        s.test(),
        s.volts(),
        s.rampRate(),
        s.setpoint(),
        s.limits(),
        s.gains(),
        lowerStop,
        upperStop,
        false,
        false,
        false,
        !upper,
        upper);
  }

  private static BenchDashboard.State with(BenchDashboard.State s, Action test, double volts) {
    return state(test, volts, s.rampRate(), s.setpoint(), s.limits(), s.gains());
  }

  /** Drives a bench and a simulated mechanism through 20 ms loops. */
  private static final class Rig {
    final MechanismBench bench;
    final MechanismIOSim io;
    final MechanismBench.OperatorInputs operator = new MechanismBench.OperatorInputs();
    final MechanismIO.MechanismIOInputs inputs = new MechanismIO.MechanismIOInputs();
    double now;

    Rig(BenchSetup setup) {
      io = new MechanismIOSim(setup.simulated(), setup.profile());
      bench = bench(setup, io);
      operator.connected = true;
      operator.utility = true;
    }

    void loop(BenchDashboard.State s) {
      io.updateInputs(inputs);
      bench.update(operator, inputs, s, now);
      now += 0.02;
    }

    void disabled(BenchDashboard.State s) {
      operator.enabled = false;
      operator.deadman = false;
      loop(s);
    }

    /** Enables, presses the deadman fresh, and holds it for up to {@code seconds}. */
    void hold(BenchDashboard.State s, double seconds) {
      operator.enabled = true;
      operator.deadman = false;
      loop(s);
      operator.deadman = true;
      for (double t = 0; t < seconds; t += 0.02) loop(s);
      operator.deadman = false;
      loop(s);
    }
  }

  @Test
  void constructsOnlyTheRequestedIo() {
    MechanismIO selected = new MechanismIOBlank();
    assertSame(
        selected,
        MechanismBench.selectIO(
            Mode.REAL,
            () -> selected,
            () -> fail("sim factory ran"),
            () -> fail("replay factory ran")));
    assertSame(
        selected,
        MechanismBench.selectIO(
            Mode.SIM,
            () -> fail("real factory ran"),
            () -> selected,
            () -> fail("replay factory ran")));
    assertSame(
        selected,
        MechanismBench.selectIO(
            Mode.REPLAY,
            () -> fail("real factory ran"),
            () -> fail("sim factory ran"),
            () -> selected));
  }

  @Test
  void benchGuardsMotionAndRecoversWithFreshPressAndReference() {
    assertTrue(HAL.initialize());
    var gains = new Gains(2, 0, 0, 0, 1, 0, 0);
    var setup = pivot(kraken(1)).followerOpposed(2).travel(-60, 60, 20).gains(2, 0, 0, 0, 1, 0, 0);
    var motor =
        new MechanismIOBlank() {
          double volts;

          @Override
          public boolean voltage(double value) {
            volts = value;
            return true;
          }

          @Override
          public void neutral() {
            volts = 0;
          }
        };
    var bench = bench(setup, motor);
    var operator = new MechanismBench.OperatorInputs();
    operator.connected = true;
    operator.utility = true;
    var inputs = new MechanismIO.MechanismIOInputs();
    inputs.connected = new boolean[] {true, true};
    inputs.faults = new int[] {0, 0};
    inputs.volts = new double[2];
    inputs.currentAmps = new double[2];

    var limits = new Limits(-1, 1, 2, 3, 3, 20, 2);
    var test = state(Action.STEP, 2, 1, 0, limits, gains);
    bench.update(operator, inputs, test, 0);
    operator.enabled = true;
    operator.deadman = true;
    bench.update(operator, inputs, test, 0.02);
    assertEquals(0, motor.volts, "held through enable");
    operator.deadman = false;
    bench.update(operator, inputs, test, 0.04);
    operator.deadman = true;
    bench.update(operator, inputs, test, 0.06);
    assertEquals(0, motor.volts, "axis has no valid position reference");

    operator.enabled = false;
    bench.update(operator, inputs, atStop(test, false, -60, 60), 0.08);
    assertTrue(bench.referenced());
    inputs.position = 0;
    operator.enabled = true;
    operator.deadman = false;
    bench.update(operator, inputs, test, 0.10);
    operator.deadman = true;
    var tighter = state(Action.STEP, 2, 1, 0, new Limits(-1, 1, 2, 3, 1, 20, 2), gains);
    bench.update(operator, inputs, tighter, 0.12);
    assertEquals(2, motor.volts, "limit edits wait until disabled");
    assertEquals("Limit changes apply when disabled", bench.settingsStatus());
    inputs.connected[1] = false;
    bench.update(operator, inputs, test, 0.14);
    assertEquals(0, motor.volts, "follower loss stops the leader");
    inputs.connected[1] = true;
    bench.update(operator, inputs, test, 0.16);
    assertEquals(0, motor.volts, "reconnect while held cannot resume");

    operator.deadman = false;
    bench.update(operator, inputs, test, 0.18);
    operator.deadman = true;
    bench.update(operator, inputs, test, 0.20);
    assertEquals(2, motor.volts);
    inputs.position = 0.98;
    bench.update(operator, inputs, test, 0.22);
    assertEquals(0, motor.volts);
    assertEquals("Travel margin reached", bench.status());

    inputs.position = 0;
    operator.deadman = false;
    bench.update(operator, inputs, test, 0.24);
    operator.deadman = true;
    bench.update(operator, inputs, test, 0.26);
    assertEquals(2, motor.volts);
    bench.update(operator, inputs, test, 2.28);
    assertEquals(0, motor.volts);
    assertEquals("Run time reached", bench.status());

    operator.deadman = false;
    bench.update(operator, inputs, test, 2.30);
    operator.deadman = true;
    bench.update(operator, inputs, test, 2.32);
    operator.enabled = false;
    bench.update(operator, inputs, test, 2.34);
    assertEquals(0, motor.volts);
    assertEquals("Disabled", bench.status());

    // Disabled now, so the tighter voltage limit applies and a 2 V step is refused.
    bench.update(operator, inputs, tighter, 2.36);
    assertEquals("Limits applied", bench.settingsStatus());
    operator.enabled = true;
    operator.deadman = false;
    bench.update(operator, inputs, tighter, 2.38);
    operator.deadman = true;
    bench.update(operator, inputs, tighter, 2.40);
    assertEquals(0, motor.volts);
    assertEquals("Test voltage exceeds the session voltage limit", bench.status());
  }

  @Test
  void gainsApplyLiveDuringARun() {
    var setup = roller(kraken(1)).gains(0.33, 0, 0, 0.2, 1, 0.15, 0);
    var limits = new Limits(0, 0, 25, 60, 12, 40, 6);
    var rig = new Rig(setup);
    var start = state(Action.SETPOINT, 1, 1, 4, limits, setup.gains());
    rig.disabled(start);
    rig.operator.enabled = true;
    rig.operator.deadman = false;
    rig.loop(start);
    rig.operator.deadman = true;
    for (int i = 0; i < 50; i++) rig.loop(start);
    assertEquals(4, rig.inputs.velocity, 0.3, "roller reaches its speed setpoint");

    var stronger = new Gains(2.0, 0, 0, 0.2, 1, 0.15, 0);
    var edited = state(Action.SETPOINT, 1, 1, 5, limits, stronger);
    rig.loop(edited);
    assertEquals(stronger, rig.bench.gains(), "applied without disabling");
    assertTrue(rig.bench.status().startsWith("Running"), rig.bench.status());
    for (int i = 0; i < 50; i++) rig.loop(edited);
    assertEquals(5, rig.inputs.velocity, 0.3, "setpoint follows the edited target while held");

    var invalid = state(Action.SETPOINT, 1, 1, 5, limits, new Gains(-1, 0, 0, 0, 0, 0, 0));
    rig.loop(invalid);
    assertEquals(stronger, rig.bench.gains(), "invalid gains are rejected");
  }

  @Test
  void simulatorUsesTheProfileFeedforwardAsItsPlant() {
    var measured = new Gains(0, 0, 0, 0.3, 2.0, 0.2, 0.9);
    var base = MechanismProfile.simulation(Axis.ELEVATOR);
    var profile =
        new MechanismProfile(
            Axis.ELEVATOR,
            null,
            new Limits(0, 10, 5, 10, 6, 200, 6),
            0,
            0.05,
            true,
            measured,
            base.homing());
    var io = new MechanismIOSim(profile);
    var inputs = new MechanismIO.MechanismIOInputs();
    io.configure(profile.limits(), Gains.ZERO);
    io.voltage(4.0);
    for (int i = 0; i < 100; i++) io.updateInputs(inputs);
    // Steady state: V = kS + kV·v + kG.
    assertEquals((4.0 - 0.3 - 0.9) / 2.0, inputs.velocity, 1e-3);
  }

  @Test
  void homesCharacterizesAndUsesFittedGainsInSimulation() {
    // The robot is told only the motor. The simulated elevator is 12.5 turns over 1.5 m.
    var plant = MechanismProfile.simulation(Axis.ELEVATOR).gains();
    var rig = new Rig(elevator(kraken(20)));
    var idle = state(Action.JOG, 2, 2, 0, dashboard(rig.bench.limits()), Gains.ZERO);
    rig.disabled(idle);
    rig.disabled(atStop(idle, false, 0, 1.5));
    assertFalse(rig.bench.mechanism().measured());

    rig.hold(with(idle, Action.STEP, 2), 0.1);
    assertEquals("Set both stops first. Until then only Jog works", rig.bench.status());
    rig.hold(idle, 5);
    assertTrue(rig.bench.status().startsWith("Stopped moving"), rig.bench.status());
    rig.disabled(idle);
    rig.disabled(atStop(idle, true, 0, 1.5));
    assertTrue(rig.bench.referenced(), rig.bench.settingsStatus());
    assertEquals(12.5, rig.bench.mechanism().turns(), 0.01);
    var limits = rig.bench.limitsToShow();
    assertEquals(1.5, limits.upper(), 1e-9);
    idle = state(Action.JOG, 2, 2, 1.0, limits, Gains.ZERO);
    rig.disabled(idle);
    assertEquals(1.5, rig.inputs.position, 0.001);
    assertEquals("elevator(kraken(20)).travel(0, 1.5, 12.5)", rig.bench.setupLine());

    // Auto home finds the lower stop.
    rig.disabled(pressed(idle, true, false));
    assertTrue(rig.bench.homeArmed());
    rig.hold(idle, 5.0);
    assertTrue(rig.bench.referenced(), rig.bench.status());
    assertFalse(rig.bench.homeArmed());
    assertEquals(0, rig.inputs.position, 0.01);

    // Four characterization passes, repositioning by the passes themselves.
    rig.hold(with(idle, Action.RAMP, 3), 6);
    rig.hold(with(idle, Action.RAMP, -3), 6);
    rig.hold(with(idle, Action.STEP, 3), 6);
    rig.hold(with(idle, Action.STEP, -3), 6);
    rig.disabled(idle);
    var fitted = rig.bench.result().gains();
    assertNotNull(fitted, rig.bench.result().summary());
    assertEquals(plant.kS(), fitted.kS(), 0.1);
    assertEquals(plant.kV(), fitted.kV(), 0.2);
    assertEquals(plant.kA(), fitted.kA(), 0.05);
    assertEquals(plant.kG(), fitted.kG(), 0.1);

    // Use fitted gains publishes them; the next loop's dashboard state carries them in.
    rig.disabled(pressed(idle, false, true));
    assertEquals(fitted, rig.bench.gainsToShow());
    var tuned = state(Action.SETPOINT, 1, 2, 1.0, limits, fitted);
    rig.disabled(tuned);
    assertEquals(fitted, rig.bench.gains());
    rig.hold(tuned, 3);
    assertEquals(1.0, rig.inputs.position, 0.02, rig.bench.status());
  }

  /** What the travel fields hold: zero until the travel is measured. */
  private static Limits dashboard(Limits l) {
    return new Limits(0, 0, l.speed(), l.acceleration(), l.volts(), l.amps(), l.seconds());
  }

  /** A pivot moved by hand. {@code inputs.position} is what the encoder reports. */
  private static final class HandMoved {
    final MechanismIO.MechanismIOInputs inputs = new MechanismIO.MechanismIOInputs();
    final MechanismBench.OperatorInputs operator = new MechanismBench.OperatorInputs();
    BenchDashboard.State idle;
    final MechanismBench bench;
    double lower = -69;
    double upper = 80;
    double now;

    HandMoved(BenchSetup setup) {
      inputs.connected = new boolean[] {true};
      inputs.faults = new int[1];
      inputs.volts = new double[1];
      inputs.currentAmps = new double[1];
      bench =
          bench(
              setup,
              new MechanismIO() {
                @Override
                public void updateInputs(MechanismIOInputs ignored) {}

                @Override
                public boolean reference(double position) {
                  inputs.position = position;
                  return true;
                }

                @Override
                public void neutral() {}
              });
      var limits = bench.limits();
      idle =
          state(
              Action.JOG,
              1,
              1,
              0,
              limits.travelKnown() ? limits : dashboard(limits),
              bench.gains());
      loop(idle);
    }

    void loop(BenchDashboard.State s) {
      bench.update(operator, inputs, s, now);
      now += 0.02;
      if (bench.limitsToShow() != null) {
        idle = state(Action.JOG, 1, 1, 0, bench.limitsToShow(), bench.gainsToShow());
      }
    }

    /** Turns the motor by {@code turns}, then presses the stop button. */
    void stop(boolean isUpper, double turns) {
      double sign = bench.mechanism().turns() < 0 ? -1 : 1;
      inputs.position += sign * turns * bench.mechanism().unitsPerTurn();
      loop(atStop(idle, isUpper, lower, upper));
    }
  }

  @Test
  void bothHardStopsMeasureTheMechanism() {
    var rig = new HandMoved(pivot(kraken(20)));
    rig.stop(false, 0.7);
    assertFalse(rig.bench.referenced(), "one stop is not enough the first time");
    rig.stop(true, 0);
    assertTrue(rig.bench.settingsStatus().startsWith("The motor has not turned"));

    // Stops that were never typed in are refused, and the first stop still counts.
    rig.lower = rig.upper = 0;
    rig.stop(true, 24.83);
    assertTrue(rig.bench.settingsStatus().startsWith("Type where both stops are"));
    rig.lower = -69;
    rig.upper = 80;
    rig.stop(true, 0);
    assertTrue(rig.bench.referenced(), rig.bench.settingsStatus());
    assertEquals(Math.toRadians(80), rig.inputs.position, 1e-9);
    assertEquals(24.83, rig.bench.mechanism().turns(), 1e-6);
    assertTrue(
        rig.bench.settingsStatus().contains("gear ratio 59.99:1"), rig.bench.settingsStatus());
    rig.loop(rig.idle);
    assertEquals("pivot(kraken(20)).travel(-69, 80, 24.83)", rig.bench.setupLine());

    // Close enough keeps the number; a different one replaces it.
    rig.stop(false, -24.7);
    assertTrue(rig.bench.settingsStatus().startsWith("Travel matches"));
    assertEquals(24.83, rig.bench.mechanism().turns(), 1e-6);
    rig.stop(true, 20);
    assertTrue(rig.bench.settingsStatus().startsWith("Travel measured"));
    assertEquals(20, rig.bench.mechanism().turns(), 1e-6);

    // A better tape measurement needs only one stop.
    rig.upper = 90;
    rig.stop(true, 0);
    assertEquals(Math.toRadians(90), rig.inputs.position, 1e-9);
    assertEquals(20, rig.bench.mechanism().turns(), 1e-6);
  }

  @Test
  void eitherStopCanGoFirstAndABackwardMotorIsFlipped() {
    var rig = new HandMoved(pivot(neo(20)));
    rig.stop(true, 0);
    rig.stop(false, 24.83);
    assertEquals(-24.83, rig.bench.mechanism().turns(), 1e-6);
    assertTrue(rig.bench.mechanism().profile().wiring().clockwisePositive());
    assertEquals(Math.toRadians(-69), rig.inputs.position, 1e-9);
    rig.stop(true, -24.83);
    assertTrue(rig.bench.settingsStatus().startsWith("Travel matches"), "stays flipped");
  }

  @Test
  void aSavedSetupNeedsOneStopAfterAPowerCycle() {
    var rig = new HandMoved(pivot(kraken(20)).travel(-69, 80, 24.83));
    assertFalse(rig.bench.referenced());
    rig.stop(false, 3);
    assertTrue(rig.bench.referenced(), rig.bench.settingsStatus());
    assertEquals("Position set at the lower stop", rig.bench.settingsStatus());

    // A motor that lost power forgets its position, so the next stop cannot be a measurement.
    rig.inputs.referenceLost = true;
    rig.loop(rig.idle);
    rig.inputs.referenceLost = false;
    rig.loop(rig.idle);
    assertFalse(rig.bench.referenced());
    rig.stop(true, 1);
    assertEquals("Position set at the upper stop", rig.bench.settingsStatus());
    assertEquals(24.83, rig.bench.mechanism().turns(), 1e-9);
  }

  @Test
  void measuringConvertsGainsAndLimits() {
    var rig = new HandMoved(elevator(kraken(20)).gains(2, 0, 0, 0.2, 0.1, 0.01, 0.5));
    rig.lower = 0;
    rig.upper = 1.5;
    double turnsPerSecond = rig.bench.limits().speed();
    rig.stop(false, 0);
    rig.stop(true, 15);
    assertEquals(0.1, rig.bench.mechanism().unitsPerTurn(), 1e-9);
    assertEquals(turnsPerSecond * 0.1, rig.bench.limits().speed(), 1e-9);
    var expected = new double[] {20, 0.2, 1, 0.1, 0.5};
    var g = rig.bench.gains();
    assertArrayEquals(expected, new double[] {g.kP(), g.kS(), g.kV(), g.kA(), g.kG()}, 1e-9);
  }

  @Test
  void hardStopsAreRefusedWhileEnabledAndMoving() {
    var rig = new HandMoved(pivot(kraken(20)).travel(-69, 80, 24.83));
    rig.inputs.velocity = 1;
    rig.stop(false, 0);
    assertFalse(rig.bench.referenced());
    rig.inputs.velocity = 0;
    rig.operator.enabled = true;
    rig.stop(false, 0);
    assertFalse(rig.bench.referenced());
    assertEquals("Disable before setting a stop", rig.bench.settingsStatus());
  }

  @Test
  void homeNeedsMeasuredTravel() {
    var rig = new Rig(pivot(kraken(20)));
    var idle = state(Action.JOG, 1, 1, 0, dashboard(rig.bench.limits()), Gains.ZERO);
    rig.disabled(pressed(idle, true, false));
    assertFalse(rig.bench.homeArmed());
  }

  @Test
  void aBackwardPivotIsMeasuredByJogging() {
    var rig = new Rig(pivot(kraken(20)));
    var idle = state(Action.JOG, 2, 1, 0, dashboard(rig.bench.limits()), Gains.ZERO);
    rig.disabled(idle);
    rig.disabled(atStop(idle, false, -69, 80));
    rig.hold(idle, 1);
    assertTrue(rig.bench.status().startsWith("Stopped moving"), "positive pushes into the stop");
    rig.hold(with(idle, Action.JOG, -2), 5);
    rig.disabled(idle);
    rig.disabled(atStop(idle, true, -69, 80));
    assertEquals(-21.7, rig.bench.mechanism().turns(), 0.01, rig.bench.settingsStatus());

    // Positive is up now, and a setpoint uses the true angle.
    var gains = new Gains(10, 0, 0.5, 0.2, 1, 0.15, 0.6);
    var move = state(Action.SETPOINT, 1, 1, 0.5, rig.bench.limitsToShow(), gains);
    rig.disabled(move);
    rig.hold(move, 4);
    assertEquals(0.5, rig.inputs.position, 0.03, rig.bench.status());
  }

  @Test
  void setupLinesAreValidJava() {
    assertEquals("roller(vortex(5))", roller(vortex(5)).java());
    assertEquals(
        "roller(neo(5)).followerOpposed(6).bus(\"CAN_S1\").inverted().gearRatio(4)"
            + ".gains(0.1, 0, 0, 0.2, 0.123, 0, 0)",
        roller(neo(5))
            .followerOpposed(6)
            .bus("CAN_S1")
            .inverted()
            .gearRatio(4)
            .gains(0.1, 0, 0, 0.2, 0.123, 0, 0)
            .java());
    for (var setup : List.of(elevator(kraken(1)), pivot(neo(1)), roller(vortex(1)))) {
      assertDoesNotThrow(setup::validate);
    }
    assertThrows(IllegalArgumentException.class, () -> pivot(neo(0)).validate());
    assertThrows(IllegalArgumentException.class, () -> pivot(kraken(5)).follower(5).validate());
    assertThrows(IllegalArgumentException.class, () -> pivot(kraken(5)).profile().validateReal());
  }

  @Test
  void exercisesEachSimulatedMechanismAndRejectsInvalidLimits() {
    for (Axis axis : Axis.values()) {
      var profile = MechanismProfile.simulation(axis);
      var io = new MechanismIOSim(profile);
      var input = new MechanismIO.MechanismIOInputs();
      assertTrue(io.voltage(2.0));
      for (int step = 0; step < 20; step++) io.updateInputs(input);
      assertTrue(input.connected[0]);
      assertTrue(input.velocity > 0.5, axis.name());
      io.neutral();
      io.updateInputs(input);
      assertEquals(0, input.volts[0]);
      var invalid = new Limits(0, 1, 10_000, 1, 1, 1, 1);
      assertFalse(invalid.within(profile.limits(), axis, profile.stoppingMargin()));
    }
  }
}
