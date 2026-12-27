package first.robot.bench;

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

  private static MechanismBench bench(MechanismProfile profile, MechanismIO io) {
    var bench = new MechanismBench(profile, io, null);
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
        test, volts, rampRate, setpoint, limits, gains, false, false, false, false, false, false);
  }

  private static BenchDashboard.State pressed(
      BenchDashboard.State s,
      boolean setReference,
      boolean home,
      boolean clearRuns,
      boolean useFittedGains) {
    return new BenchDashboard.State(
        s.test(),
        s.volts(),
        s.rampRate(),
        s.setpoint(),
        s.limits(),
        s.gains(),
        setReference,
        home,
        clearRuns,
        useFittedGains,
        false,
        false);
  }

  private static BenchDashboard.State atStop(BenchDashboard.State s, boolean upper) {
    return new BenchDashboard.State(
        s.test(),
        s.volts(),
        s.rampRate(),
        s.setpoint(),
        s.limits(),
        s.gains(),
        false,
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

    Rig(MechanismProfile profile) {
      io = new MechanismIOSim(profile);
      bench = bench(profile, io);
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
    var sim = MechanismProfile.simulation(Axis.PIVOT);
    var profile =
        new MechanismProfile(
            Axis.PIVOT,
            new MechanismProfile.Wiring("test", 1, false, 2, true, 10, 2 * Math.PI),
            sim.limits(),
            0,
            sim.stoppingMargin(),
            true,
            sim.gains());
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
    var bench = bench(profile, motor);
    var operator = new MechanismBench.OperatorInputs();
    operator.connected = true;
    operator.utility = true;
    var inputs = new MechanismIO.MechanismIOInputs();
    inputs.connected = new boolean[] {true, true};
    inputs.faults = new int[] {0, 0};
    inputs.volts = new double[2];
    inputs.currentAmps = new double[2];

    var limits = new Limits(-1, 1, 2, 3, 3, 20, 2);
    var test = state(Action.STEP, 2, 1, 0, limits, sim.gains());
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
    bench.update(operator, inputs, pressed(test, true, false, false, false), 0.08);
    assertTrue(bench.referenced());
    operator.enabled = true;
    operator.deadman = false;
    bench.update(operator, inputs, test, 0.10);
    operator.deadman = true;
    var tighter = state(Action.STEP, 2, 1, 0, new Limits(-1, 1, 2, 3, 1, 20, 2), sim.gains());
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
    inputs.position = 0.96;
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
    var profile = MechanismProfile.simulation(Axis.ROLLER);
    var rig = new Rig(profile);
    var start = state(Action.SETPOINT, 1, 1, 4, profile.limits(), profile.gains());
    rig.disabled(start);
    rig.operator.enabled = true;
    rig.operator.deadman = false;
    rig.loop(start);
    rig.operator.deadman = true;
    for (int i = 0; i < 50; i++) rig.loop(start);
    assertEquals(4, rig.inputs.velocity, 0.3, "roller reaches its speed setpoint");

    var stronger = new Gains(2.0, 0, 0, 0.2, 1, 0.15, 0);
    var edited = state(Action.SETPOINT, 1, 1, 5, profile.limits(), stronger);
    rig.loop(edited);
    assertEquals(stronger, rig.bench.gains(), "applied without disabling");
    assertTrue(rig.bench.status().startsWith("Running"), rig.bench.status());
    for (int i = 0; i < 50; i++) rig.loop(edited);
    assertEquals(5, rig.inputs.velocity, 0.3, "setpoint follows the edited target while held");

    var invalid =
        state(Action.SETPOINT, 1, 1, 5, profile.limits(), new Gains(-1, 0, 0, 0, 0, 0, 0));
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
    var plant = new Gains(0, 0, 0, 0.3, 2.0, 0.2, 0.9);
    var profile =
        new MechanismProfile(
            Axis.ELEVATOR,
            null,
            new Limits(0, 1.5, 1.8, 4, 6, 120, 6),
            0,
            0.05,
            true,
            plant,
            new MechanismProfile.Homing(-0.5));
    var rig = new Rig(profile);
    var limits = profile.limits();
    var idle = state(Action.JOG, 1, 2, 1.0, limits, Gains.ZERO);
    rig.disabled(idle);
    rig.disabled(idle);

    // Home against the bottom stop.
    rig.disabled(pressed(idle, false, true, false, false));
    assertTrue(rig.bench.homeArmed());
    rig.hold(idle, 2.0);
    assertTrue(rig.bench.referenced(), rig.bench.status());
    assertFalse(rig.bench.homeArmed());
    assertEquals(0, rig.inputs.position, 0.01);

    // Four characterization passes, repositioning by the passes themselves.
    rig.hold(with(idle, Action.RAMP, 6), 6);
    rig.hold(with(idle, Action.RAMP, -6), 6);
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
    rig.disabled(pressed(idle, false, false, false, true));
    assertEquals(fitted, rig.bench.gainsToShow());
    var tuned = state(Action.SETPOINT, 1, 2, 1.0, limits, fitted);
    rig.disabled(tuned);
    assertEquals(fitted, rig.bench.gains());
    rig.hold(tuned, 3);
    assertEquals(1.0, rig.inputs.position, 0.02, rig.bench.status());
  }

  /** A 60:1 pivot moved by hand. {@code inputs.position} is what the encoder reports. */
  private static final class HandMoved {
    final MechanismIO.MechanismIOInputs inputs = new MechanismIO.MechanismIOInputs();
    final MechanismBench.OperatorInputs operator = new MechanismBench.OperatorInputs();
    final BenchDashboard.State idle;
    final MechanismBench bench;
    double now;

    HandMoved() {
      var sim = MechanismProfile.simulation(Axis.PIVOT);
      var wiring = new MechanismProfile.Wiring("canivore", 20, false, -1, false, 60, 2 * Math.PI);
      var profile =
          new MechanismProfile(
              Axis.PIVOT, wiring, sim.limits(), -1.2, sim.stoppingMargin(), true, sim.gains());
      idle = state(Action.JOG, 1, 1, 0, profile.limits(), profile.gains());
      inputs.connected = new boolean[] {true};
      inputs.faults = new int[1];
      inputs.volts = new double[1];
      inputs.currentAmps = new double[1];
      bench =
          bench(
              profile,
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
      loop(idle);
    }

    void loop(BenchDashboard.State s) {
      bench.update(operator, inputs, s, now);
      now += 0.02;
    }

    /** Presses the stop button after the encoder moved by {@code change}. */
    void stop(boolean upper, double change) {
      inputs.position += change;
      loop(atStop(idle, upper));
    }
  }

  @Test
  void bothHardStopsCheckTheGearRatio() {
    var good = new HandMoved();
    good.stop(false, 0.7);
    assertTrue(good.bench.referenced());
    assertEquals(-1.2, good.inputs.position);
    good.stop(true, 0);
    assertTrue(good.bench.settingsStatus().startsWith("Position has not changed"));
    assertTrue(good.bench.referenced(), "the first stop still counts");
    good.stop(true, 2.59);
    assertTrue(good.bench.referenced(), good.bench.settingsStatus());
    assertEquals(1.4, good.inputs.position);
    good.stop(false, -2.6);
    assertTrue(good.bench.settingsStatus().startsWith("Gear ratio OK"));

    // Really 48:1, so the encoder reports 48/60 of the 2.6 rad travel.
    closeBenches();
    var wrong = new HandMoved();
    wrong.stop(true, 0);
    assertEquals(1.4, wrong.inputs.position, "either stop can go first");
    wrong.stop(false, -2.6 * 48 / 60);
    assertFalse(wrong.bench.referenced());
    assertTrue(
        wrong.bench.settingsStatus().endsWith("Try 48.00 instead of 60.00"),
        wrong.bench.settingsStatus());

    closeBenches();
    var backward = new HandMoved();
    backward.stop(false, 0);
    backward.stop(true, -2.6);
    assertFalse(backward.bench.referenced());
    assertTrue(backward.bench.settingsStatus().startsWith("Wrong direction"));
  }

  @Test
  void hardStopsAreRefusedWhileEnabledAndMoving() {
    var rig = new HandMoved();
    rig.inputs.velocity = 1;
    rig.stop(false, 0);
    assertFalse(rig.bench.referenced());
    rig.inputs.velocity = 0;
    rig.operator.enabled = true;
    rig.stop(false, 0);
    assertFalse(rig.bench.referenced());
    assertEquals("Disable before setting the reference", rig.bench.settingsStatus());
  }

  @Test
  void homeNeedsAProfileHoming() {
    var sim = MechanismProfile.simulation(Axis.PIVOT);
    var profile =
        new MechanismProfile(
            Axis.PIVOT,
            null,
            sim.limits(),
            sim.reference(),
            sim.stoppingMargin(),
            true,
            sim.gains());
    var rig = new Rig(profile);
    var idle = state(Action.JOG, 1, 1, 0, profile.limits(), profile.gains());
    rig.disabled(pressed(idle, false, true, false, false));
    assertFalse(rig.bench.homeArmed());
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
