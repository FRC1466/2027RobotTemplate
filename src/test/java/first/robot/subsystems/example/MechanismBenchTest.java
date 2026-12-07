package first.robot.subsystems.example;

import static org.junit.jupiter.api.Assertions.*;

import first.robot.Constants.Mode;
import first.robot.subsystems.example.BenchProfile.Axis;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

class MechanismBenchTest {
  @Test
  void constructsOnlyTheRequestedIo() {
    BenchIO selected = new BenchIO() {};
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
    var sim = BenchProfile.simulation(Axis.PIVOT);
    var profile =
        new BenchProfile(
            Axis.PIVOT,
            new BenchProfile.Wiring("test", 1, false, 2, true, 10, 2 * Math.PI),
            sim.limits(),
            sim.reference(),
            sim.stoppingMargin(),
            true,
            sim.reviewedGains());
    var motor =
        new BenchIO() {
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
    var bench = new MechanismBench(profile, motor);
    var operator = new MechanismBench.OperatorInputs();
    operator.connected = true;
    operator.utility = true;
    var inputs = new BenchIO.BenchIOInputs();
    inputs.connected = new boolean[] {true, true};
    inputs.faults = new int[] {0, 0};
    inputs.volts = new double[2];
    inputs.currentAmps = new double[2];

    String limits = "-1, 1, 2, 3, 3, 20, 2";
    String test = "STEP 2";
    bench.update(operator, inputs, limits, test, "", 0);
    operator.enabled = true;
    operator.deadman = true;
    bench.update(operator, inputs, limits, test, "", 0.02);
    assertEquals(0, motor.volts, "held through enable");
    operator.deadman = false;
    bench.update(operator, inputs, limits, test, "", 0.04);
    operator.deadman = true;
    bench.update(operator, inputs, limits, test, "", 0.06);
    assertEquals(0, motor.volts, "axis has no valid position reference");

    operator.enabled = false;
    bench.update(operator, inputs, limits, test, "REF 1", 0.08);
    operator.enabled = true;
    operator.deadman = false;
    bench.update(operator, inputs, limits, test, "REF 1", 0.10);
    operator.deadman = true;
    bench.update(operator, inputs, "-1, 1, 2, 3, 1, 20, 2", test, "REF 1", 0.12);
    assertEquals(2, motor.volts, "enabled-time limits have no effect");
    inputs.connected[1] = false;
    bench.update(operator, inputs, limits, test, "REF 1", 0.14);
    assertEquals(0, motor.volts, "follower loss stops the leader");
    inputs.connected[1] = true;
    bench.update(operator, inputs, limits, test, "REF 1", 0.16);
    assertEquals(0, motor.volts, "reconnect while held cannot resume");

    operator.deadman = false;
    bench.update(operator, inputs, limits, test, "REF 1", 0.18);
    operator.deadman = true;
    bench.update(operator, inputs, limits, test, "REF 1", 0.20);
    assertEquals(2, motor.volts);
    inputs.position = 0.96;
    bench.update(operator, inputs, limits, test, "REF 1", 0.22);
    assertEquals(0, motor.volts);
    assertEquals("Travel margin reached", bench.status());

    inputs.position = 0;
    operator.deadman = false;
    bench.update(operator, inputs, limits, test, "REF 1", 0.24);
    operator.deadman = true;
    bench.update(operator, inputs, limits, test, "REF 1", 0.26);
    assertEquals(2, motor.volts);
    bench.update(operator, inputs, limits, test, "REF 1", 2.28);
    assertEquals(0, motor.volts);
    assertEquals("Run time reached", bench.status());

    operator.deadman = false;
    bench.update(operator, inputs, limits, test, "REF 1", 2.30);
    operator.deadman = true;
    bench.update(operator, inputs, limits, test, "REF 1", 2.32);
    operator.enabled = false;
    bench.update(operator, inputs, limits, test, "REF 1", 2.34);
    assertEquals(0, motor.volts);
    assertEquals("Disabled", bench.status());
  }

  @Test
  void exercisesEachSimulatedMechanismAndRejectsInvalidLimits() {
    for (Axis axis : Axis.values()) {
      var profile = BenchProfile.simulation(axis);
      var io = new MechanismIOSim(profile);
      var input = new BenchIO.BenchIOInputs();
      assertTrue(io.voltage(2.0));
      for (int step = 0; step < 20; step++) io.updateInputs(input);
      assertTrue(input.connected[0]);
      assertTrue(input.velocity > 0.5, axis.name());
      io.neutral();
      io.updateInputs(input);
      assertEquals(0, input.volts[0]);
      var invalid = new BenchProfile.Limits(0, 1, 10_000, 1, 1, 1, 1);
      assertFalse(invalid.within(profile.limits(), axis, profile.stoppingMargin()));
    }
  }
}
