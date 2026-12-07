package first.robot.subsystems.example;

import static org.junit.jupiter.api.Assertions.*;

import first.robot.subsystems.example.BenchProfile.Axis;
import first.robot.subsystems.example.BenchProfile.Controller;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

class MechanismIOSparkTest {
  private static BenchProfile pivot(Controller controller, String bus, int leader, int follower) {
    var sim = BenchProfile.simulation(Axis.PIVOT);
    return new BenchProfile(
        Axis.PIVOT,
        new BenchProfile.Wiring(controller, bus, leader, false, follower, true, 60, 2 * Math.PI),
        sim.limits(),
        sim.reference(),
        sim.stoppingMargin(),
        true,
        sim.reviewedGains());
  }

  @Test
  void validatesRevBusAndIds() {
    assertDoesNotThrow(() -> pivot(Controller.SPARK_MAX, "CAN_S0", 10, 11).validateReal());
    assertDoesNotThrow(() -> pivot(Controller.SPARK_FLEX, "CAN_S3", 10, -1).validateReal());
    assertThrows(
        IllegalArgumentException.class,
        () -> pivot(Controller.SPARK_MAX, "canivore", 10, 11).validateReal());
    assertThrows(
        IllegalArgumentException.class,
        () -> pivot(Controller.SPARK_MAX, "CAN_S0", 0, -1).validateReal());
    // Existing Talon FX profiles keep their Phoenix bus names.
    assertDoesNotThrow(() -> pivot(Controller.TALON_FX, "canivore", 0, 1).validateReal());
    assertEquals(
        Controller.TALON_FX,
        new BenchProfile.Wiring("rio", 1, false, -1, false, 10, 1.0).controller());
  }

  @Test
  void convertsMechanismGainsToSparkNativeUnits() {
    var gains = new BenchProfile.Gains(12, 6, 0.6, 0.2, 1.2, 0.12, 0.5);
    // Pivot: 60 motor rotations per pivot rotation, radians.
    double radPerMotorRotation = 2 * Math.PI / 60;
    var position = MechanismIOSpark.sparkGains(gains, radPerMotorRotation, true);
    // 12 V/rad -> duty per motor rotation of error.
    assertEquals(12 * radPerMotorRotation / 12, position.kP(), 1e-12);
    assertEquals(6 * radPerMotorRotation / 12 * 0.001, position.kI(), 1e-12);
    assertEquals(0.6 * radPerMotorRotation / 12 / 0.001, position.kD(), 1e-12);
    // Feedforward stays in mechanism units on the robot controller.
    assertEquals(0.2, position.kS(), 1e-12);
    assertEquals(1.2, position.kV(), 1e-12);
    assertEquals(0.12, position.kA(), 1e-12);
    assertEquals(0.5, position.kG(), 1e-12);

    // Roller velocity: error is in RPM, so kP scales by mechanism rotations per RPM.
    double rotPerMotorRotation = 1.0 / 3;
    var velocity = MechanismIOSpark.sparkGains(gains, rotPerMotorRotation, false);
    assertEquals(12 * rotPerMotorRotation / 60 / 12, velocity.kP(), 1e-12);
  }

  @Test
  void feedforwardUsesTheProfiledStateInMechanismUnits() {
    var gains = new BenchProfile.Gains(0, 0, 0, 0.2, 1.5, 0.1, 0.6);
    // Pivot at 60 degrees, moving up at 1 rad/s and accelerating at 2 rad/s².
    assertEquals(
        0.2 + 1.5 + 0.2 + 0.6 * 0.5,
        MechanismIOSpark.feedforward(gains, Axis.PIVOT, Math.toRadians(60), 1, 2),
        1e-9);
    // Elevator holding still: only gravity.
    assertEquals(0.6, MechanismIOSpark.feedforward(gains, Axis.ELEVATOR, 0.4, 0, 0), 1e-12);
    // Roller reversing: kS follows the direction, no gravity.
    assertEquals(-0.2 - 1.5 * 2, MechanismIOSpark.feedforward(gains, Axis.ROLLER, 0, -2, 0), 1e-12);
    assertEquals(0, MechanismIOSpark.feedforward(null, Axis.PIVOT, 0, 1, 1));
  }

  @Test
  void hardwareFactorySelectsTheControllerAdapter() {
    assertTrue(HAL.initialize());
    BenchIO io = BenchIO.hardware(pivot(Controller.SPARK_MAX, "CAN_S0", 20, -1));
    assertInstanceOf(MechanismIOSpark.class, io);
    var inputs = new BenchIO.BenchIOInputs();
    io.updateInputs(inputs);
    assertEquals(1, inputs.connected.length);
    io.neutral();
  }
}
