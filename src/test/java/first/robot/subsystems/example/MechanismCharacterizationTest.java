package first.robot.subsystems.example;

import static org.junit.jupiter.api.Assertions.*;

import first.robot.subsystems.example.BenchProfile.Axis;
import first.robot.subsystems.example.MechanismCharacterization.Pass;
import first.robot.subsystems.example.MechanismCharacterization.Sample;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

class MechanismCharacterizationTest {
  @Test
  void recoversFeedforwardAndGeneratesFeedbackForAllAxes() {
    for (Axis axis : Axis.values()) {
      var fit = new MechanismCharacterization();
      for (Pass pass : Pass.values()) {
        boolean reverse = pass == Pass.RAMP_REVERSE || pass == Pass.STEP_REVERSE;
        boolean ramp = pass == Pass.RAMP_FORWARD || pass == Pass.RAMP_REVERSE;
        double direction = reverse ? -1 : 1;
        var samples = new ArrayList<Sample>();
        for (int i = 0; i < 60; i++) {
          double t = i * 0.02;
          double speed = direction * (ramp ? 0.15 + t * t : 0.2 + 1.5 * t);
          double acceleration = direction * (ramp ? 2 * t : 1.5);
          double position = -0.4 + direction * t * 0.5;
          double gravity =
              switch (axis) {
                case ELEVATOR -> 0.6;
                case PIVOT -> 0.6 * Math.cos(position);
                case ROLLER -> 0;
              };
          double volts = direction * 0.22 + 1.1 * speed + 0.3 * acceleration + gravity;
          samples.add(new Sample(t, position, speed, volts));
        }
        fit.finish(pass, samples);
      }
      var result = fit.fit(axis, 3.0);
      assertNotNull(result.gains(), result.summary());
      var gains = result.gains();
      assertEquals(0.22, gains.kS(), 1e-6);
      assertEquals(1.1, gains.kV(), 1e-6);
      assertEquals(0.3, gains.kA(), 1e-6);
      assertEquals(axis.bounded() ? 0.6 : 0, gains.kG(), 1e-6);
      assertEquals(axis.bounded() ? 4.8 : 0.4, gains.kP(), 1e-6);
      assertEquals(axis.bounded() ? 1.3 : 0, gains.kD(), 1e-6);
      assertEquals(0, gains.kI());
    }
  }

  @Test
  void rejectsIncompleteAndUnexcitedData() {
    var fit = new MechanismCharacterization();
    var stationary = List.of(new Sample(0, 0, 0, 0));
    fit.finish(Pass.RAMP_FORWARD, stationary);
    assertNull(fit.fit(Axis.ROLLER, 3.0).gains());
    for (Pass pass : Pass.values()) fit.finish(pass, stationary);
    assertNull(fit.fit(Axis.ROLLER, 3.0).gains());
  }
}
