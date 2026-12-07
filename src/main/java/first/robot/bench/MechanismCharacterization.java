package first.robot.bench;

import first.robot.subsystems.mechanism.MechanismProfile;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.List;
import org.ejml.simple.SimpleMatrix;

/** Fits the voltage model in mechanism units from four complete, bounded open-loop runs. */
final class MechanismCharacterization {
  enum Pass {
    RAMP_FORWARD,
    RAMP_REVERSE,
    STEP_FORWARD,
    STEP_REVERSE
  }

  record Sample(double seconds, double position, double velocity, double volts) {}

  record Result(MechanismProfile.Gains gains, String summary) {}

  private final EnumMap<Pass, List<Sample>> passes = new EnumMap<>(Pass.class);

  void clear() {
    passes.clear();
  }

  void finish(Pass pass, List<Sample> samples) {
    passes.put(pass, List.copyOf(samples));
  }

  void discard(Pass pass) {
    passes.remove(pass);
  }

  int completed() {
    return passes.size();
  }

  Result fit(MechanismProfile.Axis axis, double speedLimit) {
    if (completed() != Pass.values().length)
      return new Result(null, completed() + "/4 runs collected");
    int columns = axis.bounded() ? 4 : 3;
    var rows = new ArrayList<double[]>();
    var targets = new ArrayList<Double>();
    var counts = new ArrayList<Integer>();
    double minSpeed = Math.max(1e-4, speedLimit * 0.01);
    for (Pass pass : Pass.values()) {
      var samples = passes.get(pass);
      int before = rows.size();
      boolean reverse = pass == Pass.RAMP_REVERSE || pass == Pass.STEP_REVERSE;
      for (int i = 2; i + 2 < samples.size(); i++) {
        Sample center = samples.get(i);
        double velocity = center.velocity();
        if ((reverse ? -velocity : velocity) < minSpeed) continue;
        double acceleration = slope(samples, i);
        if (!Double.isFinite(acceleration)) continue;
        double gravity = axis == MechanismProfile.Axis.PIVOT ? Math.cos(center.position()) : 1.0;
        double[] row =
            axis.bounded()
                ? new double[] {Math.signum(velocity), velocity, acceleration, gravity}
                : new double[] {Math.signum(velocity), velocity, acceleration};
        rows.add(row);
        targets.add(center.volts());
      }
      counts.add(rows.size() - before);
    }
    if (counts.stream().anyMatch(count -> count < 8)) {
      return new Result(null, "Too few usable samples per pass: " + counts);
    }

    var matrix = new SimpleMatrix(rows.toArray(double[][]::new));
    var voltage = new SimpleMatrix(rows.size(), 1);
    var scales = new double[columns];
    for (int i = 0; i < rows.size(); i++) voltage.set(i, targets.get(i));
    for (int col = 0; col < columns; col++) {
      scales[col] = matrix.getColumn(col).normF();
      if (!(scales[col] > 1e-9)) return new Result(null, "Insufficient excitation: " + counts);
      matrix.setColumn(col, matrix.getColumn(col).divide(scales[col]));
    }
    var decomposition = matrix.svd();
    if (decomposition.getSingleValue(columns - 1) < 1e-4 * decomposition.getSingleValue(0)) {
      return new Result(null, "Ill-conditioned voltage model: " + counts);
    }
    var coefficients = matrix.solve(voltage);
    double rmse = matrix.mult(coefficients).minus(voltage).normF() / Math.sqrt(rows.size());
    double mean = targets.stream().mapToDouble(Double::doubleValue).average().orElseThrow();
    double variance =
        targets.stream().mapToDouble(v -> (v - mean) * (v - mean)).average().orElseThrow();
    double rSquared = 1 - rmse * rmse / variance;
    double kS = coefficients.get(0) / scales[0];
    double kV = coefficients.get(1) / scales[1];
    double kA = coefficients.get(2) / scales[2];
    double kG = axis.bounded() ? coefficients.get(3) / scales[3] : 0;
    // A velocity loop must target a faster response than the identified open-loop plant
    // to produce useful positive feedback. Limit the speedup on a fast roller.
    double tau = axis.bounded() ? 0.25 : Math.min(0.20, 0.75 * kA / kV);
    double kP = axis.bounded() ? kA / (tau * tau) : Math.max(0, kA / tau - kV);
    double kD = axis.bounded() ? Math.max(0, 2 * kA / tau - kV) : 0;
    var gains = new MechanismProfile.Gains(kP, 0, kD, kS, kV, kA, kG);
    String quality =
        MechanismProfile.format("%s samples, RMSE %.3f V, R² %.3f", counts, rmse, rSquared);
    if (!gains.valid() || !(kV > 0 && kA > 0) || !(rSquared >= 0.85)) {
      return new Result(null, "Rejected voltage model: " + quality);
    }
    return new Result(gains, quality);
  }

  private static double slope(List<Sample> samples, int center) {
    double meanTime = 0;
    double meanSpeed = 0;
    for (int i = center - 2; i <= center + 2; i++) {
      if (i > center - 2) {
        double dt = samples.get(i).seconds() - samples.get(i - 1).seconds();
        if (!(dt > 0 && dt <= 0.05)) return Double.NaN;
      }
      meanTime += samples.get(i).seconds() / 5;
      meanSpeed += samples.get(i).velocity() / 5;
    }
    double numerator = 0;
    double denominator = 0;
    for (int i = center - 2; i <= center + 2; i++) {
      double time = samples.get(i).seconds() - meanTime;
      numerator += time * (samples.get(i).velocity() - meanSpeed);
      denominator += time * time;
    }
    return numerator / denominator;
  }
}
