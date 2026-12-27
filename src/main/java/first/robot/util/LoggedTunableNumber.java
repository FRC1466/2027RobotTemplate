// Copyright (c) 2025-2026 Webb Robotics
// http://github.com/FRC1466

package first.robot.util;

import first.robot.Constants;
import java.util.function.DoubleSupplier;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

/**
 * A configured default with an override in tuning mode. AdvantageKit logs the override and replays
 * it. Dashboards edit it at {@code /Tunables/<key>}.
 */
public final class LoggedTunableNumber implements DoubleSupplier {
  private final double defaultValue;
  private final TunableDouble tuner;

  public LoggedTunableNumber(String key, double defaultValue) {
    this.defaultValue = defaultValue;
    tuner = Constants.TUNING_MODE ? Tunables.addDouble(key, defaultValue) : null;
  }

  public double get() {
    double value = tuner == null ? defaultValue : tuner.get();
    return Double.isFinite(value) ? value : defaultValue;
  }

  @Override
  public double getAsDouble() {
    return get();
  }
}
