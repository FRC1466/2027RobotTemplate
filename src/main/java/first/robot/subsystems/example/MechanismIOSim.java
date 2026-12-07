package first.robot.subsystems.example;

/** Approximate mechanism-side model for exercising the isolated bench workflow. */
final class MechanismIOSim implements BenchIO {
  private static final double PERIOD = 0.020;
  private final BenchProfile profile;
  private BenchProfile.Limits limits;
  private BenchProfile.Gains gains;
  private double position;
  private double velocity;
  private double request;
  private double profileVelocity;
  private boolean active;
  private boolean closedLoop;

  MechanismIOSim(BenchProfile profile) {
    this.profile = profile;
    limits = profile.limits();
    gains = profile.reviewedGains();
    position = profile.reference();
  }

  @Override
  public void updateInputs(BenchIOInputs inputs) {
    double gravity =
        switch (profile.axis()) {
          case ELEVATOR -> 0.7;
          case PIVOT -> 0.6 * Math.cos(position);
          case ROLLER -> 0.0;
        };
    double volts = active ? request : 0;
    if (active && closedLoop) {
      double desiredSpeed =
          profile.axis().bounded()
              ? Math.clamp((request - position) * 4, -limits.speed(), limits.speed())
              : request;
      profileVelocity +=
          Math.clamp(
              desiredSpeed - profileVelocity,
              -limits.acceleration() * PERIOD,
              limits.acceleration() * PERIOD);
      volts = gravity + profileVelocity + gains.kP() * (profileVelocity - velocity);
    }
    volts = Math.clamp(volts, -limits.volts(), limits.volts());
    double drivingVoltage = volts - gravity;
    double friction =
        Math.abs(velocity) > 0.001
            ? Math.copySign(0.2, velocity)
            : Math.clamp(drivingVoltage, -0.2, 0.2);
    velocity = active ? velocity + PERIOD * (drivingVoltage - friction - velocity) / 0.15 : 0;
    position += PERIOD * velocity;
    if (profile.axis().bounded()) {
      double clamped = Math.clamp(position, profile.limits().lower(), profile.limits().upper());
      if (clamped != position) velocity = 0;
      position = clamped;
    }
    int count = profile.motorCount();
    inputs.connected = new boolean[count];
    inputs.faults = new int[count];
    java.util.Arrays.fill(inputs.connected, true);
    inputs.position = position;
    inputs.velocity = velocity;
    inputs.setpoint = closedLoop ? request : position;
    inputs.volts = new double[count];
    inputs.currentAmps = new double[count];
    inputs.temperatureCelsius = new double[count];
    java.util.Arrays.fill(inputs.volts, volts);
    java.util.Arrays.fill(inputs.currentAmps, Math.abs(volts - velocity) * 2 / count);
    java.util.Arrays.fill(inputs.temperatureCelsius, 25);
  }

  @Override
  public boolean configure(BenchProfile.Limits limits, BenchProfile.Gains gains) {
    this.limits = limits;
    this.gains = gains;
    return true;
  }

  @Override
  public boolean reference(double position) {
    this.position = position;
    velocity = 0;
    return true;
  }

  @Override
  public boolean voltage(double volts) {
    request = volts;
    closedLoop = false;
    active = true;
    return true;
  }

  @Override
  public boolean setpoint(double target) {
    if (gains == null) return false;
    if (!active || !closedLoop) profileVelocity = velocity;
    request = target;
    closedLoop = true;
    active = true;
    return true;
  }

  @Override
  public void neutral() {
    active = false;
    closedLoop = false;
  }
}
