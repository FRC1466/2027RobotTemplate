package first.robot.subsystems.mechanism;

import org.wpilib.math.trajectory.TrapezoidProfile;

/**
 * Robot-side motion profile shared by {@link MechanismIOSpark} and {@link MechanismIOSim}. A
 * bounded axis follows a {@link TrapezoidProfile} to a position; a roller ramps its velocity at the
 * acceleration limit. The first step after {@link #reset} starts from the measured state.
 */
final class ProfiledReference {
  private final boolean bounded;
  private MechanismProfile.Limits limits;
  private TrapezoidProfile.Constraints constraints;
  private TrapezoidProfile.State state = new TrapezoidProfile.State();
  private double acceleration;
  private boolean tracking;

  ProfiledReference(MechanismProfile.Axis axis) {
    bounded = axis.bounded();
  }

  void limits(MechanismProfile.Limits limits) {
    this.limits = limits;
    constraints = new TrapezoidProfile.Constraints(limits.profileSpeed(), limits.acceleration());
    reset();
  }

  void reset() {
    tracking = false;
    acceleration = 0;
  }

  boolean tracking() {
    return tracking;
  }

  TrapezoidProfile.State state() {
    return state;
  }

  /** Acceleration of the last step, for the kA feedforward term. */
  double acceleration() {
    return acceleration;
  }

  TrapezoidProfile.State step(double target, double position, double velocity, double dt) {
    if (!tracking) {
      state = new TrapezoidProfile.State(bounded ? position : 0, velocity);
      tracking = true;
    }
    TrapezoidProfile.State next;
    if (bounded) {
      var goal = new TrapezoidProfile.State(Math.clamp(target, limits.lower(), limits.upper()), 0);
      var sample = TrapezoidProfile.generate(constraints, state, goal).sampleAt(dt);
      next = new TrapezoidProfile.State(sample.position, sample.velocity);
    } else {
      double speed = Math.clamp(target, -limits.profileSpeed(), limits.profileSpeed());
      double step = limits.acceleration() * dt;
      next =
          new TrapezoidProfile.State(
              0, state.velocity + Math.clamp(speed - state.velocity, -step, step));
    }
    acceleration = (next.velocity - state.velocity) / dt;
    state = next;
    return next;
  }
}
