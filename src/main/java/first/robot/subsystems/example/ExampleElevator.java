package first.robot.subsystems.example;

import first.robot.util.FullSubsystem;
import first.robot.util.GoalTimeout;
import java.util.Arrays;
import org.littletonrobotics.junction.Logger;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/**
 * Copyable profiled elevator. The coordinator must establish a position reference before motion.
 */
public final class ExampleElevator extends FullSubsystem {
  private static final double TOLERANCE_METERS = 0.01;
  private final BenchIO io;
  private final BenchProfile profile;
  private final BenchIOInputsAutoLogged inputs = new BenchIOInputsAutoLogged();
  private final GoalTimeout timeout =
      new GoalTimeout("ExampleElevatorTimeout", "Elevator did not reach its goal.");
  private final Alert fault =
      new Alert("ExampleElevator", "Elevator feedback or output fault.", Level.HIGH);
  private boolean referenced;
  private boolean neutralRequested;
  private double goalMeters;

  public static ExampleElevator simulated() {
    var profile = BenchProfile.simulation(BenchProfile.Axis.ELEVATOR);
    var elevator = new ExampleElevator(profile, new MechanismIOSim(profile));
    elevator.referenceAtKnownPosition();
    return elevator;
  }

  /** Real elevator on the profile's controller: Talon FX (Kraken) or SPARK (NEO, Vortex). */
  public static ExampleElevator hardware(BenchProfile profile) {
    if (profile.axis() != BenchProfile.Axis.ELEVATOR)
      throw new IllegalArgumentException("Expected elevator profile");
    return new ExampleElevator(profile, BenchIO.hardware(profile));
  }

  public ExampleElevator(BenchProfile profile, BenchIO io) {
    this.profile = profile;
    this.io = io;
    goalMeters = profile.reference();
  }

  /** Call while disabled, with the elevator secured at its documented reference position. */
  public boolean referenceAtKnownPosition() {
    referenced =
        io.configure(profile.limits(), profile.reviewedGains())
            && io.reference(profile.reference());
    return referenced;
  }

  public void setGoal(double meters) {
    if (Double.isFinite(meters))
      goalMeters = Math.clamp(meters, profile.limits().lower(), profile.limits().upper());
  }

  /** Neutral for one loop. A valid position goal can resume when the coordinator permits. */
  public void neutral() {
    neutralRequested = true;
  }

  public boolean isNear(double requestedMeters) {
    return referenced
        && healthy()
        && Math.abs(inputs.position - requestedMeters) < TOLERANCE_METERS;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("ExampleElevator", inputs);
    if (inputs.referenceLost) referenced = false;
  }

  @Override
  public void periodicAfterScheduler() {
    boolean canRun = referenced && healthy() && profile.reviewedGains() != null;
    boolean running = canRun && !neutralRequested;
    boolean outputFailed = running && !io.setpoint(goalMeters);
    if (!running || outputFailed) io.neutral();
    fault.set(!healthy() || outputFailed);
    timeout.update(running && !outputFailed, goalMeters, isNear(goalMeters), 2.0);
    Logger.recordOutput("ExampleElevator/GoalMeters", goalMeters);
    Logger.recordOutput("ExampleElevator/Referenced", referenced);
    Logger.recordOutput(
        "Diagnostics/ExampleElevator/GoalErrorMeters", goalMeters - inputs.position);
    Logger.recordOutput(
        "Diagnostics/ExampleElevator/TrackingErrorMeters", inputs.setpoint - inputs.position);
    Logger.recordOutput(
        "Diagnostics/ExampleElevator/TotalStatorCurrentAmps",
        Arrays.stream(inputs.currentAmps).sum());
    neutralRequested = false;
  }

  private boolean healthy() {
    if (inputs.connected.length == 0
        || inputs.faults.length != inputs.connected.length
        || !Double.isFinite(inputs.position)
        || !Double.isFinite(inputs.velocity)) return false;
    for (int i = 0; i < inputs.connected.length; i++) {
      if (!inputs.connected[i] || inputs.faults[i] != 0) return false;
    }
    return true;
  }
}
