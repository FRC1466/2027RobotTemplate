package first.robot;

/**
 * The two phases {@link Robot} runs each loop around the command scheduler. {@link RobotContainer}
 * runs the full robot; bench mode ({@code first.robot.bench}) supplies its own.
 */
public interface RobotLoop {
  /** Read and log inputs and coordinate, before commands run. */
  void periodic();

  /** Apply outputs after commands and interlocks run. */
  void periodicAfterScheduler();
}
