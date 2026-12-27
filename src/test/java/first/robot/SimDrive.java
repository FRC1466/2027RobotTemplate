package first.robot;

import first.robot.generated.TunerConstants;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.GyroIOBlank;
import first.robot.subsystems.drive.ModuleIOSim;

/** The one simulated drive shared by tests. Its alerts can only be created once per process. */
public final class SimDrive {
  private static Drive drive;

  private SimDrive() {}

  /** Call after HAL is initialized. */
  public static Drive get() {
    if (drive == null) {
      drive =
          new Drive(
              new GyroIOBlank(),
              new ModuleIOSim(TunerConstants.FrontLeft),
              new ModuleIOSim(TunerConstants.FrontRight),
              new ModuleIOSim(TunerConstants.BackLeft),
              new ModuleIOSim(TunerConstants.BackRight));
    }
    return drive;
  }
}
