package first.robot.opmode;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.opmode.OpMode;

/**
 * An OpMode that is one Commands v3 command: scheduled on enable, cancelled on disable.
 *
 * <p>Set default commands and bind buttons <b>inside</b> the command, not in a constructor. The
 * robot builds a new OpMode after every disable, but Commands v3 keeps an OpMode's bindings until a
 * different OpMode is selected. Bindings made in a constructor would therefore pile up each time
 * the same OpMode is enabled again. Bindings made inside a command end with that command.
 */
public abstract class CommandOpMode implements OpMode {
  private Command command;

  /** Builds the command for one enabled run. It should park if it has nothing left to do. */
  protected abstract Command command();

  @Override
  public void start() {
    command = command();
    if (!Scheduler.getDefault().schedule(command).successful()) {
      DriverStationErrors.reportError("Could not start OpMode " + command.name(), false);
    }
  }

  @Override
  public void end() {
    Scheduler.getDefault().cancel(command);
  }
}
