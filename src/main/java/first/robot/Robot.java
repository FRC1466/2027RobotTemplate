// Copyright (c) 2021-2026 Littleton Robotics
// SPDX-License-Identifier: BSD-3-Clause

package first.robot;

import com.ctre.phoenix6.SignalLogger;
import com.revrobotics.util.StatusLogger;
import first.robot.auto.AutoRoutines;
import first.robot.bench.Bench;
import first.robot.bench.BenchRobot;
import first.robot.subsystems.Choreographer;
import first.robot.subsystems.Choreographer.State;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.DriveCharacterization;
import first.robot.subsystems.vision.Vision;
import first.robot.util.FullSubsystem;
import java.io.IOException;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.time.LocalDateTime;
import java.time.format.DateTimeFormatter;
import java.util.List;
import java.util.Properties;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.hardware.power.PowerDistribution.ModuleType;
import org.wpilib.net.WebServer;
import org.wpilib.system.Filesystem;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/**
 * Owns the subsystems and runs them around the command scheduler. OpModes take this class in their
 * constructor and use its public fields.
 *
 * <p>Every field from {@link #drive} down is null when there is no drive: in bench mode, and on a
 * real robot until {@code Constants.ENABLE_REAL_DRIVE} is on. No OpMode here is listed then.
 */
public class Robot extends LoggedOpModeRobot {
  /** Staging folder for Phoenix and REV logs while AdvantageKit copies them into its own log. */
  private static final String VENDOR_LOG_DIRECTORY = "/home/systemcore/logs/";

  public final Drive drive;
  public final DriveControls controls;
  public final Vision vision;
  public final AutoRoutines autos;
  public final Choreographer choreographer;
  public final DriveCharacterization characterization;

  /** Every subsystem {@link #robotPeriodic} runs. Add new ones here. */
  private final List<FullSubsystem> subsystems;

  /** Runs in place of everything above in bench mode. Null for the full robot. */
  private final BenchRobot benchRobot;

  private final RobotReadiness readiness = new RobotReadiness();
  private final Alert configurationAlert =
      new Alert(
          "SwerveConfig",
          "Swerve hardware disabled. Verify the Tuner constants before enabling.",
          Level.HIGH);
  private final RobotDiagnostics diagnostics;
  private final Scheduler scheduler = Scheduler.getDefault();

  public Robot() {
    Logger.recordMetadata("ProjectName", "1466 TalonFX Swerve");
    recordBuildMetadata();
    Logger.recordMetadata("RuntimeMode", Constants.currentMode.name());
    // Bench mode boots one mechanism instead of the robot. See first.robot.bench.Bench.
    boolean bench = Bench.selected();
    Logger.recordMetadata("OperatingProfile", bench ? "Bench " + Bench.axis() : "Full robot");
    Logger.recordMetadata("TuningMode", Boolean.toString(Constants.TUNING_MODE));
    WPILOGWriter logFile = null;
    switch (Constants.currentMode) {
      case REAL -> {
        logFile = new WPILOGWriter();
        Logger.addDataReceiver(logFile);
        Logger.addDataReceiver(new NT4Publisher());
        Logger.setVendorLogDirectory(VENDOR_LOG_DIRECTORY);
        if (Constants.LOG_POWER_DISTRIBUTION) {
          Logger.enablePowerDistributionLogging(
              new PowerDistribution(CANPort.CAN_S0, 1, ModuleType.REV));
        }
      }
      case SIM -> {
        // Name the file here. Windows cannot rename an open log, so automatic naming never
        // finishes.
        String startTime =
            LocalDateTime.now().format(DateTimeFormatter.ofPattern("yy-MM-dd_HH-mm-ss"));
        logFile = new WPILOGWriter("logs/akit_" + startTime + ".wpilogxz");
        Logger.addDataReceiver(logFile);
        Logger.addDataReceiver(new NT4Publisher());
      }
      case REPLAY -> {
        setUseTiming(false);
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(
            new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")).withNoCompression());
      }
    }
    Logger.start();
    if (Constants.currentMode == Constants.Mode.REAL) {
      // Both loggers start on their own. Set their folder after Logger.start and before any device.
      SignalLogger.setPath(VENDOR_LOG_DIRECTORY);
      StatusLogger.setLogDirectory(VENDOR_LOG_DIRECTORY);
    }
    if (Constants.currentMode != Constants.Mode.REPLAY) {
      // Serves the deploy folder so Elastic's Download from Robot can find elastic-layout.json.
      WebServer.start(5800, Filesystem.getDeployDirectory().getPath());
    }
    diagnostics = new RobotDiagnostics(logFile);

    drive = bench ? null : Drive.create();
    boolean hasDrive = drive != null;
    controls = hasDrive ? new DriveControls(drive) : null;
    vision = hasDrive ? Vision.create(drive::addVisionMeasurement, drive::getSimPose) : null;
    autos = hasDrive ? new AutoRoutines(drive) : null;
    choreographer = hasDrive ? new Choreographer(drive) : null;
    characterization = hasDrive ? new DriveCharacterization(drive) : null;
    subsystems = hasDrive ? List.of(drive) : List.of();
    configurationAlert.set(!bench && !hasDrive);
    Logger.recordOutput("Drive/Configured", hasDrive);

    if (hasDrive) {
      // LoggedOpModeRobot already listed every @Teleop, @Autonomous and @Utility class. Auto
      // routines include drawn path files, so they are added here instead of annotated.
      for (var routine : autos.routines()) {
        addOpMode(
            RobotMode.AUTONOMOUS,
            routine.name(),
            AutoRoutines.group(routine),
            () -> autos.opMode(routine));
      }
    } else {
      // The annotated OpModes need a drive.
      clearOpModes();
    }
    benchRobot = bench ? Bench.start(this) : null;
    publishOpModes();
  }

  private static void recordBuildMetadata() {
    var metadata = new Properties();
    try (var file = Robot.class.getResourceAsStream("/robot-build.properties")) {
      if (file != null) {
        metadata.load(new InputStreamReader(file, StandardCharsets.UTF_8));
      }
    } catch (IOException error) {
      System.err.println("Could not read build metadata: " + error.getMessage());
    }
    for (String key : new String[] {"BuildDate", "GitSHA", "GitDate", "GitBranch", "GitDirty"}) {
      Logger.recordMetadata(key, metadata.getProperty(key, "Unknown"));
    }
  }

  /** Runs after the selected OpMode, which only schedules and cancels its command. */
  @Override
  public void robotPeriodic() {
    diagnostics.beginLoop();
    if (benchRobot != null) {
      benchRobot.periodic();
    } else {
      readInputsAndCoordinate();
    }
    diagnostics.recordPhase("InputsAndCoordination");
    scheduler.run();
    diagnostics.recordPhase("Commands");
    if (benchRobot != null) {
      benchRobot.periodicAfterScheduler();
    } else {
      applyOutputs();
    }
    diagnostics.recordPhase("Outputs");
    diagnostics.periodic(scheduler);
  }

  private void readInputsAndCoordinate() {
    subsystems.forEach(FullSubsystem::periodic);
    if (drive != null) {
      vision.periodic();
      controls.updateInputs();
      State state =
          choreographer.periodic(
              autos.updateInputs(),
              controls.teleopEnabled(),
              controls.testEnabled(),
              controls.connected());
      autos.periodic();
      if (state == State.AUTONOMOUS) {
        controls.resetHeading();
      }
    }
    readiness.update(drive, controls, vision, autos);
  }

  private void applyOutputs() {
    if (choreographer != null) {
      choreographer.enforceOutputInterlocks();
    }
    subsystems.forEach(FullSubsystem::periodicAfterScheduler);
  }
}
