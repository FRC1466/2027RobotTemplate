// Copyright (c) 2021-2026 Littleton Robotics
// SPDX-License-Identifier: BSD-3-Clause

package first.robot;

import com.ctre.phoenix6.SignalLogger;
import com.revrobotics.util.StatusLogger;
import first.robot.bench.Bench;
import java.io.IOException;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.time.LocalDateTime;
import java.time.format.DateTimeFormatter;
import java.util.Properties;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.power.PowerDistribution;
import org.wpilib.hardware.power.PowerDistribution.ModuleType;
import org.wpilib.net.WebServer;
import org.wpilib.system.Filesystem;

public class Robot extends LoggedOpModeRobot {
  /** Staging folder for Phoenix and REV logs while AdvantageKit copies them into its own log. */
  private static final String VENDOR_LOG_DIRECTORY = "/home/systemcore/logs/";

  private final RobotLoop robotLoop;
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
    robotLoop = bench ? Bench.start(this) : new RobotContainer(this);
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
    robotLoop.periodic();
    diagnostics.recordPhase("InputsAndCoordination");
    scheduler.run();
    diagnostics.recordPhase("Commands");
    robotLoop.periodicAfterScheduler();
    diagnostics.recordPhase("Outputs");
    diagnostics.periodic(scheduler);
  }
}
