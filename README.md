# Team 1466 TalonFX swerve

Java 25 project for SystemCore with WPILib 2027.1-1.0 Beta, Commands v3, AdvantageKit 27.0.0 Beta 1, Phoenix 6 27.0.0 Beta 1, and REVLib 2027.0.0 Beta 1. The drivetrain is adapted from the [AdvantageKit 2026 TalonFX swerve template](https://github.com/Mechanical-Advantage/AdvantageKit/releases/tag/v26.0.2) using the [2027 AdvantageKit skeleton](https://github.com/Mechanical-Advantage/AdvantageKit/releases/tag/v27.0.0-beta-1).

For a new robot or game, start with the [robot kickoff checklist](docs/robot/context.md#starting-a-new-robot).

## Build, simulate, and replay

- Open this folder in WPILib VS Code with Java 25 selected. Run `.\gradlew.bat build` on Windows or `./gradlew build` on macOS or Linux.
- Use `spotlessApply` to format Java. The build checks formatting and runs `validateAutos`, which uses BLine to validate every Java-defined and drawn path.
- Run WPILib's **Simulate Robot Code** and select the GUI extension for interactive teleop. Desktop simulation uses Gradle's `run` task, publishes to NetworkTables, and writes compressed `.wpilogxz` files to `logs/`.
- On Windows, use **Terminal → Run Task → Sim: run and restart on save** for iteration. Pick the GUI variant for simulated Driver Station controls, or run `.\tools\sim\watch.ps1 -Gui`. It rebuilds after saves under `src/main`, `vendordeps`, or `build.gradle` and keeps the previous simulator running if compilation fails. Press `r` to restart or `q` to quit.
- On macOS or Linux, the same tasks run `./tools/sim/watch.sh` (add `--gui`, `--bench PIVOT`, or `--driver-station`). It needs Java 25 and finds an installed one by itself.
- To replay a log, set `AKIT_LOG_PATH` to the absolute `.wpilog` or `.wpilogxz` path and run `.\gradlew.bat run` or `./gradlew run`. Leave HAL simulation extensions disabled. AdvantageKit writes the replay outputs, uncompressed for speed, to a sibling `.wpilog` with the `_sim` suffix. Clear the variable to resume ordinary simulation.
- The AdvantageScope metadata tab shows the packaged build date, Git commit, branch, and working-tree status. Copies outside a Git checkout report Git details as unknown.

## OpModes

Everything the robot does while enabled is an OpMode you pick in the Driver Station. Nothing is chosen in Elastic.

| Driver Station mode | OpMode | Code |
| --- | --- | --- |
| Teleop | Teleop | [TeleopOpMode](src/main/java/first/robot/opmode/TeleopOpMode.java) |
| Autonomous | One per routine, plus one per drawn path | [Autos](src/main/java/first/robot/auto/Autos.java) |
| Utility | Drive Calibration | [DriveCalibrationOpMode](src/main/java/first/robot/opmode/DriveCalibrationOpMode.java) |

`Robot` owns the subsystems as public fields, and each OpMode takes the `Robot` in its constructor. To add a teleop or utility OpMode, extend `CommandOpMode` and put `@Teleop` or `@Utility` on the class. It is listed automatically. Auto routines are listed from `Autos` and the drawn paths. A real robot lists none until `ENABLE_REAL_DRIVE` is on, and bench mode lists only its own Utility OpMode.

Each OpMode is one Commands v3 command that starts on enable and is cancelled on disable. Add teleop buttons inside `TeleopOpMode.command()`:

```java
drive.setDefaultCommand(controls.driveWithSticks());
controls.xLockButton().whileTrue(drive.xLock());
```

Keep bindings inside that command, not in a constructor. Commands v3 keeps an OpMode's bindings until a different OpMode is selected, so constructor bindings would double up after each disable and re-enable. Read new buttons through `DriveControls`, which logs them and ignores a button held while enabling until it is pressed again.

In teleop, gamepad 0 uses the left stick for field-relative translation, right stick X for rotation, the west face button (Xbox X) for X-lock while held, and Back to make the current heading the driver's forward direction. The estimated field pose keeps its AprilTag reference.

## Swerve characterization

Select the **Drive Calibration** Utility OpMode on the Driver Station and enable with both bumpers released. Use gamepad 0.

| Hold | Test | Result |
| --- | --- | --- |
| Left bumper | On carpet, the drive aligns the modules and turns in place for one measured revolution. Requires a connected Pigeon 2 and verified module locations and gearing. | Individual and mean effective wheel radius in meters. |
| Right bumper | With a clear straight lane ahead, the drive aligns forward and ramps up to 2.5 V at 0.4 V/s. Requires every drive module to use voltage control. | Individual and mean drive `kS` in volts and `kV` in volts per wheel rotation per second. |

Release the bumper to stop. Disable, controller loss, a detected sensor or alignment fault, or reaching the test limit also ends the run. Release both bumpers before starting another run. In AdvantageScope, look under `Drive/Characterization` for status, result validity, and estimates. The individual module inputs under `Drive/Module0` through `Drive/Module3` show measured voltage, speed, and travel. Review repeat runs before updating Tuner constants. Desktop simulation can exercise the feedforward sequence with the simulated motor model. The wheel-radius test requires an independent gyro measurement.

## Robot logs

The robot writes one compressed `.wpilogxz` per boot to `/U/logs` on a **FAT32 USB drive**. AdvantageScope opens it directly. **Log file** on the Readiness tab says whether it is saving, and AdvantageKit raises its own Driver Station alert when it isn't.

- **Vendor logs:** Phoenix `.hoot` and REV status logs are copied into the same file, so there is nothing else to download after a match. They are for diagnosis only and don't replay. In AdvantageScope, right-click the embedded log and choose **Export Original Log** to get the original for Tuner X. [How it works](https://docs.advantagescope.org/more-features/universal-logging)
- **Power distribution:** channel currents are no longer logged automatically. Check the module type, port, and ID in [Robot.java](src/main/java/first/robot/Robot.java), then set `LOG_POWER_DISTRIBUTION` in [Constants.java](src/main/java/first/robot/Constants.java).
- **System health:** CPU, memory, storage, per-bus CAN status, and hardware faults are under `SystemStats`. [Field list](https://docs.advantagekit.org/features/built-in-logging/system-stats)

## Autonomous with BLine

Pick the routine as the autonomous **OpMode** in the Driver Station (or the simulation GUI) before enabling autonomous. The simulation GUI blocks enabling until one is picked. The selection is logged, and replay matches it by routine name, so a renamed routine won't run when you replay an older log. Logs recorded before teleop became an OpMode have no teleop selection to replay. The starter uses [BLine 2027 Beta 3](https://docs.bline.run/getting-started/installation/). With no selection, nothing runs.

In Elastic, use **Download from Robot** to load the [starter layout](src/main/deploy/elastic-layout.json), which the robot or simulator serves on port 5800, or open the file directly. **Readiness** shows the current profile, hardware connection status, battery voltage, selected auto before enable, active alerts, and the latest ownership transition. **Autonomous** has the selected routine, the running routine, status, segment, elapsed time, and robot state. **Teleoperated** has the live field position, match time, battery, state, and alerts. **Bench** runs bench mode: test picker, live readings, stop buttons, and Auto home. **Bench Gains** has the live gains and limits and the characterization results.

Autos come from two places, and both appear in the same OpMode list:

- **Java routines (the normal way).** Define paths as `public static Path name()` methods in [AutoPaths.java](src/main/java/first/robot/auto/AutoPaths.java) and sequence them in [Autos.java](src/main/java/first/robot/auto/Autos.java). A routine can follow several paths, wait, run mechanism commands, wait for a sensor, and stop with a fault when a step fails:

  ```java
  new AutoRoutine("Two Piece", 15, auto -> {
    if (!auto.follow(AutoPaths.toFirstPiece())) return;
    if (!auto.await(intake.collect())) return;
    auto.follow(AutoPaths.backToScore());
  })
  ```

- **Drawn paths (competition-day changes).** Export a path from [BLine Web](https://web-beta.bline-web.pages.dev/) into [autos/paths](src/main/deploy/autos/paths) and deploy. It appears as **Drawn: name** with no code change and a 15 s limit. A Java routine can also use a drawn path with `auto.followDrawn("name")`.

| Routine | Source | Sequence |
| --- | --- | --- |
| Do Nothing | Built in | Hold the drivetrain idle. |
| Drive 1 Meter | Java | Reset to the authored start, drive 1 m forward, and stop. |
| Strafe 1 Meter (Calibration) | Java | Reset to the authored start, strafe 1 m left while holding heading, and stop. |
| Turn 90 Degrees (Calibration) | Java | Reset to the authored start, rotate 90° counterclockwise in place, and stop. |
| Example: Out and Back | Java | Drive 1 m forward, pause 0.5 s, return to the start at 0.5 m/s. |
| Drawn: drive-1m | Drawn | Same motion as Drive 1 Meter, from `drive-1m.json`. |

Write Java paths in WPILib's 2027 field coordinates: meters from the field center, +X toward the blue wall, for the blue alliance. A blue robot facing the other alliance has a heading of 180°. BLine Web still saves blue-corner coordinates, so draw normally; [DrawnPaths](src/main/java/first/robot/auto/DrawnPaths.java) converts them on load. BLine flips the path and its reset pose together for red. The first path a routine follows resets odometry to its authored start, so it must begin with a `Waypoint`. To act before driving, such as scoring a preload, call `auto.startAt(path)` first: it resets odometry to that path's authored start (flipped for red) without moving, and the next `follow` skips its own reset. Later paths start from the measured pose. Every path, Java or drawn, uses the shared speed, acceleration, and endpoint tolerances in [autos/config.json](src/main/deploy/autos/config.json) unless it sets its own `PathConstraints`. A routine stops on completion, a failed step, disable, or its timeout. A failed step or timeout raises the **AutonomousFault** alert and reports the reason in `Auto/Status`. Use the calibration runs to compare measured travel and angle against field marks and review `Auto/FinalPose`, `Auto/Status`, `Auto/Segment`, and `FollowPath/*` in AdvantageScope. Odometry reports the estimated pose. Measure actual travel independently when calibrating.

On red, `AutoContext` flips each path with `FlippingUtil.symmetryType`. BLine's own flip always rotates about the field center, so on a mirrored field (such as 2023) it also requests BLine's width mirror, giving (-x, y, 180° - heading). `FlippingUtil.fieldSizeX` and `fieldSizeY` are zero on purpose, because the origin is the field center.

Path events (`EventTrigger` in Java, `event_trigger` in drawn paths) run actions registered in `Autos.registerEvents()`. BLine only logs a warning for an unregistered name. Event commands keep running after their path ends, so give them their own end condition.

`validateAutos` checks every `AutoPaths` method and every drawn file during the build, and it requires each drawn path to start with a waypoint. `AutoRoutinesSimTest` runs every routine against the simulated swerve, including a red-alliance flip. That shows the steps happen in the right order. It does not show how the real robot drives on carpet. The starter routines and vision use the 2026 welded practice-field layout. Update the layout, alliance symmetry, and authored starts together for a different field.

Set `TUNING_MODE` in [Constants.java](src/main/java/first/robot/Constants.java) during tuning. AdvantageScope can edit the three BLine P gains under `/Tunables/BLine`. AdvantageKit records the edits under `TunableInputs` and reports effective gains under `Auto/Tuning`. BLine drives at translation kP × remaining distance and then limits acceleration, so a path stops without overshoot only if its max velocity is at most 2 × max acceleration / kP. Change these together. A nonzero minimum velocity on a path's last element makes BLine pass through the end instead of stopping. BLine also does not slow for corners, so a sharp corner at speed overshoots; wrap such a path in `PathCorners.limit(...)` to cap the speed into its sharp corners. [AutoPaths.java](src/main/java/first/robot/auto/AutoPaths.java) has the details. Use the same tuning-mode setting when replaying a run.

To turn while translating, place a profiled `RotationTarget` with the starting heading where the turn should begin. Follow it with a non-profiled target for the new heading so BLine requests that heading as soon as it passes the first target. Place the turn where the bumper sweep has clearance. Check the actual heading and field clearance in simulation for the paths you author. [BLine rotation targets](https://docs.bline.run/concepts/key-parameters/)

### View autonomous paths in AdvantageScope

Open 2D Field, select the 2026 welded field, and set Coordinate System to **Center/Red (Systemcore)**. Drag these fields from the live connection or a WPILOG into the Poses list. [AdvantageScope 2D Field](https://docs.advantagescope.org/tab-reference/2d-field/) · [Coordinate systems](https://docs.advantagescope.org/more-features/coordinate-systems/)

| Field | Object type | What it shows |
| --- | --- | --- |
| `Auto/Path` | **Trajectory** | The route through the BLine translation points. |
| `Auto/Waypoints` | **Arrow (Center)** | A marker at each translation point. The arrows indicate path direction. |
| `Odometry/Robot` | **Robot** | Estimated robot position and heading. |

Out and Back publishes both legs when the routine starts. To preview your full route, build the paths once and pass them to `auto.previewRemaining(out, back)` before following those same path objects. If the routine branches, call `previewRemaining` with the new upcoming paths. The display retains the legs already started. Routines that call only `follow` build up the route a leg at a time. The route uses the current alliance's field coordinates and clears when autonomous ends.

Add `FollowPath/pathTranslations` as another Trajectory to see only the most recently started leg. For dots on a separate plot, add `Auto/Path` to the Points tab. [AdvantageScope Points](https://docs.advantagescope.org/tab-reference/points/)

### Preview scoring and intake poses in AdvantageScope

In `Autos.java`, declare each ghost with a waypoint, a display name, and the robot-relative component poses for that mechanism goal. Use the same goal-to-component calculation your robot model already uses, passing in the scoring setpoints so the ghost stays in the scoring pose during and after the shot.

```java
// Import first.robot.auto.WaypointGhost when declaring ghosts outside this package.
// scoreComponents is a Pose3d[] for your SCORE setpoints, in CAD component order.
auto.previewGhosts(toScore, WaypointGhost.end("Score", scoreComponents));
auto.previewRemaining(toPickup, toScore);
// Drive these same path objects and run the usual mechanism commands in between.
```

Use `new WaypointGhost(0, "Score", scoreComponents)` for the first waypoint, such as a preload. Waypoint indices count BLine `Waypoint` elements from zero. Each has an authored position and heading. A ghost name can appear at multiple waypoints with the same component poses. Give each distinct mechanism goal its own name.

1. Load a robot model with articulated components, then run an auto that declares ghosts. The fields first appear when that auto publishes its route.
2. In **3D Field**, add `RealOutputs/Auto/MechanismGoals/Score/RobotPoses` as a **Ghost** and select your robot model.
3. Drag `Score/ComponentPoses` onto the ghost and select **Component**. Repeat for each named goal. [AdvantageScope 3D components](https://docs.advantagescope.org/tab-reference/3d-field/#3d-components)

Ghosts follow the route preview, including alliance flipping and fallback updates. They remain visible for legs already started and clear when autonomous ends. Each ghost is a visualization of the declared setpoints. Mechanism commands still run through the robot's normal control code.

## Practice diagnostics

AdvantageScope shows the active commands under `Commands/Active`, loop phase durations under `LoggedTracer`, Choreographer goals and states, and drivetrain stator current under `Diagnostics/Drive`. The current total sums the logged motor measurements. The Driver Station alert reports low battery voltage after two seconds disabled.

## Adding a mechanism

[subsystems/example](src/main/java/first/robot/subsystems/example) is a starter for a closed-loop position mechanism, shown as a two-motor pivot with simulation IO. Copy and rename it, then replace its placeholder constants. It shows the IO split, an alert per motor for disconnect and overtemperature, a [`GoalTimeout`](src/main/java/first/robot/util/GoalTimeout.java) alert for a goal not reached in time, and setpoint-vs-measured tracking error under `Diagnostics/<Mechanism>/`. When a coordinator checks whether a mechanism reached a newly requested position, compare against that request with `isNear(goal)`, not `atGoal()`. Right after a request, `atGoal()` still checks last loop's goal, so a wait on it would pass instantly. The [package documentation](src/main/java/first/robot/subsystems/example/package-info.java) explains the pattern. Requests reach a mechanism through the [Choreographer](src/main/java/first/robot/subsystems/Choreographer.java), which accepts each request only from the source (`DRIVER` or `AUTO`) that owns the current state, and returns latched requests such as running rollers to stopped whenever the owner changes. Driver controls and routines use the same calls. `ExampleRollers` in the same package detects a game piece from motor current: while intaking, stator current stays above a threshold with roller speed below one, after a spin-up window and a short confirm time; ejecting clears it. It uses only logged inputs, so it replays. Measure the thresholds with real game pieces. `Robot` does not construct the examples.

## Isolated mechanism bring-up

The [mechanism examples](src/main/java/first/robot/subsystems/example) include an elevator, pivot, and roller with simulation and configurable real IO for Talon FX (Kraken) or SPARK MAX/Flex (NEO, NEO 550, Vortex). They are dormant during normal startup. Bench mode boots only one of them: run `.\tools\sim\watch.ps1 -Gui -Bench PIVOT` in simulation, or set `Bench.SETUP` for the robot. Gains, limits, and tests are edited live in Elastic's Bench tab, with buttons to set the hard stops, home, and copy fitted gains in. The gearing, direction, and travel are measured from the two stops. Four characterization runs produce candidate PIDF gains, and the measured gains become the simulator's plant. Bench mode lives in `first.robot.bench` with one hook in `Robot` and one in `Constants.CheckDeploy`, so it is easy to remove. See [bench mode](docs/robot/bench.md).

## CAD models

[tools/cad](tools/cad/README.md) turns STEP exports of the robot assembly, one per mechanism pose, into mechanism geometry and AdvantageScope models. `steptree.py` and `pivot.py` need only Python and report how parts move between poses, such as elevator travel and an arm's pivot point. `step2glb.py` needs `cadquery-ocp` and writes one GLB per group of parts that move together, with the vertex normals AdvantageScope requires.

## Vision

The [AdvantageKit vision template](https://docs.advantagekit.org/getting-started/template-projects/vision-template/) supplies camera IO, logged pose observations, ambiguity and field-boundary filtering, and distance-weighted estimator measurements. Desktop simulation uses one virtual PhotonVision camera driven by wheel-only simulated pose. Real camera entries start empty. Add each Luma P1's PhotonVision camera name and measured robot-to-camera transform in [VisionConstants.java](src/main/java/first/robot/subsystems/vision/VisionConstants.java). Match the coprocessor's PhotonVision build and field layout to the project. Review accepted and rejected samples under `Vision/Summary`.

## Real hardware

The drivetrain uses two Talon FX controllers and a CANcoder per module, plus a Pigeon 2. The checked-in [Tuner constants](src/main/java/first/robot/generated/TunerConstants.java) are upstream examples. Before enabling `ENABLE_REAL_DRIVE` in [Constants.java](src/main/java/first/robot/Constants.java), supply the robot's CAN bus, device IDs, encoder offsets and directions, gearing, module locations, wheel radius, speed, current limits, and gains. Check the Phoenix firmware against the [SystemCore Phoenix documentation](https://github.com/wpilibsuite/SystemcoreTesting/blob/main/CTR-Phoenix.md). With real drive disabled, the robot reports an alert and does not construct Phoenix devices.

Run `checkConstantsDeploy` to check deployment readiness locally. SystemCore deploys require real drive to be enabled and the autonomous paths to pass validation. On a branch whose name starts with `event`, a deploy stages and commits all changes Git finds in this checkout after those checks pass, then packages that commit's metadata. Use an event branch such as `event/week-1`. The commit is local.

The [robot context](docs/robot/context.md) and [FRC toolkit](AGENTS.md) describe project conventions.
