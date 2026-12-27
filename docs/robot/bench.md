# Bench mode: one mechanism, tuned live

Bench mode boots a single elevator, pivot, or roller and nothing else. No drivetrain, gyro, camera, vision, or auto code is constructed. Every test setting, limit, and gain is edited from the **Bench** and **Bench Gains** tabs in Elastic and applies without a redeploy.

Student guide with interactive simulators: <https://frc1466.github.io/2027RobotTemplate/>. Its source is in [`site`](../../site); run `site/publish.sh` to publish changes. The simulators use a JavaScript copy of the bench logic in `site/.vitepress/theme/bench.js`, so update it when bench behavior changes.

## Where it lives

| What | Where |
| --- | --- |
| Selection and real profile | [`bench/Bench.java`](../../src/main/java/first/robot/bench/Bench.java): `AXIS` and `REAL_PROFILE` |
| Bench logic, dashboard inputs, characterization | [`first.robot.bench`](../../src/main/java/first/robot/bench) |
| Motor IO shared with robot subsystems | [`first.robot.subsystems.mechanism`](../../src/main/java/first/robot/subsystems/mechanism): `MechanismProfile`, `MechanismIO`, `MechanismIOTalonFX`, `MechanismIOSpark`, `MechanismIOSim` |
| Hooks into the robot | `Robot.java` (`benchRobot` runs instead of the full robot when it is not null) and `Constants.CheckDeploy` (one line) |
| Dashboard | Bench and Bench Gains tabs in [elastic-layout.json](../../src/main/deploy/elastic-layout.json), topics under `/Tunables/Bench/` |
| Tests | [`src/test/java/first/robot/bench`](../../src/test/java/first/robot/bench) |

**Remove bench mode:** delete `first.robot.bench` and its tests, the `Bench` and `benchRobot` lines in `Robot.java` (keep `Drive.create()`) and `Constants.CheckDeploy`, and the Bench tab. The `subsystems/mechanism` package stays because the example subsystems use it.

**Add it back:** restore the package, then make `Robot` set `benchRobot` to `Bench.start(this)` when `Bench.selected()`, skip `Drive.create()`, and run `benchRobot` in `robotPeriodic`, and have `CheckDeploy` return early when `Bench.checkDeploy()` is true.

## Select a mechanism

- **Simulation, no code edit:** run **Terminal → Run Task → Sim: bench one mechanism** and pick the axis, or run `.\tools\sim\watch.ps1 -Gui -Bench PIVOT`. This sets `FRC_BENCH` for the simulator only.
- **Robot or simulation, in code:** set `Bench.AXIS` to `ELEVATOR`, `PIVOT`, or `ROLLER`. Null boots the full robot. `AXIS` wins over `FRC_BENCH`.

On real hardware also set `Bench.REAL_PROFILE`. In simulation it is optional. Without it, a built-in model is used. With it (same axis), the simulator uses the profile's `kS`, `kV`, `kA`, and `kG` as the plant, so a characterized profile simulates the real mechanism. Run `gradlew.bat checkConstantsDeploy` to check the profile before deploying.

## Write the profile

```java
// Two Krakens on a 60:1 pivot, follower opposed, resting on a hard stop at -1.2 rad.
new MechanismProfile(
    Axis.PIVOT,
    new MechanismProfile.Wiring(Controller.TALON_FX, "canivore", 20, false, 21, true, 60, 2 * Math.PI),
    new MechanismProfile.Limits(-1.2, 1.4, 3, 6, 6, 40, 6), // travel, speed, accel, V, A, s
    -1.2,  // reference: the known position (here, the hard stop)
    0.05,  // stopping margin before each travel limit
    true,  // neutral is safe
    null,  // starting gains; null starts at zero and you tune live
    new MechanismProfile.Homing(-1.0)); // optional: volts toward the reference stop

// One NEO on a 3:1 roller on SystemCore port 0. No homing for a roller.
new MechanismProfile(
    Axis.ROLLER,
    new MechanismProfile.Wiring(Controller.SPARK_MAX, "CAN_S0", 30, false, -1, false, 3, 1.0),
    new MechanismProfile.Limits(0, 0, 25, 60, 6, 40, 6), 0, 0, true, null);
```

| Controller | Motors | Bus value | IDs |
| --- | --- | --- | --- |
| `TALON_FX` | Kraken X60/X44, Falcon 500 | Phoenix bus name, such as `"canivore"` | 0–62 |
| `SPARK_MAX` | NEO, NEO 550 | SystemCore port, `"CAN_S0"` to `"CAN_S4"` | 1–62 |
| `SPARK_FLEX` | NEO Vortex | SystemCore port, `"CAN_S0"` to `"CAN_S4"` | 1–62 |

Units are meters for an elevator, radians for a pivot (zero is horizontal), and rotations for a roller. `unitsPerMechanismRotation` is travel in meters per output revolution for an elevator, `2 * Math.PI` for a pivot, and `1.0` for a roller. The limits are the verified envelope. The dashboard can tighten them but never widen them. Secure a gravity-loaded mechanism before testing, and confirm it can stop safely at neutral.

The Talon path uses Motion Magic. The SPARK path does not use MAXMotion. A WPILib `TrapezoidProfile` runs on the robot controller each loop, starting from the measured state. The SPARK's PID tracks it with `kS + kV·v + kA·a + kG` added as a voltage feedforward. Profiled moves cruise at 90% of the speed limit, so normal overshoot doesn't trip the speed stop. REVLib 2027 doesn't scale encoders, so `MechanismIOSpark` applies the gearing and converts feedback gains to the SPARK's units. That conversion has unit tests but hasn't been checked on a real SPARK yet, so start with small gains and short moves.

## The Bench tab

| Control | When it applies |
| --- | --- |
| **Test** (Jog, Step, Ramp, Setpoint), **Test volts**, **Ramp rate**, **Setpoint** | Read when you press the left bumper. A setpoint target also follows edits while the bumper is held. |
| **kP … kG** | As soon as they change, even during a run. |
| **Lower travel … Seconds** | While disabled. Edits made while enabled wait until you disable. **Effective limits** shows what is in force. |
| **Set reference here** | While disabled. Declares that the mechanism is at the profile reference right now. |
| **Set lower stop**, **Set upper stop** | While disabled. Declares that the mechanism is at that end of the profile travel. After one end is set, setting the other compares the measured travel with the profile. More than 2% off clears the reference and suggests a gear ratio. |
| **Auto home** | Arms homing for the next bumper hold. Press again to cancel. |
| **Use fitted gains** | Copies **Candidate PIDF** into the gain fields, which then apply like a manual edit. |
| **Clear runs** | Discards collected characterization runs. |

**Next run** says what the next bumper hold will do, or why it's blocked. **Settings status** reports the last accepted or rejected edit. Every dashboard value is a WPILib tunable that AdvantageKit logs, so a log replays exactly what was set. To replay a bench log, select the same axis with `FRC_BENCH` or `Bench.AXIS`; otherwise the full robot boots and the bench inputs are ignored.

## Run

1. Enable **Utility**, release the left bumper on gamepad 0, then press and hold it. Release to stop. Each run needs a fresh press.
2. Establish the position (elevator and pivot). Either hold the mechanism at the reference and press **Set reference here** while disabled (or use the stop buttons at a hard stop), or press **Auto home** and hold the bumper. Homing drives at the profile's homing voltage, ignoring travel stops because the position is unknown. When the mechanism has been still for 0.25 s, it sets the reference. The current, speed, and duration limits still apply. The reference must be the hard stop that homing drives into. Use a homing voltage that clearly moves the free mechanism, because a mechanism held by friction looks the same as one at the stop. Check **Position set** and compare the reported position with the fixture. Positive voltage should move the position positive.
3. Run tests. Jog holds a voltage, Step applies one at once, Ramp climbs at the ramp rate up to the test volts, and Setpoint makes a profiled move (needs kP or kV). Travel margin, speed, duration, and current limits stop a run.

## Characterize and tune

Collect a forward and reverse **Ramp** and a forward and reverse **Step** under the same limits. Negative volts give the reverse runs. Reposition between runs as needed. Travel-margin, speed, and duration stops still give usable data. A deadman release, disable, or fault invalidates that run. Changing limits clears earlier runs.

Disable after the fourth run. **Fit quality** shows usable samples and residuals, or why the fit was rejected. **Candidate PIDF** gives `kS`, `kV`, `kA`, and `kG` in mechanism units, plus starter `kP` and `kD`. Press **Use fitted gains**, then run small supervised **Setpoint** moves and adjust the gains live while watching `Bench/Mechanism/Setpoint` against `Bench/Mechanism/Position` in AdvantageScope.

Gains changed on the dashboard last until restart. To keep them, copy **Current gains as Java** into the profile's `gains`. On a Talon, **Talon Slot0** shows the same gains in Phoenix units. Once the profile has characterized feedforward, simulation uses it as the plant. That includes `Bench.REAL_PROFILE` in a sim bench run and any subsystem built with `new MechanismIOSim(profile)`.
