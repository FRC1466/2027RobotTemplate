# Bench mode: one mechanism, tuned live

Bench mode boots a single elevator, pivot, or roller and nothing else. No drivetrain, gyro, camera, vision, or auto code is constructed. Every test setting, limit, and gain is edited from the **Bench** and **Bench Gains** tabs in Elastic and applies without a redeploy.

Student guide with interactive simulators: <https://frc1466.github.io/2027RobotTemplate/>. Its source is in [`site`](../../site); run `site/publish.sh` to publish changes. The simulators use a JavaScript copy of the bench logic in `site/.vitepress/theme/bench.js`, so update it when bench behavior changes.

## Where it lives

| What | Where |
| --- | --- |
| The mechanism on the bench | [`bench/Bench.java`](../../src/main/java/first/robot/bench/Bench.java): `SETUP`, one line built with [`BenchSetup`](../../src/main/java/first/robot/bench/BenchSetup.java) |
| Bench logic, dashboard inputs, characterization | [`first.robot.bench`](../../src/main/java/first/robot/bench) |
| Motor IO shared with robot subsystems | [`first.robot.subsystems.mechanism`](../../src/main/java/first/robot/subsystems/mechanism): `MechanismProfile`, `MechanismIO`, `MechanismIOTalonFX`, `MechanismIOSpark`, `MechanismIOSim` |
| Hooks into the robot | `Robot.java` (`benchRobot` runs instead of the full robot when it is not null) and `Constants.CheckDeploy` (one line) |
| Dashboard | Bench and Bench Gains tabs in [elastic-layout.json](../../src/main/deploy/elastic-layout.json), topics under `/Tunables/Bench/` |
| Tests | [`src/test/java/first/robot/bench`](../../src/test/java/first/robot/bench) |

**Remove bench mode:** delete `first.robot.bench` and its tests, the `Bench` and `benchRobot` lines in `Robot.java` (keep `Drive.create()`) and `Constants.CheckDeploy`, and the Bench tab. The `subsystems/mechanism` package stays because the example subsystems use it.

**Add it back:** restore the package, then make `Robot` set `benchRobot` to `Bench.start(this)` when `Bench.selected()`, skip `Drive.create()`, and run `benchRobot` in `robotPeriodic`, and have `CheckDeploy` return early when `Bench.checkDeploy()` is true.

## Select a mechanism

- **Simulation, no code edit:** run **Terminal → Run Task → Sim: bench one mechanism** and pick the axis, or run `.\tools\sim\watch.ps1 -Gui -Bench PIVOT`. This sets `FRC_BENCH` for the simulator only.
- **Robot or simulation, in code:** set `Bench.SETUP`. Null boots the full robot. `SETUP` wins over `FRC_BENCH`.

```java
public static final BenchSetup SETUP = pivot(kraken(20));
```

`elevator`, `pivot`, or `roller` takes `kraken(id)`, `neo(id)`, or `vortex(id)`. Optional extras are `.follower(id)`, `.followerOpposed(id)`, `.bus(name)`, and, for a roller, `.inverted()` and `.gearRatio(ratio)`. The default bus is `CAN_S0`. No gearing, travel, limits, or gains are needed. `gradlew.bat checkConstantsDeploy` checks the line before deploying.

`BenchSetup` builds the `MechanismProfile` that the motor IO uses. Production subsystems still write their own verified profile.

## Measure the mechanism

An elevator or pivot starts with unknown travel. Type the two stop positions in Elastic (meters, or degrees above horizontal for a pivot), then press **Set lower stop** and **Set upper stop** with the mechanism on each one, in either order, while disabled. The motor turns between the presses and the typed positions give the gearing and direction. `MechanismBench` then rebuilds the profile, converts the session speed, acceleration, and gains to the new units, turns on soft limits, and sets the position.

Before that, only Jog runs. There are no soft limits or travel stops, and a run ends when the mechanism has been still for 0.25 s. Voltage, current, speed, and time limits apply. Afterward, one stop sets the position. Pressing the other one too compares the travel: within 2% keeps the saved number, and anything else replaces it. A motor reset clears the position but keeps the measured travel.

The **Setup line** output is the current line as Java, with `.travel(lower, upper, motorTurns)` and `.gains(...)`. Negative turns mean the motor is mounted backward. Paste it into `Bench.SETUP` to keep it.

Starting limits are 4 V, 40 A, 6 s, and a speed the motor reaches at a little under 3 V (about 4 V for a roller). The dashboard can change them up to 12 V, 120 A, 60 s. The controller holds the current limit, and the bench stops a run if measured current goes 50% over it. Secure a gravity-loaded mechanism before testing, and confirm it can stop safely at neutral.

In simulation, the mechanism has gearing and a direction the robot isn't told: an elevator with 1.5 m of travel in 12.5 turns, a pivot from -69 to 80 degrees in 21.7 turns with a backward motor, and an 8:1 roller. When `SETUP` has both travel and gains, the simulator uses those as the plant instead.

The Talon path uses Motion Magic. The SPARK path does not use MAXMotion. A WPILib `TrapezoidProfile` runs on the robot controller each loop, starting from the measured state. The SPARK's PID tracks it with `kS + kV·v + kA·a + kG` added as a voltage feedforward. Profiled moves cruise at 90% of the speed limit, so normal overshoot doesn't trip the speed stop. REVLib 2027 doesn't scale encoders, so `MechanismIOSpark` applies the gearing and converts feedback gains to the SPARK's units. That conversion has unit tests but hasn't been checked on a real SPARK yet. The stop measurement hasn't been run on real hardware with either controller.

## The Bench tab

| Control | When it applies |
| --- | --- |
| **Test** (Jog, Step, Ramp, Setpoint), **Test volts**, **Ramp rate**, **Setpoint** | Read when you press the left bumper. A setpoint target also follows edits while the bumper is held. |
| **kP … kG** | As soon as they change, even during a run. |
| **Lower travel … Seconds** | While disabled. Edits made while enabled wait until you disable. **Effective limits** shows what is in force. |
| **Lower stop**, **Upper stop** | Read when a stop button is pressed. |
| **Set lower stop**, **Set upper stop** | While disabled. Declares that the mechanism is on that stop. See [Measure the mechanism](#measure-the-mechanism). |
| **Auto home** | Arms a move down to the lower stop, at the size of **Test volts**, for the next bumper hold. Needs measured travel. Press again to cancel. |
| **Use fitted gains** | Copies **Candidate PIDF** into the gain fields, which then apply like a manual edit. |
| **Clear runs** | Discards collected characterization runs. |

**Next run** says what the next bumper hold will do, or why it's blocked. **Settings status** reports the last accepted or rejected edit. Every dashboard value is a WPILib tunable that AdvantageKit logs, so a log replays exactly what was set. To replay a bench log, select the same axis with `FRC_BENCH` or `Bench.SETUP`; otherwise the full robot boots and the bench inputs are ignored.

## Run

1. Enable **Utility**, release the left bumper on gamepad 0, then press and hold it. Release to stop. Each run needs a fresh press.
2. Set the position (elevator and pivot). Set both stops the first time. After that, set one stop, or press **Auto home** and hold the bumper. Homing ignores travel stops because the position is unknown. When the mechanism has been still for 0.25 s, it sets the position to the lower stop. The current, speed, and duration limits still apply. Use a voltage that clearly moves the free mechanism, because a mechanism held by friction looks the same as one at the stop. Check **Position set** and compare the reported position with a tape measure or level.
3. Run tests. Jog holds a voltage, Step applies one at once, Ramp climbs at the ramp rate up to the test volts, and Setpoint makes a profiled move (needs kP or kV). Travel margin, speed, duration, and current limits stop a run.

## Characterize and tune

Collect a forward and reverse **Ramp** and a forward and reverse **Step** under the same limits. Negative volts give the reverse runs. Reposition between runs as needed. Travel-margin, speed, and duration stops still give usable data. A deadman release, disable, or fault invalidates that run. Changing limits clears earlier runs.

Disable after the fourth run. **Fit quality** shows usable samples and residuals, or why the fit was rejected. **Candidate PIDF** gives `kS`, `kV`, `kA`, and `kG` in mechanism units, plus starter `kP` and `kD`. Press **Use fitted gains**, then run small supervised **Setpoint** moves and adjust the gains live while watching `Bench/Mechanism/Setpoint` against `Bench/Mechanism/Position` in AdvantageScope.

Gains changed on the dashboard last until restart. To keep them, paste the **Setup line** into `Bench.SETUP`. On a Talon, **Talon Slot0** shows the same gains in Phoenix units. Once `SETUP` has travel and gains, simulation uses them as the plant. So does any subsystem built with `new MechanismIOSim(profile)` whose profile has characterized feedforward. `Bench/GainsJava` logs the gains as a `MechanismProfile.Gains` for a production profile.
