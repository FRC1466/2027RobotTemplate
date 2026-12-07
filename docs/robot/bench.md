# Single-mechanism bench bring-up

The template includes an elevator, pivot, and roller under [subsystems/example](../../src/main/java/first/robot/subsystems/example). Full-robot startup leaves those examples dormant. To use one on the robot, copy or wire that subsystem into the normal container and keep the verified mechanism profile with its constants.

## Select and configure the bench

1. Set `BENCH_AXIS` in [Constants.java](../../src/main/java/first/robot/Constants.java) to `ELEVATOR`, `PIVOT`, or `ROLLER`. Leaving it null boots the full-robot template.
2. In simulation, the selection uses a built-in test model. For real hardware, also supply `REAL_BENCH_PROFILE` as a `BenchProfile` for that axis. Provide the motor controller, the selected CAN bus, leader ID and direction, optional same-bus follower ID and alignment (`-1` means none), motor rotations per mechanism rotation, and mechanism units per mechanism rotation. Use travel in meters per output revolution for an elevator, `2 * Math.PI` for a pivot, and `1.0` for a roller. A bench boot skips every other mechanism, drivetrain, gyro, camera, and auto.

   | Controller | Motors | Bus value | IDs |
   | --- | --- | --- | --- |
   | `TALON_FX` | Kraken X60/X44, Falcon 500 | Phoenix bus name, such as `"canivore"` | 0–62 |
   | `SPARK_MAX` | NEO, NEO 550 | SystemCore port, `"CAN_S0"` to `"CAN_S4"` | 1–62 |
   | `SPARK_FLEX` | NEO Vortex | SystemCore port, `"CAN_S0"` to `"CAN_S4"` | 1–62 |

   ```java
   // Two Krakens on a 60:1 pivot, follower opposed. The 7-argument Wiring still means Talon FX.
   new BenchProfile.Wiring(Controller.TALON_FX, "canivore", 20, false, 21, true, 60, 2 * Math.PI)
   // One NEO on a 3:1 roller on SystemCore port 0.
   new BenchProfile.Wiring(Controller.SPARK_MAX, "CAN_S0", 30, false, -1, false, 3, 1.0)
   ```

   Both adapters expose the same mechanism units, limits, tests, and gains, so the procedure below is the same for either. `BenchIO.hardware(profile)` picks the adapter. The Talon path uses Motion Magic. The SPARK path does not use MAXMotion: a WPILib `TrapezoidProfile` (a ramped velocity for a roller) runs on the robot controller each loop, starting from the measured state, and the SPARK's onboard PID tracks it with `kS + kV·v + kA·a + kG` added as a voltage feedforward. The profiled target is logged as `Bench/Mechanism/Setpoint`. REVLib 2027 no longer scales encoders, so `MechanismIOSpark` applies the gearing in Java and converts the feedback gains to the SPARK's native units (motor rotations, RPM, duty-cycle PID at 12 V compensation, 1 ms loop). SPARK current limits are whole amps (smart current limit). The SPARK gain conversion has unit tests but has not been checked on a real SPARK yet, so start the first setpoint with small gains and travel.
3. Record verified travel, maximum speed and acceleration, voltage, per-motor stator current, and test duration in the profile. For a bounded axis, supply a known reference position and a stopping margin that covers stopping at the maximum allowed speed. Confirm the setup can safely stop at neutral. Secure or support a gravity-loaded mechanism before testing. Set `reviewedGains` to null until you have a checked gain set.
4. Run `gradlew.bat checkConstantsDeploy` to check the selected profile. With the selected mechanism on the bench, use the [Elastic starter layout](../../src/main/deploy/elastic-layout.json) and open **Bench**.

## Run a test

- While disabled, check **Effective limits**. To tighten the envelope, submit a comma-separated replacement in **Edit limits while disabled**. Follow **Limit fields, in order**. Elevator and pivot use lower, upper, speed, acceleration, voltage, current, and duration. Roller starts at speed. Review **Settings status** before enabling. A rejected request leaves the last accepted settings in effect. Session limits reset on restart.
- For an elevator or pivot, secure the mechanism at the known profile reference and submit `REF 1` while disabled. Use a new number for each confirmation. Verify **Position reference valid** and compare the reported position with the fixture. Pivot zero is horizontal. Positive voltage should move the reported position positive. If the sign, gearing, or stopping behavior is wrong, stop and fix the profile before characterizing.
- Submit a test while disabled. Use `JOG 1` for a held 1 V jog, `RAMP 3 2` for a ramp at 2 V/s capped at 3 V, `STEP -2` for a constant −2 V step, or `SETPOINT 0.25` for one profiled target. Choose voltages and travel for your fixture. Setpoint values are meters for elevator, radians for pivot, and rotations per second for roller. Setpoint mode requires reviewed gains in code. The acceleration limit sets the closed-loop motion profile. Open-loop ramp and step tests measure acceleration instead of controlling it.
- Enable **Utility**, release the left bumper on gamepad 0, then press and hold it to run the selected test. Release to stop. Disable before changing the test. Confirm the accepted request and status before each run, especially after an edit was rejected while enabled. Inspect the stop reason if a run ends early.

## Generate starter gains

Collect a forward and reverse ramp and a forward and reverse step under the same session limits. Reposition between passes while disabled or with a supervised bounded jog. Leave enough travel or speed headroom to capture the transient. Travel-margin, speed, and duration stops can produce usable data. Deadman release, disable, or a fault during a pass invalidates that pass. Submit `CLEAR RUNS` in **Reference request** while disabled to start a new set. Changing the session limits also clears earlier passes.

Disable after the fourth pass. **Fit quality** shows usable samples and residuals or why a fit was rejected. **Candidate PIDF** gives the estimated `kS`, `kV`, `kA`, and applicable `kG` in mechanism units, with model-derived starter `kP` and `kD` and `kI = 0`. For roller velocity, the feedback target time constant is the smaller of 0.20 s and 75% of the fitted open-loop time constant. **Talon voltage slot** shows the corresponding Phoenix mechanism-rotation values for a Talon FX profile. Copy the mechanism-unit gains into `BenchProfile.Gains` in this order: `kP, kI, kD, kS, kV, kA, kG`. Both the Talon FX and SPARK adapters convert those gains when applying the profile. Inspect the measured traces in AdvantageScope under `Bench/Mechanism`, and validate a reviewed candidate with a small supervised setpoint before using it on the robot.
