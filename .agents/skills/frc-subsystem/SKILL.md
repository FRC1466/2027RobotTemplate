---
name: frc-subsystem
description: "Build or finalize a production FRC mechanism, implement AdvantageKit real/sim/replay IO, or promote a bench prototype into the full robot. Use frc-prototype for a disposable experiment."
---

# Build a subsystem for the full robot

Read the [current robot context](../../../docs/robot/context.md), [team standards](../../../docs/robot/programming-standards.md), and the closest working mechanism and its callers. Trace one requested action from operator or auto through the robot loop to hardware and back to measured completion. Implement the requested scope. An IO-only edit need not introduce bindings or change shared APIs.

## From bench to robot

- Establish the installed revision, available sensors, units, signs, zero, gearing, limits and connections. Preserve applicable measured settings with their source. Check which assumptions changed before reusing characterization or gains. Use `frc-change` for consequential changes.
- Carry useful behavior out of the bench into the subsystem. Separate manual controls from automatic operation. Remove superseded overrides and duplicate constants within scope. Keep the shared bench available. Check the intended startup profile and tuning defaults.
- For a new axis, inspect `subsystems/mechanism` before adding adapters. Reuse `MechanismProfile` and `MechanismIO` where they fit. Add mechanism-specific IO for additional observations or commands when needed. Verify device configuration results, current limits, follower direction, calibration and neutral behavior. Leave unconfirmed real motion unavailable while completing independent logic and simulation.

## Follow a loop through this template

1. Wire the selected real, sim and replay implementations in `Robot`, which owns the subsystems (there is no `RobotContainer`). Register each `FullSubsystem` once. Replay must work without creating devices. A zero from absent IO cannot establish readiness.
2. In `periodic()`, update inputs and call `Logger.processInputs()` before decisions. Account for which output produced this sample. Use mechanism units across IO, convert once, and log external choices including tuning changes. Model only the physics needed for the question using the [simulation guide](../frc-verify/references/simulation.md).
3. Route driver and auto requests through the current ownership boundary. Decide whether the goal persists or clears on owner change. Trace release, interruption, sensor loss, disable and re-enable. Check measured readiness for the **requested** goal, including valid reference and connectivity. A previous goal can still be reported ready during a new request.
4. Apply normal outputs in `periodicAfterScheduler()` after `Choreographer` interlocks. Define stop or hold and a visible reason on rejection, timeout or failed prerequisite. Avoid a second writer from dashboard or manual code. Log goal, reference, applied command, measured response and important transition reasons. Update visualization where useful.

Use `frc-verify` on the behavior and a consequential failure. Report the controls, settings carried over, evidence for sim and replay separately, and the shortest remaining operator checks. Distinguish code ready for bring-up from behavior observed on hardware.
