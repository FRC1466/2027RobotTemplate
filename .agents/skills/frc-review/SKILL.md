---
name: frc-review
description: "Review FRC code for concrete defects in a file, subsystem, uncommitted work, diff or pull request. Works without a base branch or PR. Use frc-integrate for branch compatibility or deploy readiness."
---

# Review robot behavior

Default to a read-only review. Leave edits, commits, PR comments, merges and deployment to explicit requests. Review the named scope in place. For a diff, establish the actual base and inspect affected callers, configuration and tests. Attribute new defects to the change and separate pre-existing risks. Use `frc-integrate` if multiple branches must work together.

Read the [robot context](../../../docs/robot/context.md) and [team standards](../../../docs/robot/programming-standards.md). Start with the consequence for the driver or mechanism. Trace a realistic input sequence through each relevant phase before claiming a defect.

- **Motion and ownership.** Check signs, gearing applied twice, units, zero, limits, follower behavior and conflicting device assignments. Follow manual, auto and characterization paths through interlocks to the final output. Try cancellation, a button held through disable, and a change of owner.
- **Completion and failure.** Distinguish an accepted command from motion and measured success. Check stale readiness on a goal change, disconnected inputs at zero, unreachable targets, timeouts, blocked transitions and commands left active after failure.
- **AdvantageKit and simulation.** Look for decisions before `processInputs`, direct hardware reads, unrecorded dashboard edits, wall-clock dependencies, hardware construction in replay, and simulators that report success without exercising production logic. Check whether evidence covers the failure.
- **Loop cost and clarity.** Identify blocking calls, repeated device configuration or unnecessary work with a plausible impact. Flag duplicate sources of truth or abstractions that obscure control flow when they create a concrete maintenance risk. Skip stylistic churn.

Lead with findings ordered by impact. Give each a severity, file and line, trigger, consequence, and smallest useful correction or reproducer. Reserve critical for credible unexpected motion or damage, high for likely functional failures, medium for material reliability gaps and low for smaller actionable risks. Separate open hardware questions from demonstrated defects. If none are found, say so and name the important untested paths. State which checks actually ran. If fixes were requested, verify them with `frc-verify`.
