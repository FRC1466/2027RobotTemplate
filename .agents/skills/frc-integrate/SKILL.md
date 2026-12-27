---
name: frc-integrate
description: "Assess FRC competition and deployment readiness, combine branches, resolve merge conflicts and prepare PR handoffs. Check behavioral compatibility beyond textual conflicts and coordinate dependent work."
---

# Integrate concurrent robot work

For a readiness question alone, use the readiness section below. For standalone code review, use `frc-review`.

Identify the source branches, intended target, owners, shared interfaces, and dependency order. Inspect published task/PR context through available authorized access. Do not assume that local remote-tracking refs are current or that private chats/uncommitted work are visible.

For Team 1466, follow the [manual merge and handoff preference](../../../docs/robot/programming-standards.md#faults-diagnosis-and-review). Prepare or open the PR when authorized and leave the final merge to the designated maintainer.

Use `tools/frc/frc.py workspace --base <target>` and `overlap --base <target> --other <branch>` for read-only inspection. The overlap helper compares committed changes since each branch's merge base and includes this checkout's dirty paths; it reports file overlap, not semantic compatibility or a mergeability guarantee. Fetch only when appropriate/authorized, and report inspected commits.

If no existing Python 3.10+ interpreter is available for the helpers, perform equivalent read-only Git inspection with available tools and report any gaps. Do not require runtime installation or a user-opened terminal for integration work.

For a review request, review without changing or merging code unless authorized. For local integration work, use an isolated integration checkout to combine dependencies and run checks before modifying a shared branch. Preserve unrelated work and never force-push shared history or choose conflict sides blindly. A locally tested merge candidate is not authorization to merge a PR.

Inspect combined behavior even with no text conflicts:

- Units/frame, coordinate transforms, source of truth, and renamed APIs.
- Output ownership, command requirements/state arbitration, loop ordering, cancellation and disable behavior.
- Meaning of readiness/completion, timeout/fault propagation, and autonomous event timing.
- Hardware profiles, CAN/sensor identities, dependencies/library versions, settings and deployment targets.
- Log paths, experiment provenance, and tests that must change together.

Resolve mechanical conflicts from intent and current contracts. Escalate genuine incompatible design choices with concrete alternatives and consequences while continuing independent integration checks. Update affected contracts and identify dependent branches that need changes; messaging others still requires authorization.

Use `frc-verify` on the actual combined revision. Summarize the problem and resulting behavior for a reviewer who has not read the chat, with dependencies, verification and outstanding physical tests. Use the existing PR template. Humans review merge/deployment decisions according to project policy and user authorization.

Shared coordination is GitHub, not a branch-local lock file. Check branch protection/required CI through actual settings when asked to configure enforcement; instructions and templates alone do not enforce it.

## Competition and deployment readiness

Identify the intended robot, revision, operating profile and match or practice objective. Compare the candidate, including local edits, with the last physically tested revision if known. Check whether a rollback still fits the installed hardware.

- Inspect `Bench.SETUP`, `Constants.ENABLE_REAL_DRIVE`, tuning mode, temporary overrides, selected devices, CAN buses and calibration. Use `frc.py hardware` when an inventory exists. Reconcile it with code and wiring. A bench check can pass while skipping the full robot checks.
- Confirm the selected autonomous routine, planner assets, actual field and alliance transforms, camera setup, controls, logging and unresolved faults. In this starter, check for practice-field defaults and unconfigured hardware before claiming competition readiness.
- Inspect existing build evidence and the Gradle hooks. Use `frc-verify` as appropriate and run `gradlew.bat checkConstantsDeploy` on Windows or `./gradlew checkConstantsDeploy` on Unix for the local profile and path checks. Keep deployment tasks out of this check. Never enable hardware or change a gate to make it pass.

Lead with blockers, then verified evidence, outstanding operator checks and a viable fallback if known. Distinguish readiness to deploy for testing from match readiness. A readiness request authorizes neither a deploy nor a merge.
