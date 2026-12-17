# Choose a simulation that answers the question

Keep decisions in the production subsystem. Substitute hardware or external observations and exercise the same control path. Pick the least complex model that can expose the suspected failure.

| Question | Starting point in this template | Useful evidence |
| --- | --- | --- |
| Can an invalid sensor permit motion? | Fake IO with connectivity, value and timestamp under test control | Applied output and operator fault |
| Can a dependent action start too early? | Rate-limited position with separate goal and measurement, as in the pivot test | No release until the newly requested position is reached |
| Does detection survive a missed pickup? | `ExampleRollersIOSim.setPieceInRollers` and simulated time | Startup current, sustained stall and clearing on eject |
| Does a motion profile track? | `MechanismIOSim` with an applicable characterized profile, or a WPILib plant for the physical effect in question | Reference, response, saturation and error over time |
| Can an auto finish or abort? | `AutoRoutinesSimTest` and fake mechanism prerequisites | Both alliances, path termination, time budget and final outputs |

Use the project's HAL and simulated clock setup. Advance time deterministically using the actual loop period. In a full-loop test, read and log inputs, process requests and scheduling, enforce interlocks, write outputs and advance the plant exactly once. Bound the run independently of the production timeout. Reset simulated state between cases.

Start with nominal behavior and vary one relevant input. Try a frozen position during travel, sensor disconnect at zero, delayed piece, conflicting requests, or disable during motion. Check the first affected output, persistent stop or hold, fault visibility and subsequent recovery. For 1466, check held roller controls require a fresh press and a retained position goal resumes only with a valid reference and interlocks. Use [headless scenarios](../../../../docs/tooling.md#headless-scenarios) for existing coverage. Add a focused regression only when it earns its maintenance cost.

For visualization, compare measured and requested positions or poses on the same units and frame in AdvantageScope. Label estimated geometry. Compare a model with separate physical trials under similar settings. Vary uncertain load, voltage or delay to see which conclusions depend on them. Report which effects are absent.

For deterministic replay, preserve the source log and follow the [project replay instructions](../../../../README.md#build-simulate-and-replay). Check the code revision, operating profile, transition causes and effective tuning changes. Use [replay comparison](../../../../docs/tooling.md#analyze-a-run) on the generated log, first with unchanged code. Investigate the earliest divergence. A matching selected output only verifies that decision on recorded inputs.
