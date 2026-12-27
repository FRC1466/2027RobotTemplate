# Characterize and tune

Do four runs and the robot works out the gains for you. Try it on this simulated pivot. An elevator or roller works the same way.

<BenchDemo script="tune" />

## 1. Collect four runs

[Set the position](./position) first on an elevator or pivot, and set your limits before you start, because changing a limit erases the runs.

| Run | Test | Volts |
| --- | --- | --- |
| 1 | Ramp | Positive |
| 2 | Ramp | Negative |
| 3 | Step | Positive |
| 4 | Step | Negative |

Hold the bumper until each run **stops itself**. If you let go early, that run doesn't count and you need to redo it. The order doesn't matter.

Doing forward then reverse brings the mechanism back to where it started, ready for the next run. The pages for each [mechanism](./pivot#numbers-that-work-in-the-simulator) list voltages that work in the simulator.

## 2. Check the fit

Disable the robot. On the **Bench Gains** tab, **Fit quality** shows how well the math matched.

| You see | It means |
| --- | --- |
| **R²** near 1.000 | Good. Keep going. |
| **Rejected voltage model** | The data didn't make sense. Look for slipping, binding, or loose parts. |
| **Too few usable samples** | A run was too short. Use fewer volts so it lasts longer. |
| **3/4 runs collected** | A run is missing or didn't count. |

## 3. Try the gains

1. Press **Use fitted gains**.
2. Set **Test** to **Setpoint** and pick a target close by.
3. Hold the bumper and watch it.

Gains change live, so you can adjust while it's running:

| What it does | Try |
| --- | --- |
| Stops a little short | Raise `kP` |
| Shakes or buzzes | Lower `kP` |
| Overshoots, then settles | Raise `kD` a little |
| Lags behind the whole move | Check `kV`, then `kS` |
| Sags or creeps upward | Fix `kG` |

Change one thing at a time. In AdvantageScope, plot `Bench/Mechanism/Setpoint` against `Bench/Mechanism/Position` to see the difference.

## 4. Save them

1. Copy the text in **Current gains as Java**.
2. Paste it into your profile where the gains go (`null` in the [examples](./hardware#_2-describe-it)).
3. Deploy.

The simulator uses those gains too, so your simulated mechanism now moves like the real one.
