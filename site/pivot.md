# Pivot

A pivot is an arm, wrist, or anything else that swings between two stops. Angles are in radians and **zero is horizontal**.

<BenchDemo script="pivot" />

## The order to do it in

1. **Tell it where it is.** Press **Auto home**, then hold the left bumper. It swings into the hard stop and takes its angle from there. You can also move it there by hand and press **Set lower stop**. [How they work](./position)
2. **Jog it up.** Positive volts must make the **Position** number go up. If not, fix the direction in the [profile](./profile#wiring).
3. **Check horizontal.** Move the arm level. **Position** should read close to 0.
4. **Tune it** with [four runs](./tune).
5. **Try setpoints.** Start with small moves.

## What's different about a pivot

- **Gravity changes with the angle.** It pulls hardest when the arm is level and not at all when it points straight up or down.
- **That's why zero must be horizontal.** The robot uses the angle to work out how much to push back. If zero is wrong, the arm will sag in some spots and jump in others.
- **It stops before the ends.** A run ends at the stopping margin, just before each hard stop.

::: danger Before you touch a real one
Support the arm so it can't drop, and stand outside its swing.
:::

## Degrees to radians

| Degrees | Radians |
| --- | --- |
| 15° | 0.262 |
| 30° | 0.524 |
| 45° | 0.785 |
| 60° | 1.047 |
| 90° | 1.571 |

## Numbers that work in the simulator

| Run | Test volts |
| --- | --- |
| Jog up | 1.2 |
| Ramp up, ramp down | 3, then −3 |
| Step up, step down | 2, then −2 |

The simulated pivot swings from −1.2 to 1.4 rad. A real one will need different numbers, so start lower.
