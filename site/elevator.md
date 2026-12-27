# Elevator

An elevator has a bottom and a top, and gravity always pulls it down. Find the bottom first, then move.

<BenchDemo script="elevator" />

## The order to do it in

1. **Tell it where it is.** Press **Auto home**, then hold the left bumper. It drives down until it stops, and calls that spot the bottom. You can also lower it by hand and press **Set lower stop**. [How they work](./position)
2. **Jog up.** Positive volts must raise it and the **Position** number must go up. If not, stop and fix the direction in the [profile](./profile#wiring).
3. **Check the distance.** Measure how far it really moved and compare that with **Position**.
4. **Tune it** with [four runs](./tune).
5. **Try setpoints.** Start with short moves in the middle of travel.

## What's different about an elevator

- **It needs volts just to stay up.** That is `kG`, and it's the same at every height. If your jog voltage is below it, the elevator won't rise.
- **Up and down need different volts.** Gravity helps on the way down, so use less there.
- **It stops before the ends.** A run ends at the stopping margin, before the carriage reaches the hard stop. Homing is the only run that touches the stop.

::: danger Before you touch a real one
Secure the carriage so it can't fall while people are near it, and keep hands out of the frame.
:::

## Numbers that work in the simulator

| Run | Test volts |
| --- | --- |
| Jog up | 1.5 |
| Ramp up, ramp down | 3, then −3 |
| Step up, step down | 1.8, then −1 |

The simulated elevator travels 0 to 1.5 m. A real one will need different numbers, so start lower.
