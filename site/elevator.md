# Elevator

An elevator has a bottom and a top, and gravity always pulls it down. Show the robot the bottom and the top, then move.

<BenchDemo script="elevator" />

## The order to do it in

1. **Measure.** With a tape measure, find how far the carriage moves between its stops. Type 0 in **Lower stop** and the distance in meters in **Upper stop**.
2. **[Set both stops](./position).** The robot works out how far each motor turn moves it.
3. **Check it.** Jog partway up and compare **Position** with the tape measure.
4. **Tune it** with [four runs](./tune).
5. **Try setpoints.** Start with short moves in the middle of travel.

## What's different about an elevator

- **It needs volts just to stay up.** That is `kG`, and it's the same at every height. If your jog voltage is below it, the elevator won't rise.
- **Up and down need different volts.** Gravity helps on the way down, so use less there.
- **It stops before the ends.** A run ends at the stopping margin, before the carriage reaches the hard stop. Only Auto home, and jogging before both stops are set, touch a stop.

::: danger Before you touch a real one
Secure the carriage so it can't fall while people are near it, and keep hands out of the frame.
:::

## Numbers that work in the simulator

| Run | Test volts |
| --- | --- |
| Jog up | 2 |
| Ramp up, ramp down | 3, then −3 |
| Step up, step down | 2, then −1 |

The simulated elevator travels 0 to 1.5 m. A real one will need different numbers, so start lower.
