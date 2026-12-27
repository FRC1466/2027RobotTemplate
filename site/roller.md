# Roller

Use this for intakes, feeders, and flywheels. A roller can spin forever, so there are no stops to set. You control its **speed** instead of its position.

<BenchDemo script="roller" />

## The order to do it in

1. **Jog it** at a low voltage. Check which way it spins. If positive is the wrong way, add `.inverted()` to `SETUP`.
2. **Check the speed.** Mark the roller and count turns, or use a tachometer. **Velocity** counts motor turns unless you add the gear ratio, like `.gearRatio(8)`. The simulator above has it.
3. **Tune it** with [four runs](./tune).
4. **Try setpoints** in rotations per second.

## What's different about a roller

- **No Auto home and no stops.** Those buttons are refused.
- **No `kG`.** Gravity doesn't matter, so leave it at 0.
- **Runs end on time.** There are no travel stops, so a run lasts until you let go, it reaches the time limit, or it goes too fast.
- **Setpoints top out at 90% of the speed limit**, which leaves room for a little overshoot. The voltage limit can hold it back sooner. If it never reaches the setpoint and **Applied volts** is at the limit, that's why.

::: danger Before you touch a real one
Keep fingers, sleeves, hair, and lanyards away from it. Disable before clearing a jam.
:::

## RPM to rotations per second

Divide RPM by 60. So 600 RPM is 10 rot/s, and 1200 RPM is 20 rot/s.

## Numbers that work in the simulator

| Run | Test volts |
| --- | --- |
| Jog | 3 |
| Ramp forward, ramp reverse | 4, then −4 |
| Step forward, step reverse | 3, then −3 |
| Setpoint | 24 rot/s |

These are for the robot simulator, which counts motor turns because the setup has no gear ratio. The page above uses `.gearRatio(8)`, so its numbers are 8 times smaller. A real one will need different numbers, so start lower.
