# Roller

Use this for intakes, feeders, and flywheels. A roller can spin forever, so there's nothing to home. You control its **speed** instead of its position.

<BenchDemo script="roller" />

## The order to do it in

1. **Jog it** at a low voltage. Check which way it spins. Fix the direction in the [profile](./profile#wiring) if positive is wrong.
2. **Check the speed.** Mark the roller and count turns, or use a tachometer. **Velocity** is turns per second of the roller, not the motor.
3. **Tune it** with [four runs](./tune).
4. **Try setpoints** in rotations per second.

## What's different about a roller

- **No Auto home and no hard stops.** A roller has no [position to set](./position), so both are refused.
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
| Ramp forward, ramp reverse | 6, then −6 |
| Step forward, step reverse | 4, then −4 |
| Setpoint | 5 rot/s |

The simulated roller is held to 6 V, which gets it to about 5.8 rot/s, so it can't reach a faster setpoint. A real one will need different numbers, so start lower.
