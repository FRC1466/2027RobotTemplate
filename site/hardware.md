# Set up real hardware

You need one line of code. You don't need CAD, a gear ratio, or travel limits.

::: danger Safety first
- Clamp the mechanism down and support anything that can fall.
- Know where the main breaker is, and have someone ready to disable.
- Make sure it's safe for the motor to simply switch off, because that's how every stop works.
- Wear safety glasses and tell people before you enable.
:::

## 1. Write the line

Open `src/main/java/first/robot/bench/Bench.java` and set `SETUP` to your mechanism, motor, and CAN ID:

```java
public static final BenchSetup SETUP = pivot(kraken(20));
```

| Mechanism | Motor |
| --- | --- |
| `elevator(...)` | `kraken(id)`: Kraken or Falcon |
| `pivot(...)` | `neo(id)`: NEO or NEO 550 on a SPARK MAX |
| `roller(...)` | `vortex(id)`: NEO Vortex on a SPARK Flex |

That's enough for most mechanisms. Add these to the end only if you need them:

| Add | When |
| --- | --- |
| `.follower(21)` | A second motor that turns the same way as the first |
| `.followerOpposed(21)` | A second motor that faces the first, so it turns the other way |
| `.bus("canivore")` | The motor isn't on `CAN_S0`. Use the CANivore's name, or `"CAN_S1"` to `"CAN_S4"`. |
| `.inverted()` | A roller spins the wrong way. Elevators and pivots work this out themselves. |
| `.gearRatio(4)` | You want a roller's speed in roller turns instead of motor turns |

::: warning Two motors
If they fight each other, they can overheat or break something. If you aren't sure which follower to use, take one motor off the mechanism and check which way each one spins first.
:::

## 2. Deploy

Use **WPILib: Deploy Robot Code** in VS Code.

## 3. Set the stops

A roller is ready to run. For an elevator or pivot:

1. Pick **Utility** and the **Bench** OpMode in the Driver Station.
2. In Elastic, type where the two stops are. Use a tape measure for an elevator (meters) or a phone level for a pivot (degrees, 0 is level).
3. [Set both stops](./position). The robot works out the gear ratio, the direction, and how far it can travel.
4. Compare **Position** with the tape measure or level.

::: danger No travel limits until both stops are set
Until then only **Jog** works, and nothing stops the mechanism early at the ends. Start at 1 volt, add a little at a time, and be ready to let go.
:::

## 4. Save it

The **Setup line** tile now shows your line with the measurements added:

```java
pivot(kraken(20)).travel(-69, 80, 24.83)
```

Paste it into `Bench.java` after `SETUP =`, and add a `;`. If you skip this, you just set both stops again after the next restart. Gains go in the same line once you [tune](./tune).

## What stops a run

- You let go of the bumper, disable, or the gamepad disconnects
- It gets close to a stop, or reaches the speed or time limit
- The current goes well over its limit, or a motor disconnects or reports a fault

It starts with gentle limits: 4 volts, 40 amps, and 6 seconds. You can change them on the **Bench Gains** tab.

::: info Not proven on a robot yet
None of this has run on real motors yet. Start with low volts and short moves. The SPARK (NEO and Vortex) gain conversion has only been checked in unit tests.
:::

## Back to the full robot

Set `SETUP` back to `null` and deploy again.
