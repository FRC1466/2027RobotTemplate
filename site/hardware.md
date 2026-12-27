# Set up real hardware

In the simulator you can skip this page. On a real robot, bench mode won't deploy until you describe the mechanism in code.

::: danger Safety first
- Clamp the mechanism down and support anything that can fall.
- Know where the main breaker is, and have someone ready to disable.
- Make sure it's safe for the motor to simply switch off, because that's how every stop works.
- Wear safety glasses and tell people before you enable.
:::

## 1. Choose the mechanism

Open `src/main/java/first/robot/bench/Bench.java` and set `AXIS`:

```java
public static final Axis AXIS = Axis.PIVOT;
```

## 2. Describe it

In the same file, set `REAL_PROFILE`. Copy the example closest to yours, then change every number to match your mechanism. [Profile fields](./profile) explains each one.

::: code-group

```java [Pivot, two Krakens]
// 60:1 pivot, second motor mounted facing the first, resting on a hard stop at -1.2 rad.
public static final MechanismProfile REAL_PROFILE =
    new MechanismProfile(
        Axis.PIVOT,
        new MechanismProfile.Wiring(
            MechanismProfile.Controller.TALON_FX, "canivore", 20, false, 21, true, 60, 2 * Math.PI),
        new MechanismProfile.Limits(-1.2, 1.4, 3, 6, 6, 40, 6),
        -1.2, // reference: the hard stop it homes to
        0.05, // stop this far before each end
        true, // safe when the motor switches off
        null, // no gains yet
        new MechanismProfile.Homing(-1.0));
```

```java [Roller, one NEO]
// 3:1 roller on SystemCore port 0.
public static final MechanismProfile REAL_PROFILE =
    new MechanismProfile(
        Axis.ROLLER,
        new MechanismProfile.Wiring(
            MechanismProfile.Controller.SPARK_MAX, "CAN_S0", 30, false, -1, false, 3, 1.0),
        new MechanismProfile.Limits(0, 0, 25, 60, 6, 40, 6),
        0, 0, true, null);
```

:::

Start with a low voltage, speed, and current. You can raise them in code once it behaves.

## 3. Deploy

Use **WPILib: Deploy Robot Code** in VS Code. It checks the profile first and stops with a message if something is missing or impossible.

## 4. First power-on

1. Stay disabled. Move the mechanism by hand if that's safe, and check that **Position** changes in the right direction.
2. Pick **Utility** and the **Bench** OpMode in the Driver Station.
3. For an elevator or pivot, set the position:
   - **Home** drives it into the hard stop for you, or
   - hold it at the reference yourself and press **Set reference here** while disabled.
4. Jog at a low voltage for a moment. Be ready to let go of the bumper.
5. Compare **Position** with a tape measure or angle gauge.

::: warning Homing can be fooled
The robot decides it has reached the stop when the mechanism stays still for a quarter of a second. If friction holds it still, that looks the same. Use enough voltage that it clearly moves, and check that it really reached the stop.
:::

## What stops a run

- You let go of the bumper, disable, or the gamepad disconnects
- It reaches the travel margin, speed limit, current limit, or time limit
- A motor disconnects or reports a fault

::: info Not proven on a robot yet
The SPARK (NEO and Vortex) code has unit tests, but its gain conversion hasn't been checked on a real SPARK. Start with small gains and short moves.
:::

## Back to the full robot

Set `AXIS` back to `null` and deploy again.
