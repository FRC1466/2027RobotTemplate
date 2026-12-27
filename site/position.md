# Set the stops

An elevator or pivot has two hard stops. Show the robot both of them once, and it knows the gear ratio, the direction, and where it is. A roller doesn't need this.

## The first time

1. Type where the stops are in **Lower stop** and **Upper stop**. Use meters for an elevator and degrees for a pivot, where 0 is level.
2. Move it onto one stop, disable, and press the button for that stop.
3. Move it onto the other stop, disable, and press that button.
4. Read **Settings status**. It shows the gear ratio it found.

You can start with either stop.

<BenchDemo script="stops" />

### Moving it to a stop

- **By hand**, while disabled, if it's safe and turns easily.
- **With the motor**, if it doesn't. Pick **Jog**, start at 1 volt, and hold the left bumper. The run ends by itself once it stops moving.

If it goes the wrong way, use negative volts. You don't need to fix the direction. After both stops are set, positive is always up.

::: danger Nothing stops it early the first time
The robot doesn't know where the ends are yet, so it will push into them. Use the lowest voltage that moves it.
:::

::: tip Does the gear ratio look right?
If you know roughly what it should be, compare. If it's far off, it may not have been all the way on a stop, or a stop's number is wrong. Fix it and set both stops again. The new measurement replaces the old one.
:::

## After a restart

The motor only counts turns, so it forgets where it is when the robot restarts. **Position set** turns red.

- **If you pasted the Setup line into the code**, set just one stop, or use **Auto home**.
- **If you didn't**, set both stops again.

## Auto home

This drives the mechanism down into the lower stop for you, then sets the position there. It uses the size of **Test volts**, and always goes down.

<BenchDemo script="home" />

Pressing **Auto home** only arms it. Nothing moves until you hold the bumper. Press it again if you change your mind. It works once both stops have been set, or saved in the code.

::: warning Watch it the whole way
- It **ignores the travel limits**, because the robot doesn't know where it is yet.
- If friction or something in the way stops it early, the robot thinks that's the lower stop. Check that it really got there.
:::

## Check it before you move on

1. **Position set** is green.
2. **Position** matches a tape measure or level. A pivot's **Position** is in radians, so 90 degrees is 1.571.
3. Jog a little. **Position** goes up when the mechanism goes up.

::: danger Pressing the wrong button
The robot believes you. If the arm isn't on the stop when you press the button, every position is wrong, and it can drive into a stop thinking it still has room.
:::

::: info In the robot simulator
You can't move the mechanism by hand there, so use Jog. It starts on its lower stop. Type 0 and 1.5 for the elevator, or -69 and 80 for the pivot. The pivot's motor is backward, so use negative volts to go up the first time.
:::
