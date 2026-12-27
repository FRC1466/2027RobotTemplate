# Home and Set reference

An elevator or pivot can't run a test until the robot knows where it is. There are two ways to tell it: **Home** and **Set reference here**. A roller doesn't need either one.

## Why you have to do this

The motor's encoder counts turns. It doesn't know where the mechanism really is, so after a restart its number means nothing until you give it a starting point.

So the profile has a **reference**: one spot where you know the exact position, usually a hard stop. Once the mechanism is at that spot, the robot can work out every other position from it.

You need to do it again when:

- the robot restarts or you deploy code
- the motor controller loses power or resets
- **Position reference valid** turns red for any other reason

## Which one to use

| | Home | Set reference here |
| --- | --- | --- |
| Who moves it | The motor | You, by hand |
| Robot is | Enabled | Disabled |
| Good for | Anything that can safely drive into its hard stop | Anything too heavy, delicate, or fast to drive into a stop |
| Needs | `Homing` volts in the profile, and a hard stop at the reference | A way to put it exactly at the reference |

They both do the same thing in the end, so you only need one.

## Home

The motor pushes slowly toward the hard stop. When the mechanism has been still for a quarter of a second, the robot decides it has arrived and sets the position.

<BenchDemo script="home" />

**Home** only arms it. Nothing moves until you hold the bumper. Press **Home** again if you change your mind.

::: warning Watch it the whole way
- Homing **ignores the travel limits**, because the robot doesn't know where it is yet. The current, speed, and time limits still work.
- If friction stops the mechanism early, the robot thinks that's the hard stop. Check that it really got there.
- If it drives the wrong way, let go. Fix the sign of the homing volts in the [profile](./profile), or the motor direction if that's wrong too.
:::

## Set reference here

You put the mechanism at the reference yourself, then press the button. The robot believes you, so it has to be exactly there.

<BenchDemo script="reference" />

It only works while **disabled** and when the mechanism isn't moving. On a real mechanism, check that it's safe to move by hand first, and support anything that can fall.

::: danger Pressing it in the wrong place
**Set reference here** can't tell if you're wrong. If the arm is 0.5 rad away from the reference when you press it, every position is off by 0.5 rad, and so are the travel limits. The robot can then drive into a hard stop thinking it still has room.

Try it above: restart, leave the arm where it is, press **Set reference here**, then compare **Position** with the drawing.
:::

## Check it before you move on

1. **Position reference valid** is green.
2. **Position** matches a tape measure or angle gauge.
3. Jog a little. **Position** changes the right way and by the right amount.

If the position is right at the reference but wrong everywhere else, the [gear ratio or units](./profile#wiring) are wrong.

## Choosing the reference

You set it once, in the profile:

- `reference` is the position of the known spot, in meters or radians. For the pivot above, it's −1.2.
- `Homing(volts)` is how hard to push, and the sign says which way. Use enough that it clearly moves, but no more.

If you use **Home**, the reference must be the hard stop it drives into. If you only use **Set reference here**, it can be any spot you can hit exactly, like a pin hole or a level arm at 0 rad. In that case, leave `Homing` out so nobody presses **Home** by mistake.

::: info In the robot simulator
The mechanism starts at its reference and you can't move it by hand. **Set reference here** works right away, or you can practice **Home**.
:::
