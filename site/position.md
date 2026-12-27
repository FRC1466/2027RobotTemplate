# Set the position

An elevator or pivot can't run a test until the robot knows where it is. You tell it by putting the mechanism on a **hard stop**. A roller doesn't need this.

## Why you have to do this

The motor's encoder counts turns. It doesn't know where the mechanism really is, so after a restart its number means nothing until you give it a starting point.

You need to do it again when:

- the robot restarts or you deploy code
- the motor controller loses power or resets
- **Position set** turns red for any other reason

## Which one to use

| | How it works | Use it when |
| --- | --- | --- |
| **Set lower stop**, **Set upper stop** | You move it onto the stop by hand, then press the button | It's the first time, or you changed the gearing. Doing both checks your gear ratio. |
| **Auto home** | The motor drives it into the stop for you | You already trust the gear ratio and want it done quickly |
| **Set reference here** | You hold it at the profile's `reference` and press the button | Your known spot isn't a hard stop, like a pin hole |

## Set the hard stops

Start here with a new mechanism. You move it by hand, so a wrong number in the code can't drive it into anything.

1. **Disable**, and check that it's safe to move by hand. Support anything that can fall.
2. Move it onto the lower hard stop and press **Set lower stop**.
3. Move it onto the upper hard stop and press **Set upper stop**.
4. Read **Settings status**.

In this simulator the code says the gear ratio is 60, but the real gearbox is 48:

<BenchDemo script="stops" />

| Settings status | What it means |
| --- | --- |
| Gear ratio OK | The measured travel is within 2% of the profile. You're ready to run. |
| Wrong gear ratio | Fix `motorRotationsPerMechanismRotation` in the [profile](./profile#wiring) and deploy. It suggests a number. |
| Wrong direction | Flip `clockwisePositive` in the profile and deploy. |
| Position has not changed | You pressed both buttons at the same stop, or the encoder isn't turning. |

One stop is enough to run, and you can start with either one. But one stop can't tell you if the gear ratio is wrong, so do both at least once.

::: tip Check the suggestion
The suggested ratio is only as good as your travel limits. If it isn't close to a ratio you could really have built, measure the travel again. On an elevator, `unitsPerMechanismRotation` could be the wrong number instead.
:::

::: warning The travel limits must be the hard stops
These buttons use the profile's `lower` and `upper` limits as the position of each stop. If you set a limit short of the real stop, that button sets the wrong position.
:::

## Auto home

The motor pushes slowly toward the hard stop. When the mechanism has been still for a quarter of a second, the robot decides it has arrived and sets the position.

<BenchDemo script="home" />

Pressing **Auto home** only arms it. Nothing moves until you hold the bumper. Press it again if you change your mind.

::: warning Watch it the whole way
- It **ignores the travel limits**, because the robot doesn't know where it is yet. The current, speed, and time limits still work.
- If friction stops the mechanism early, the robot thinks that's the hard stop. Check that it really got there.
- If it drives the wrong way, let go. Fix the sign of the homing volts in the [profile](./profile), or the motor direction if that's wrong too.
:::

It needs `Homing(volts)` in the profile, and the profile's `reference` must be the stop it drives into. Use enough volts that it clearly moves, but no more.

## Set reference here

This says "it's at the profile's `reference` right now". If the reference is the lower hard stop, it does the same thing as **Set lower stop**. It's for a spot between the stops that you can hit exactly, like a pin hole or a level arm at 0 rad. If you do that, leave `Homing` out of the profile so nobody presses **Auto home** by mistake.

<BenchDemo script="reference" />

::: danger Pressing a button in the wrong place
With only one spot set, the robot can't tell if you're wrong. If the arm is 0.5 rad away when you press the button, every position is off by 0.5 rad, and so are the travel limits. The robot can then drive into a hard stop thinking it still has room.

Try it above: restart, leave the arm where it is, press **Set reference here**, then compare **Position** with the drawing.
:::

## Check it before you move on

1. **Position set** is green.
2. **Position** matches a tape measure or angle gauge.
3. Jog a little. **Position** changes the right way and by the right amount.

::: info In the robot simulator
The mechanism starts at its reference and you can't move it by hand. **Set reference here** works right away, or you can practice **Auto home**. Use this page to practice the stop buttons.
:::
