# Messages and fixes

Find the message from **Next run**, **Run status**, or **Settings status**.

## It won't start

| Message | Do this |
| --- | --- |
| Set both stops first. Until then only Jog works | [Set both stops](./position), or switch **Test** to Jog. |
| Set one stop, or press Auto home, first | [Tell it where it is](./position#after-a-restart). |
| Use Utility mode | Pick **Utility** and the **Bench** OpMode, then enable. |
| Gamepad disconnected | Plug it in and put it in slot 0. |
| Device fault or stale feedback | Check power and CAN wiring. Then check the motor type, CAN ID, and bus in `SETUP`. |
| Device configuration required | Disable, then change any limit to make it try again. |
| Test voltage exceeds the session voltage limit | Lower **Test volts**. |
| Set a nonzero test voltage | Type a voltage that isn't 0. |
| Set a positive ramp rate | Type a ramp rate above 0. |
| Set kP or kV before a setpoint test | [Tune it first](./tune), or type in a gain. |
| Setpoint must be between … | Pick a target inside the range it shows. |
| Position is outside the travel limits | Set a stop again. If it's still outside, widen **Lower travel** and **Upper travel**. |

**No message and nothing happens?** Let go of the bumper and press it again. If you held it while enabling, it doesn't count.

## It stopped

| Message | What happened |
| --- | --- |
| Deadman released | You let go of the bumper. |
| Stopped moving | It's on a stop, or it's stuck. If it's on a stop, disable and set it. If it never moved, use more volts. |
| Travel margin reached | It got close to the end of travel. This is normal. |
| Run time reached | It hit the time limit. This is normal. |
| Speed limit reached | It went too fast. Use fewer volts. |
| Current limit exceeded | It's jammed, stalled, or working too hard. Look before you try again. |
| Homing timed out before reaching the stop | It never settled. Use a little more voltage, or allow more **Seconds**. |
| Speed limit reached while homing | Lower **Test volts**. |

## An edit was refused

| Message | Do this |
| --- | --- |
| Limit changes apply when disabled | Disable the robot. |
| Type where both stops are | Fill in **Lower stop** and **Upper stop**. The upper one must be higher. |
| The motor has not turned since the other stop | You pressed both buttons at the same stop, or the encoder isn't turning. |
| Limits must stay within … | That number is higher than bench mode allows, or a travel limit is past a stop. |
| Disable before setting a stop | Disable, then press it again. |
| Stop not set | The motor must be connected, healthy, and not moving. |
| Set both stops once before using Auto home | [Set both stops](./position). |
| A roller has no hard stops | That's normal. Rollers don't need them. |
| No fitted gains yet | Finish all [four runs](./tune), then disable. |

## It moves, but it's wrong

| Problem | Likely cause |
| --- | --- |
| Elevator or pivot goes the wrong way | Normal until both stops are set. After that, set both again. |
| Roller goes the wrong way | Add `.inverted()` to `SETUP` |
| Two motors fight each other | Stop. Swap `.follower` and `.followerOpposed`. |
| **Position** doesn't match a tape measure or level | Check the numbers in **Lower stop** and **Upper stop**, then set both stops again |
| Only the full robot starts | `SETUP` is `null`, or you started a different **Sim:** task |
