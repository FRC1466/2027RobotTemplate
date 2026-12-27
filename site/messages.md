# Messages and fixes

Find the message from **Next run**, **Run status**, or **Settings status**.

## It won't start

| Message | Do this |
| --- | --- |
| Set the position reference or press Auto home first | [Home it or set the reference](./position). |
| Use Utility mode | Pick **Utility** and the **Bench** OpMode, then enable. |
| Gamepad disconnected | Plug it in and put it in slot 0. |
| Device fault or stale feedback | Check power and CAN wiring. Then check the CAN IDs and bus name in the profile. |
| Device configuration required | Disable, then change any limit to make it try again. |
| Test voltage exceeds the session voltage limit | Lower **Test volts**. |
| Set a nonzero test voltage | Type a voltage that isn't 0. |
| Set a positive ramp rate | Type a ramp rate above 0. |
| Set kP or kV before a setpoint test | [Tune it first](./tune), or type in a gain. |
| Setpoint must be between … | Pick a target inside the range it shows. |
| Measured position is outside the session bounds | Home it again. If it's still outside, your travel limits are too tight. |

**No message and nothing happens?** Let go of the bumper and press it again. If you held it while enabling, it doesn't count.

## It stopped

| Message | What happened |
| --- | --- |
| Deadman released | You let go of the bumper. |
| Travel margin reached | It got close to the end of travel. This is normal. |
| Run time reached | It hit the time limit. This is normal. |
| Speed limit reached | It went too fast. Use fewer volts. |
| Current limit exceeded | It's jammed, stalled, or working too hard. Look before you try again. |
| Homing timed out before reaching the stop | It never settled. Check the homing direction, or allow more **Seconds**. |
| Speed limit reached while homing | Lower the homing voltage in the profile. |

## An edit was refused

| Message | Do this |
| --- | --- |
| Limit changes apply when disabled | Disable the robot. |
| Wrong gear ratio | The travel between the [hard stops](./position) doesn't match the profile. Try the ratio it suggests. |
| Wrong direction | Flip `clockwisePositive` in the profile. |
| Position has not changed since the other stop | Move it to the other stop before you press the button. |
| Limits must stay inside the verified profile | The dashboard can't loosen limits. Change them in the profile. |
| Disable before setting the reference | Disable, then press it again. |
| Reference rejected | The motor must be connected, healthy, and not moving. |
| Auto home needs MechanismProfile.Homing in the profile | Add `new MechanismProfile.Homing(volts)` to the profile, or use **Set reference here**. |
| A roller has no position reference | That's normal. Rollers don't need one. |
| No fitted gains yet | Finish all [four runs](./tune), then disable. |

## It moves, but it's wrong

| Problem | Likely cause |
| --- | --- |
| Goes the wrong way | Change `clockwisePositive` in the [wiring](./profile#wiring) |
| Two motors fight each other | Change `followerOpposed` |
| Moves too far or not far enough | [Check the ratio with both hard stops](./position), then `unitsPerMechanismRotation` |
| Only the full robot starts | `AXIS` is `null`, or you started a different **Sim:** task |
