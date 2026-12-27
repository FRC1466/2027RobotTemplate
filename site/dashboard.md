# The Elastic dashboard

You set everything up in Elastic and use the gamepad only to run it. Follow the steps below to see a run refused, then fix it. Every tile and both tabs work.

<BenchDemo script="dashboard" />

## Three tiles to watch

| Tile | What it tells you |
| --- | --- |
| **Next run** | What the bumper will do next, or why it's blocked. Read it before every run. |
| **Run status** | What is happening now, or why the last run stopped. |
| **Settings status** | Whether your last edit was accepted. |

## Bench tab

| Tile | What it does |
| --- | --- |
| **Test** | Picks Jog, Step, Ramp, or Setpoint. |
| **Test volts** | Voltage for Jog, Step, and Ramp. Negative goes the other way. |
| **Ramp rate** | How fast a Ramp climbs, in volts per second. |
| **Setpoint** | Where to go: meters, radians, or rotations per second for a roller. |
| **Set reference here** | Tells the robot the mechanism is at its reference position right now. [More](./position) |
| **Set lower stop**, **Set upper stop** | Tells the robot the mechanism is on that hard stop. Doing both checks the gear ratio. [More](./position) |
| **Auto home** | Makes the next bumper hold drive into the hard stop to find the position. Press again to cancel. [More](./position) |
| **Position set** | Green when the robot knows where the mechanism is. |

### The four tests

| Test | What it does | Use it to |
| --- | --- | --- |
| **Jog** | Holds one voltage | Check direction and move things into place |
| **Step** | Applies the full voltage at once | Collect tuning data |
| **Ramp** | Climbs slowly to the voltage | Collect tuning data |
| **Setpoint** | Moves smoothly to a target | Check your gains |

## Bench Gains tab

The top row edits the gains and the second row edits the limits. Below them are the tuning results and your gains as Java code, ready to paste.

## When an edit takes effect

| You change | It applies |
| --- | --- |
| A gain | Right away, even during a run |
| A limit | While disabled. Edits made while enabled wait until you disable. |
| The test, volts, or ramp rate | On the next bumper press |
| The setpoint | On the next press, or live during a Setpoint run |

Limits can only be made tighter than the ones in the code, never looser.

::: warning Elastic edits are temporary
A restart puts everything back to what's in the code. [Save your gains](./tune#_4-save-them) before you turn the robot off.
:::
