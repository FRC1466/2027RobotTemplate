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
| **Lower stop**, **Upper stop** | Where the hard stops are: meters for an elevator, degrees for a pivot. |
| **Set lower stop**, **Set upper stop** | Tells the robot the mechanism is on that stop. Doing both measures the gear ratio and direction. [More](./position) |
| **Auto home** | Makes the next bumper hold drive down into the lower stop to find the position. Press again to cancel. [More](./position) |
| **Position set** | Green when the robot knows where the mechanism is. |
| **Setup line** | Your line of code with everything measured so far. [Paste it into the code](./hardware#_4-save-it) to keep it. |

### The four tests

| Test | What it does | Use it to |
| --- | --- | --- |
| **Jog** | Holds one voltage | Check direction and move things into place |
| **Step** | Applies the full voltage at once | Collect tuning data |
| **Ramp** | Climbs slowly to the voltage | Collect tuning data |
| **Setpoint** | Moves smoothly to a target | Check your gains |

## Bench Gains tab

The top row edits the gains and the second row edits the limits. Below them are the tuning results and the Setup line, which includes your gains.

| Mechanism | Position | Speed |
| --- | --- | --- |
| Elevator | meters | m/s |
| Pivot | radians, 0 is level | rad/s |
| Roller | rotations | rot/s |

Only the two stop positions of a pivot are in degrees.

## When an edit takes effect

| You change | It applies |
| --- | --- |
| A gain | Right away, even during a run |
| A limit | While disabled. Edits made while enabled wait until you disable. |
| The test, volts, or ramp rate | On the next bumper press |
| The setpoint | On the next press, or live during a Setpoint run |

An elevator or pivot can never be told to go past its stops.

::: warning Elastic edits are temporary
A restart puts everything back to what's in the code. Paste the **Setup line** into the code before you turn the robot off.
:::
