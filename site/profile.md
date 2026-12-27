# Profile fields

A profile is one `MechanismProfile` that describes your mechanism. The fields go in this order.

| Field | What to put |
| --- | --- |
| `axis` | `Axis.ELEVATOR`, `Axis.PIVOT`, or `Axis.ROLLER` |
| `wiring` | Motors, IDs, and gearing. See [Wiring](#wiring). |
| `limits` | The most it's ever allowed to do. See [Limits](#limits). |
| `reference` | The known position used by **Auto home** and **Set reference here**. Use 0 for a roller. |
| `stoppingMargin` | How far before each end a run stops. Use 0 for a roller. |
| `neutralIsSafe` | `true` only if it's safe when the motor switches off. It won't deploy otherwise. |
| `gains` | Starting gains, or `null` to start from zero. |
| `homing` | `new MechanismProfile.Homing(volts)`, with the sign pointing toward the hard stop. Leave it out if you don't use Auto home. |

## Units

| Mechanism | Position | Speed |
| --- | --- | --- |
| Elevator | meters | m/s |
| Pivot | radians, zero is horizontal | rad/s |
| Roller | rotations | rot/s |

## Wiring

| Field | What to put |
| --- | --- |
| `controller` | `TALON_FX`, `SPARK_MAX`, or `SPARK_FLEX` |
| `bus` | See the table below |
| `leader` | CAN ID of the main motor |
| `clockwisePositive` | Flip this if positive volts go the wrong way |
| `follower` | CAN ID of the second motor, or `-1` for none |
| `followerOpposed` | `true` if the second motor has to spin the opposite way |
| `motorRotationsPerMechanismRotation` | Gear ratio. For 60:1, put `60`. |
| `unitsPerMechanismRotation` | Elevator: meters moved per output turn. Pivot: `2 * Math.PI`. Roller: `1.0`. |

| Controller | Motors | Bus | CAN IDs |
| --- | --- | --- | --- |
| `TALON_FX` | Kraken X60, Kraken X44, Falcon 500 | CAN bus name, such as `"canivore"` | 0–62 |
| `SPARK_MAX` | NEO, NEO 550 | `"CAN_S0"` to `"CAN_S4"` | 1–62 |
| `SPARK_FLEX` | NEO Vortex | `"CAN_S0"` to `"CAN_S4"` | 1–62 |

::: tip Elevator distance per turn
It's usually the sprocket's pitch circumference: tooth count × chain pitch. A cascade elevator moves further than that, so multiply by the number of moving stages.
:::

## Limits

`new MechanismProfile.Limits(lower, upper, speed, acceleration, volts, amps, seconds)`

| Field | What it means |
| --- | --- |
| `lower`, `upper` | The hard stops at each end of travel. **Set lower stop** and **Set upper stop** use these. Use 0 and 0 for a roller. |
| `speed` | A run stops if it goes faster than this. Setpoint moves use up to 90% of it. |
| `acceleration` | How hard Setpoint moves speed up and slow down |
| `volts` | Most voltage allowed, up to 12 |
| `amps` | Most current allowed per motor |
| `seconds` | Longest a run can last |

## Gains

`new MechanismProfile.Gains(kP, kI, kD, kS, kV, kA, kG)`

| Gain | What it does |
| --- | --- |
| `kS` | Volts to beat friction |
| `kG` | Volts to hold against gravity. Always 0 for a roller. |
| `kV` | Volts for each unit of speed |
| `kA` | Volts for each unit of acceleration |
| `kP` | Pushes harder the further off it is |
| `kI` | Builds up over time. Leave it at 0. |
| `kD` | Calms overshoot |

These are in mechanism units. Phoenix Tuner X uses different ones, so for a Talon copy **Talon Slot0 for the current gains** from the **Bench Gains** tab instead.
