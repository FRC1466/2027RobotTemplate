# Bench mode

Bench mode runs one elevator, pivot, or roller by itself. The drivetrain, cameras, and autos don't start. All it needs from you is one line of code with the motor type and CAN ID. You don't need CAD or a gear ratio. You move the mechanism to its two stops, and the robot measures the rest.

This is a working simulation. Follow the steps under it or try your own values. **Show me** does the next steps for you. A gamepad's left bumper works too.

<BenchDemo script="pivot" />

- [Start in the simulator](./start)
- [The Elastic dashboard](./dashboard)
- [Set the stops](./position)
- Steps for each mechanism: [elevator](./elevator), [pivot](./pivot), [roller](./roller)
- [Set up real hardware](./hardware)
- [Characterize and tune](./tune)
- [Messages and fixes](./messages)

The code is in [`first.robot.bench`](https://github.com/FRC1466/2027RobotTemplate/tree/wpilib-2027-beta/src/main/java/first/robot/bench).
