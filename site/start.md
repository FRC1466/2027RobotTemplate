# Start in the simulator

You need the robot project open in WPILib 2027 VS Code and a gamepad. You don't need a robot, and you don't need to change any code.

## 1. Start the bench

1. In VS Code, open **Terminal → Run Task**.
2. Pick **Sim: bench one mechanism (with sim GUI)**.
3. Pick **ELEVATOR**, **PIVOT**, or **ROLLER**.

The simulator window opens with only that mechanism running.

## 2. Open the dashboard

Open Elastic, connect it to the simulator, and use **Download from Robot** to load the layout. You'll use two tabs: **Bench** and **Bench Gains**.

## 3. Get ready to drive

In the simulator window:

1. Drag your gamepad from **System Joysticks** to **Joystick[0]**.
2. In **Robot State**, pick **Utility**.
3. Set **OpMode** to the bench one, such as **Bench PIVOT**.

## 4. Make it move

Follow the steps for your mechanism: [elevator](./elevator), [pivot](./pivot), or [roller](./roller). You can practice them on those pages before you do them here.

The **left bumper** is the only control on the gamepad. Hold it to run, let go to stop. Every run needs a fresh press.

::: tip Going back to the full robot
Close the simulator and start it with one of the other **Sim:** tasks. The bench choice only lasts for that run.
:::
