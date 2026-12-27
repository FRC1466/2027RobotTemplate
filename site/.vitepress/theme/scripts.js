// What each animation does, step by step.
//   set/press: point at a dashboard tile, then change it.
//   hold: enable Utility and hold the left bumper until the run stops (or for `secs`).
//   off: disable the robot.
const set = (tile, value, say) => ({ kind: 'set', tile, value, say })
const press = (tile, say) => ({ kind: 'press', tile, say })
const hold = (say, secs = 7) => ({ kind: 'hold', say, secs })
const off = (say) => ({ kind: 'off', say })
const look = (tile, say, secs = 3) => ({ kind: 'look', tile, say, secs })

const home = [
  press('Home', 'Press Home while disabled. This arms homing.'),
  hold('Enable Utility and hold the left bumper. It drives into the hard stop and sets the position.'),
]

export const SCRIPTS = {
  elevator: { axis: 'ELEVATOR', steps: [
    ...home,
    set('Volts', 1.5, 'Jog up. An elevator fights gravity, so 1 V barely moves it. Use 1.5 V.'),
    hold('Hold the bumper to go up. Let go and it stops.', 1.3),
    set('Test', 'Setpoint', 'Switch the test to Setpoint.'),
    set('Setpoint', 1.1, 'Type a height in meters.'),
    hold('Hold. It makes a smooth, profiled move to 1.1 m.', 2.6),
    set('Setpoint', 0.3, 'Type a new height.'),
    hold('Hold again to move there.', 2.6),
    off('Disable when you are done.'),
  ] },
  pivot: { axis: 'PIVOT', steps: [
    ...home,
    set('Volts', 1.2, 'Set a small Jog voltage. Positive volts should swing the arm up.'),
    hold('Hold the bumper to move. Let go and it stops.', 1.5),
    set('Test', 'Setpoint', 'Switch the test to Setpoint.'),
    set('Setpoint', 0.8, 'Type an angle in radians. Zero is horizontal.'),
    hold('Hold. The arm follows a smooth profile to 0.8 rad.', 2.4),
    set('Setpoint', -0.6, 'Type a new angle.'),
    hold('Hold again to move there.', 2.4),
    off('Disable when you are done.'),
  ] },
  roller: { axis: 'ROLLER', steps: [
    set('Volts', 3, 'No homing needed: a roller has no end stops. Set a Jog voltage.'),
    hold('Hold the bumper to spin it. Check that it spins the right way.', 1.8),
    set('Volts', -3, 'Negative volts spin it backward.'),
    hold('Hold to eject.', 1.8),
    set('Test', 'Setpoint', 'Switch the test to Setpoint.'),
    set('Setpoint', 5, 'For a roller, the setpoint is a speed in rotations per second.'),
    hold('Hold. It spins up to 5 rot/s and stays there.', 3.2),
    off('Disable when you are done.'),
  ] },
  dashboard: { axis: 'PIVOT', steps: [
    look('NextRun', 'Next run says what the bumper will do, before you press it.'),
    hold('Try a run too early and it refuses. The arm does not know where it is yet.', 0.9),
    look('Status', 'Run status says why.'),
    off('Disable to change the setup.'),
    ...home,
    look('Referenced', 'Position reference valid turns green. Now tests can run.', 2.2),
    set('Volts', 9, 'Type a voltage above the limit...'),
    look('NextRun', '...and Next run says it is blocked.', 2.4),
    set('Volts', 1.5, 'Bring it back in range.'),
    set('Test', 'Step', 'Pick a test.'),
    hold('Hold the bumper. The run stops itself before the end of travel.'),
    off('Disable. Done.'),
  ] },
  tune: { axis: 'PIVOT', zeroGains: true, speed: 1.5, steps: [
    ...home,
    set('Test', 'Ramp', 'Run 1 of 4: Ramp forward.'),
    set('Volts', 3, 'Ramp climbs slowly toward this voltage.'),
    hold('Hold until it stops itself. Do not let go early.'),
    set('Volts', -3, 'Run 2: Ramp in reverse. Just make the volts negative.'),
    hold('Hold until it stops itself.'),
    set('Test', 'Step', 'Run 3: Step forward.'),
    set('Volts', 2, 'Step applies the full voltage at once.'),
    hold('Hold until it stops itself.'),
    set('Volts', -2, 'Run 4: Step in reverse.'),
    hold('Hold until it stops itself.'),
    off('Disable. The robot works out the gains.'),
    look('Fit', 'Fit quality: R² close to 1 is a good fit.'),
    press('Buttons/UseFittedGains', 'Press Use fitted gains to load them.'),
    set('Test', 'Setpoint', 'Now try the gains with a Setpoint.'),
    set('Setpoint', 0.5, 'Pick an angle.'),
    hold('It moves on its own gains. Raise kP if it stops a little short.', 2.6),
    set('Gains/kP', 8, 'Gains can change live.'),
    hold('More kP, less error.', 2),
    off('Disable, then copy the gains into the profile.'),
    look('GainsJava', 'Paste this line into your code so the gains survive a restart.', 4),
  ] },
}
