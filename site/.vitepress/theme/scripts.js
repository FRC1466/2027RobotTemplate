// The guided steps under each simulator. The reader does them; "Show me" does them automatically.
//   set/press: change a dashboard tile.
//   run: hold the left bumper. `done` says when the step counts; `secs` is how long "Show me" holds.
//   off: disable the robot.
//   drag: move the mechanism by hand, while disabled, to `value`.
//   look: read a tile, then press Next.
const set = (tile, value, say) => ({ kind: 'set', tile, value, say })
const press = (tile, say) => ({ kind: 'press', tile: `Buttons/${tile}`, say })
const run = (say, secs = 7, done = null) => ({ kind: 'run', say, secs, done })
const off = (say = 'Disable the robot.') => ({ kind: 'off', say })
const look = (tile, say) => ({ kind: 'look', tile, say })

const drag = (value, say) => ({ kind: 'drag', value, say })

const home = [
  press('Home', 'Press Auto home. This arms it for the next run.'),
  run('Enable, then hold the left bumper until it reaches the hard stop. That sets the position.', 7, (s) => s.referenced),
]
const pass = (name, say) => run(say, 7, (s) => s.runs[name])

export const SCRIPTS = {
  elevator: { axis: 'ELEVATOR', steps: [
    ...home,
    set('Volts', 1.5, 'Set Test volts to 1.5. An elevator fights gravity, so 1 V barely moves it.'),
    run('Hold the left bumper to go up. Let go before the top.', 1.3),
    set('Test', 'Setpoint', 'Change Test to Setpoint.'),
    set('Setpoint', 1.1, 'Set Setpoint to 1.1. That is a height in meters.'),
    run('Hold the bumper until it gets there, then let go.', 2.6),
    set('Setpoint', 0.3, 'Set Setpoint to 0.3.'),
    run('Hold again to move back down.', 2.6),
    off(),
  ] },
  pivot: { axis: 'PIVOT', steps: [
    ...home,
    set('Volts', 1.2, 'Set Test volts to 1.2. Positive volts should swing the arm up.'),
    run('Hold the left bumper to move. Let go to stop.', 1.5),
    set('Test', 'Setpoint', 'Change Test to Setpoint.'),
    set('Setpoint', 0.8, 'Set Setpoint to 0.8. That is an angle in radians. Zero is horizontal.'),
    run('Hold the bumper until it gets there, then let go.', 2.4),
    set('Setpoint', -0.6, 'Set Setpoint to -0.6.'),
    run('Hold again to move there.', 2.4),
    off(),
  ] },
  roller: { axis: 'ROLLER', steps: [
    set('Volts', 3, 'Set Test volts to 3. A roller has no end stops, so there is nothing to home.'),
    run('Enable, then hold the left bumper to spin it.', 1.8),
    set('Volts', -3, 'Set Test volts to -3 to spin it backward.'),
    run('Hold the bumper again.', 1.8),
    set('Test', 'Setpoint', 'Change Test to Setpoint.'),
    set('Setpoint', 5, 'Set Setpoint to 5. For a roller, that is rotations per second.'),
    run('Hold the bumper until it is up to speed, then let go.', 3.2),
    off(),
  ] },
  home: { axis: 'PIVOT', startAt: 0.35, steps: [
    look('Position', 'The robot just turned on. Position says 0, but the arm is not level. The robot has no idea where it is.'),
    press('Home', 'Press Auto home. Home armed turns green, and nothing moves yet.'),
    run('Enable, then hold the left bumper. The arm drives into the lower hard stop. Keep holding until it says Homed.', 7, (s) => s.referenced),
    look('Position', 'Position is now -1.2, which is the angle of that hard stop. It matches the real arm.'),
    look('Referenced', 'Position set is green, so tests can run.'),
    run('Hold the bumper to jog up. Position follows the arm.', 2.5),
    off(),
  ] },
  reference: { axis: 'PIVOT', startAt: 0.35, steps: [
    look('Position', 'Same start: Position says 0, but the arm is not level.'),
    drag(-1.2, 'Drag the arm down onto its lower hard stop, the way you would push a real one by hand.'),
    press('SetReference', 'Press Set reference here. This says "the arm is at the reference right now".'),
    look('Position', 'Position is now -1.2, and it matches the real arm.'),
    run('Enable and hold the left bumper to check it. Position should go up as the arm goes up.', 2.5),
    off(),
  ] },
  stops: { axis: 'PIVOT', startAt: 0.35, realRatio: 48, steps: [
    drag(-1.2, 'Drag the arm onto its lower hard stop.'),
    press('SetLowerStop', 'Press Set lower stop. Position becomes -1.2.'),
    drag(1.4, 'Now drag the arm all the way to its upper hard stop.'),
    look('Position', 'The arm is at 1.4, but Position does not say 1.4. Something is wrong.'),
    press('SetUpperStop', 'Press Set upper stop to compare the two.'),
    look('SettingsStatus', 'Settings status says the gear ratio in the code is wrong, and what to try instead.'),
    look('Referenced', 'Position set turned red, so nothing can run until you fix the ratio and set the position again.'),
  ] },
  dashboard: { axis: 'PIVOT', steps: [
    look('NextRun', 'Look at Next run. It says what the bumper will do before you press it.'),
    run('Enable, then hold the left bumper. The run is refused, because the robot does not know where the arm is.', 0.9, (s) => s.refused || s.referenced),
    look('Status', 'Run status says why.'),
    ...home,
    look('Referenced', 'Position set is green, so tests can run now.'),
    set('Volts', 9, 'Set Test volts to 9. That is above the limit.'),
    look('NextRun', 'Next run says it is blocked.'),
    set('Volts', 1.5, 'Set Test volts to 1.5.'),
    set('Test', 'Step', 'Change Test to Step.'),
    run('Hold the bumper and keep holding. The run stops itself before the end of travel.', 7),
    off(),
  ] },
  tune: { axis: 'PIVOT', zeroGains: true, steps: [
    ...home,
    set('Test', 'Ramp', 'Run 1 of 4. Change Test to Ramp.'),
    set('Volts', 3, 'Set Test volts to 3.'),
    pass('RAMP+', 'Hold the bumper until the run stops itself.'),
    set('Volts', -3, 'Run 2. Set Test volts to -3 to go in reverse.'),
    pass('RAMP-', 'Hold until it stops itself.'),
    set('Test', 'Step', 'Run 3. Change Test to Step.'),
    set('Volts', 2, 'Set Test volts to 2.'),
    pass('STEP+', 'Hold until it stops itself.'),
    set('Volts', -2, 'Run 4. Set Test volts to -2.'),
    pass('STEP-', 'Hold until it stops itself.'),
    off('Disable. The robot works out the gains when you do.'),
    look('Fit', 'On the Bench Gains tab, look at Fit quality. R² close to 1 is a good fit.'),
    press('UseFittedGains', 'Press Use fitted gains.'),
    set('Test', 'Setpoint', 'Back on the Bench tab, change Test to Setpoint.'),
    set('Setpoint', 0.5, 'Set Setpoint to 0.5.'),
    run('Enable and hold the bumper. It may stop a little short.', 2.6),
    set('Gains/kP', 8, 'On the Bench Gains tab, set kP to 8.'),
    run('Hold the bumper again. It should get closer to 0.5.', 2),
    look('GainsJava', 'This is the line to paste into your code to keep the gains.'),
  ] },
}
