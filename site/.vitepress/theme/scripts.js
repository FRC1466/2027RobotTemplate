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

const stopped = (s) => s.status.startsWith('Stopped moving')
const lowerStop = press('SetLowerStop', 'It is resting on its lower stop, so press Set lower stop. That sets the position.')
const pass = (name, say) => run(say, 7, (s) => s.runs[name])

export const SCRIPTS = {
  elevator: { axis: 'ELEVATOR', steps: [
    set('Stops/Upper', 1.5, 'Set Upper stop to 1.5. That is how high the top is in meters. The bottom is 0.'),
    press('SetLowerStop', 'The carriage is resting at the bottom. Press Set lower stop.'),
    set('Volts', 2, 'Set Test volts to 2. An elevator fights gravity, so 1 V barely moves it.'),
    run('Enable, then hold the left bumper until it reaches the top and stops.', 7, stopped),
    off(),
    press('SetUpperStop', 'Press Set upper stop.'),
    look('SettingsStatus', 'It counted the motor turns between the stops, so it knows how far each turn moves the elevator.'),
    look('Position', 'Position is now 1.5 m, the same as the drawing.'),
    set('Volts', -1, 'Set Test volts to -1 to go down.'),
    run('Enable, then hold the bumper. Let go before the bottom.', 0.7),
    off(),
    look('Setup', 'This line has everything it measured. Paste it into Bench.java to keep it.'),
  ] },
  pivot: { axis: 'PIVOT', steps: [
    set('Stops/Lower', -69, 'Set Lower stop to -69. That is its angle in degrees, and level is 0.'),
    set('Stops/Upper', 80, 'Set Upper stop to 80.'),
    press('SetLowerStop', 'The arm is resting on its lower stop. Press Set lower stop.'),
    set('Volts', 2, 'Set Test volts to 2.'),
    run('Enable, then hold the left bumper. The arm pushes into the stop, because this motor is mounted backward.', 3, stopped),
    set('Volts', -2, 'You do not have to fix that. Set Test volts to -2 instead.'),
    run('Hold the bumper until the arm reaches the upper stop.', 7, (s) => stopped(s) && s.x > 1.3),
    off(),
    press('SetUpperStop', 'Press Set upper stop.'),
    look('SettingsStatus', 'It worked out the gear ratio and fixed the direction.'),
    run('Enable, then hold the bumper. Negative volts now move the arm down.', 0.9),
    off(),
    look('Setup', 'This line has everything it measured. Paste it into Bench.java to keep it.'),
  ] },
  roller: { axis: 'ROLLER', steps: [
    set('Volts', 3, 'Set Test volts to 3. A roller has no stops, so there is nothing to set up.'),
    run('Enable, then hold the left bumper to spin it.', 1.8),
    set('Volts', -3, 'Set Test volts to -3 to spin it backward.'),
    run('Hold the bumper again.', 1.8),
    set('Gains/kV', 1, 'It spun at about 3 rotations per second on 3 volts. That is about 1 volt for each, so on the Bench Gains tab set kV to 1.'),
    set('Test', 'Setpoint', 'Back on the Bench tab, change Test to Setpoint.'),
    set('Setpoint', 2, 'Set Setpoint to 2. For a roller, that is rotations per second.'),
    run('Hold the bumper until it is up to speed, then let go.', 2.5),
    off(),
  ] },
  stops: { axis: 'PIVOT', startAt: 0.35, steps: [
    look('Position', 'The robot just turned on. Position says 0, but the arm is not level. The robot has no idea where it is.'),
    set('Stops/Lower', -69, 'Set Lower stop to -69 degrees.'),
    set('Stops/Upper', 80, 'Set Upper stop to 80 degrees.'),
    drag(-69 * Math.PI / 180, 'Drag the arm down onto its lower stop.'),
    press('SetLowerStop', 'Press Set lower stop.'),
    drag(80 * Math.PI / 180, 'Now drag the arm up onto its upper stop.'),
    press('SetUpperStop', 'Press Set upper stop.'),
    look('SettingsStatus', 'It counted the motor turns between the stops and worked out the gear ratio.'),
    look('Position', 'Position is 1.396 radians, which is 80 degrees. It matches the real arm.'),
  ] },
  home: { axis: 'PIVOT', saved: true, startAt: 0.35, steps: [
    look('Position', 'The robot restarted with its travel saved in the code. Position says 0, but the arm is not level.'),
    press('Home', 'Press Auto home. Home armed turns green, and nothing moves yet.'),
    run('Enable, then hold the left bumper. The arm drives into the lower stop. Keep holding until it says Homed.', 7, (s) => s.referenced),
    look('Position', 'Position is now -1.204 radians, which is -69 degrees. It matches the real arm.'),
    run('Hold the bumper to jog up. Position follows the arm.', 2.5),
    off(),
  ] },
  dashboard: { axis: 'PIVOT', saved: true, steps: [
    look('NextRun', 'Look at Next run. It says what the bumper will do before you press it.'),
    run('Enable, then hold the left bumper. The run is refused, because the robot does not know where the arm is.', 0.9, (s) => s.refused || s.referenced),
    look('Status', 'Run status says why.'),
    off(),
    lowerStop,
    look('Referenced', 'Position set is green, so tests can run now.'),
    set('Volts', 9, 'Set Test volts to 9. That is above the limit.'),
    look('NextRun', 'Next run says it is blocked.'),
    set('Volts', 2, 'Set Test volts to 2.'),
    set('Test', 'Step', 'Change Test to Step.'),
    run('Enable, then hold the bumper and keep holding. The run stops itself before the end of travel.', 7),
    off(),
  ] },
  tune: { axis: 'PIVOT', saved: true, steps: [
    lowerStop,
    set('Test', 'Ramp', 'Run 1 of 4. Change Test to Ramp.'),
    set('Volts', 3, 'Set Test volts to 3.'),
    pass('RAMP+', 'Enable, then hold the bumper until the run stops itself.'),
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
    run('Enable and hold the bumper. It may stop a little off.', 2.6),
    set('Gains/kP', 8, 'On the Bench Gains tab, set kP to 8.'),
    run('Hold the bumper again. It should get closer to 0.5.', 2),
    look('Setup', 'The Setup line now has your gains in it. Paste it into Bench.java to keep them.'),
  ] },
}
