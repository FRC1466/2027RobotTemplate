// A JavaScript copy of bench mode for the interactive docs. It follows MechanismBench,
// BenchSetup, MechanismIOSim, ProfiledReference and MechanismCharacterization in the robot code, so the
// messages, stops and motion match the simulator. If those change, change this too.

export const DT = 0.02

const RAD = Math.PI / 180
// The real mechanism, which the robot is not told. `turns` is motor turns from the lower stop to
// the upper one, negative when the motor is mounted backward.
const TRUTH = {
  ELEVATOR: { units: 'm', bounded: true, lower: 0, upper: 1.5, turns: 12.5, plant: { kS: 0.2, kV: 1, kA: 0.15, kG: 0.7 } },
  PIVOT: { units: 'rad', bounded: true, lower: -69 * RAD, upper: 80 * RAD, turns: -21.7, plant: { kS: 0.2, kV: 1, kA: 0.15, kG: 0.6 } },
  ROLLER: { units: 'rot', bounded: false, lower: 0, upper: 0, turns: 8, plant: { kS: 0.2, kV: 1, kA: 0.15, kG: 0 } },
}
// The most the dashboard may ask for, per motor turn where it matters.
const FREE = 100
const CAPS = { speed: 2 * FREE, accel: 20000, volts: 12, amps: 120, seconds: 60 }
const ZERO = { kP: 0, kI: 0, kD: 0, kS: 0, kV: 0, kA: 0, kG: 0 }
const STALL_AMPS = 366
const PASSES = ['RAMP+', 'RAMP-', 'STEP+', 'STEP-']

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v))
/** A double the way Java prints it. */
const java = (v) => (Number.isInteger(v) ? v.toFixed(1) : String(v))
/** Four significant figures without trailing zeros. */
const num = (v) => String(Number(Number(v).toPrecision(4)))
const round = (v) => Number(v.toPrecision(4))
const G = ['kP', 'kI', 'kD', 'kS', 'kV', 'kA', 'kG']
const L = { Lower: 'lower', Upper: 'upper', Speed: 'speed', Acceleration: 'accel', Volts: 'volts', Amps: 'amps', Seconds: 'seconds' }

export class BenchSim {
  /** `saved` starts with the travel already in the setup line. */
  constructor(axis, { saved = false, startAt } = {}) {
    this.axis = axis
    this.truth = TRUTH[axis]
    this.plant = this.truth.plant
    const t = this.truth
    const pivot = axis === 'PIVOT'
    this.stops = t.bounded && saved ? { lower: pivot ? -69 : 0, upper: pivot ? 80 : 1.5 } : { lower: 0, upper: 0 }
    this.turns = t.bounded && saved ? t.turns : 0
    this.limits = this.startingLimits()
    this.gains = { ...ZERO }
    // What the dashboard fields hold. Keys are topics under /Tunables/Bench/.
    this.field = {
      Test: 'Jog', Volts: 1, RampVoltsPerSecond: 1, Setpoint: 0,
      'Stops/Lower': this.stops.lower, 'Stops/Upper': this.stops.upper,
    }
    for (const k of G) this.field[`Gains/${k}`] = 0
    this.showLimitFields()
    this.limitsChanged = false
    this.refused = false
    this.x = startAt ?? t.lower // where it really is; `position` is what the encoder says
    this.trueV = 0
    this.volts = 0
    this.offset = this.x * this.scale
    this.enabled = false
    this.bumper = false
    this.armed = false
    this.active = false
    this.referenced = false
    this.homeArmed = false
    this.status = 'Set up the test while disabled'
    this.settings = this.measured ? '' : 'Jog to a hard stop, disable, then press the button for that stop'
    this.setup = null
    this.runs = {}
    this.fit = { gains: null, summary: '0/4 runs collected' }
    this.t = 0
    this.neutral()
  }

  /** False until both stops of an elevator or pivot have been set. */
  get measured() { return !this.truth.bounded || this.turns !== 0 }

  stopAt(upper, stops = this.stops) {
    const v = upper ? stops.upper : stops.lower
    return this.axis === 'PIVOT' ? v * RAD : v
  }

  /** Mechanism units per motor turn. */
  get perTurn() {
    if (!this.truth.bounded) return 1 / this.truth.turns // the setup line has .gearRatio(8)
    if (!this.turns) return this.axis === 'PIVOT' ? 2 * Math.PI : 1
    return (this.stopAt(true) - this.stopAt(false)) / Math.abs(this.turns)
  }

  /** What the robot reports for each unit of real movement. Negative when it has the direction wrong. */
  get scale() {
    const t = this.truth
    if (!t.bounded) return 1
    const sign = this.turns < 0 ? -1 : 1
    return (sign * this.perTurn * t.turns) / (t.upper - t.lower)
  }

  get margin() { return this.truth.bounded && this.turns ? 0.03 * (this.stopAt(true) - this.stopAt(false)) : 0 }

  startingLimits() {
    const speed = (this.truth.bounded ? 0.22 : 0.35) * FREE * this.perTurn
    const known = this.truth.bounded && this.turns
    return {
      lower: known ? Math.ceil(this.stopAt(false) * 1000) / 1000 : 0,
      upper: known ? Math.floor(this.stopAt(true) * 1000) / 1000 : 0,
      speed: round(speed), accel: round(speed * 2), volts: 4, amps: 40, seconds: 6,
    }
  }

  showLimitFields() { for (const k in L) this.field[`Limits/${k}`] = this.limits[L[k]] }

  get position() { return this.x * this.scale - this.offset }
  get v() { return this.trueV * this.scale }

  /** Declares that the mechanism is at `position` right now. */
  reference(position) { this.offset = this.x * this.scale - position }
  get closedLoop() { return this.motor?.setpoint !== undefined }

  neutral() { this.motor = null; this.ref = null; this.integral = 0 }

  /** Someone moves the mechanism by hand. Only possible while disabled. */
  push(x) {
    if (this.enabled) return
    this.x = clamp(x, this.truth.lower, this.truth.upper)
  }

  // --- Dashboard ---
  set(name, value) {
    if (this.field[name] === value) return
    this.field[name] = value
    if (name.startsWith('Gains/')) this.applyGains()
    if (name.startsWith('Limits/')) {
      this.limitsChanged = true
      if (this.enabled) this.settings = 'Limit changes apply when disabled'
      else this.applyLimits()
    }
  }

  applyGains() {
    const next = Object.fromEntries(G.map((k) => [k, this.field[`Gains/${k}`]]))
    if (G.some((k) => k !== 'kG' && next[k] < 0) || (this.axis === 'ROLLER' && next.kG !== 0)) {
      this.settings = 'Gains must be finite with kP, kI, kD, kS, kV, kA ≥ 0 (and kG = 0 for a roller)'
      return
    }
    this.gains = next
    this.settings = `Gains applied: ${this.showGains(next)}`
  }

  applyLimits() {
    this.limitsChanged = false
    const next = Object.fromEntries(Object.entries(L).map(([k, v]) => [v, this.field[`Limits/${k}`]]))
    const k = this.perTurn
    const hard = { ...CAPS, speed: CAPS.speed * k, accel: CAPS.accel * k, lower: this.stopAt(false), upper: this.stopAt(true) }
    const travel = this.truth.bounded && this.measured
    if (!travel) next.lower = next.upper = 0
    const ok = ['speed', 'accel', 'volts', 'amps', 'seconds'].every((k) => next[k] > 0 && next[k] <= hard[k]) &&
      (!travel || (next.lower >= hard.lower && next.upper <= hard.upper && next.upper - next.lower > 2 * this.margin))
    if (!ok) {
      this.settings = `Limits must stay within ${this.showLimits(hard)}`
      return
    }
    if (Object.keys(next).some((k) => next[k] !== this.limits[k])) {
      this.clearRuns()
      this.limits = next
    }
    this.settings = 'Limits applied'
  }

  clearRuns() {
    this.runs = {}
    this.fitPending = false
    this.fit = { gains: null, summary: '0/4 runs collected' }
  }

  press(name) {
    if (name === 'Home') {
      if (!this.truth.bounded || !this.measured) {
        this.settings = this.truth.bounded ? 'Set both stops once before using Auto home' : 'A roller has no stop to home to'
        return
      }
      this.homeArmed = !this.homeArmed
      this.settings = this.homeArmed
        ? 'Auto home armed: enable Utility and hold the left bumper'
        : 'Auto home cancelled; the next hold runs the selected test'
    } else if (name === 'SetLowerStop') this.setStop(false)
    else if (name === 'SetUpperStop') this.setStop(true)
    else if (name === 'UseFittedGains') {
      if (!this.fit.gains) { this.settings = `No fitted gains yet: ${this.fit.summary}`; return }
      for (const k of G) this.field[`Gains/${k}`] = this.fit.gains[k]
      this.applyGains()
    } else if (name === 'ClearRuns') {
      this.clearRuns()
      this.settings = 'Characterization runs cleared'
    }
  }

  setStop(upper) {
    if (this.enabled) { this.settings = 'Disable before setting a stop'; return }
    if (!this.truth.bounded) { this.settings = 'A roller has no hard stops'; return }
    let turns = this.turns
    const checked = this.lastStop && this.lastStop.upper !== upper
    if (checked) {
      let moved = (this.position - this.lastStop.position) / this.perTurn
      if (Math.abs(moved) < Math.max(0.05, 0.02 * Math.abs(turns))) {
        this.settings = 'The motor has not turned since the other stop. Move to this stop first'
        return
      }
      if (!upper) moved = -moved
      if (turns < 0) moved = -moved
      if (Math.abs(moved - turns) > 0.02 * Math.abs(turns)) turns = moved
    }
    if (!turns) {
      this.lastStop = { upper, position: this.position }
      this.settings = upper
        ? 'Upper stop saved. Now jog to the lower stop and set it'
        : 'Lower stop saved. Now jog to the upper stop and set it'
      return
    }
    const next = { lower: this.field['Stops/Lower'], upper: this.field['Stops/Upper'] }
    if (next.upper <= next.lower) {
      this.settings = 'Type where both stops are, with the upper one higher, then press this again'
      return
    }
    if (this.axis === 'PIVOT' && next.upper - next.lower > 720) {
      this.settings = 'Stop positions for a pivot are in degrees, no more than 720 apart'
      return
    }
    const changed = turns !== this.turns || next.lower !== this.stops.lower || next.upper !== this.stops.upper
    if (changed) this.remeasure(next, turns)
    this.reference(this.stopAt(upper))
    this.referenced = true
    this.lastStop = { upper, position: this.stopAt(upper) }
    this.settings = changed
      ? `Travel measured: ${this.travelSummary()}. Copy the Setup line to keep it`
      : checked
        ? `Travel matches: ${this.travelSummary()}`
        : `Position set at the ${upper ? 'upper' : 'lower'} stop`
  }

  /** Switches to newly measured travel, converting the session's speeds and gains to match. */
  remeasure(stops, turns) {
    const before = this.perTurn
    const old = this.limits
    this.stops = stops
    this.turns = turns
    const k = this.perTurn / before
    const travel = this.startingLimits()
    this.limits = { ...old, lower: travel.lower, upper: travel.upper, speed: round(old.speed * k), accel: round(old.accel * k) }
    this.showLimitFields()
    for (const g of ['kP', 'kI', 'kD', 'kV', 'kA']) this.gains[g] = round(this.gains[g] / k)
    for (const g of G) this.field[`Gains/${g}`] = this.gains[g]
    this.clearRuns()
  }

  travelSummary() {
    const turns = `${num(Math.abs(this.turns))} motor turns, `
    return this.axis === 'PIVOT'
      ? `${turns}gear ratio ${num((2 * Math.PI) / this.perTurn)}:1`
      : `${turns}${num(this.perTurn)} m per turn`
  }

  setupLine() {
    let line = `${this.axis.toLowerCase()}(kraken(20))`
    if (!this.truth.bounded) line += '.gearRatio(8)'
    if (this.turns) line += `.travel(${num(this.stops.lower)}, ${num(this.stops.upper)}, ${num(this.turns)})`
    if (G.some((k) => this.gains[k])) line += `.gains(${G.map((k) => num(this.gains[k])).join(', ')})`
    return line
  }

  next() {
    if (this.homeArmed) return { action: 'Home', target: -Math.abs(this.field.Volts) }
    const { Test, Volts, RampVoltsPerSecond, Setpoint } = this.field
    if (Test === 'Setpoint') return { action: Test, target: Setpoint }
    return { action: Test, target: Volts, rate: RampVoltsPerSecond }
  }

  describe({ action, target, rate }) {
    const { units, bounded } = this.truth
    switch (action) {
      case 'Jog': return `Jog at ${target.toFixed(2)} V`
      case 'Step': return `Step to ${target.toFixed(2)} V`
      case 'Ramp': return `Ramp at ${rate.toFixed(2)} V/s up to ${target.toFixed(2)} V`
      case 'Setpoint': return `Setpoint ${target.toFixed(3)} ${bounded ? units : units + '/s'}`
      default: return `Auto home at ${target.toFixed(2)} V`
    }
  }

  problem({ action, target, rate }) {
    const { gains, limits: l, truth: p, margin } = this
    if (!this.measured && action !== 'Jog') return 'Set both stops first. Until then only Jog works'
    if (action === 'Setpoint') {
      if (!(gains.kP > 0 || gains.kV > 0)) {
        return 'Set kP or kV before a setpoint test (Use fitted gains after characterizing)'
      }
      if (p.bounded && !(target > l.lower + margin && target < l.upper - margin)) {
        return `Setpoint must be between ${(l.lower + margin).toFixed(3)} and ${(l.upper - margin).toFixed(3)} ${p.units}`
      }
      if (!p.bounded && Math.abs(target) > l.speed * 0.9) {
        return `Setpoint must be within ±${(l.speed * 0.9).toFixed(3)} ${p.units}/s (90% of the speed limit)`
      }
    } else if (action === 'Home') {
      if (!target) return 'Set a nonzero test voltage'
      if (Math.abs(target) > l.volts) return 'Homing voltage exceeds the session voltage limit'
    } else {
      if (!target) return 'Set a nonzero test voltage'
      if (Math.abs(target) > l.volts) return 'Test voltage exceeds the session voltage limit'
      if (action === 'Ramp' && !(rate > 0)) return 'Set a positive ramp rate'
    }
    return null
  }

  get nextRun() {
    const n = this.next()
    const why = this.problem(n)
    return why ? `Blocked: ${why}` : `Next bumper hold: ${this.describe(n)}`
  }

  // --- One 20 ms robot loop ---
  tick() {
    this.t += DT
    this.move()
    if (!this.enabled) {
      this.stop('Disabled')
      if (this.limitsChanged) this.applyLimits()
      if (this.fitPending) { this.fit = this.characterize(); this.fitPending = false }
      return
    }
    if (!this.bumper) { this.stop('Deadman released'); this.armed = true; return }
    if (!this.active) {
      if (!this.armed) return
      this.armed = false
      this.refused = !this.begin()
      if (this.refused) return
    }
    const { setup, limits: l, truth: p, margin } = this
    const elapsed = this.t - this.start
    if (setup.action === 'Home') return this.home(elapsed)
    if (setup.action === 'Setpoint' && this.field.Setpoint !== setup.target) {
      const moved = { action: 'Setpoint', target: this.field.Setpoint }
      const why = this.problem(moved)
      if (why) this.settings = why
      else { this.setup = moved; this.settings = `Setpoint moved to ${java(moved.target)}` }
    }
    const target = this.setup.target
    const direction = setup.action === 'Setpoint' && p.bounded ? target - this.position : target
    if (!this.measured && this.stalled(elapsed)) return this.stop('Stopped moving. If this is a hard stop, disable and set it')
    const v = Math.abs(this.v) <= l.speed * 0.02 ? 0 : this.v
    const travel = p.bounded && this.measured &&
      ((Math.max(direction, v) > 0 && this.position >= l.upper - margin) ||
        (Math.min(direction, v) < 0 && this.position <= l.lower + margin))
    const speed = Math.abs(this.v) > l.speed
    if (travel || speed || elapsed >= l.seconds) {
      return this.stop(travel ? 'Travel margin reached' : speed ? 'Speed limit reached' : 'Run time reached', true)
    }
    if (this.pass() && elapsed > 0) {
      this.samples.push({ t: elapsed, x: this.position, v: this.v, volts: this.volts })
    }
    if (setup.action === 'Setpoint') this.motor = { setpoint: target }
    else if (setup.action === 'Ramp') {
      this.motor = { volts: Math.sign(target) * Math.min(Math.abs(target), elapsed * setup.rate) }
    } else this.motor = { volts: target }
  }

  pass() {
    const { action, target } = this.setup
    if (action !== 'Ramp' && action !== 'Step') return null
    return action.toUpperCase() + (target > 0 ? '+' : '-')
  }

  begin() {
    const n = this.next()
    const why = this.problem(n)
    if (why) { this.status = why; return false }
    if (n.action === 'Home') {
      this.referenced = false
      this.lastStop = null
      this.reference(2 * this.stopAt(true) - this.stopAt(false))
    } else if (this.truth.bounded && this.measured) {
      if (!this.referenced) {
        this.status = 'Set one stop, or press Auto home, first'
        return false
      }
      if (this.position < this.limits.lower - this.margin || this.position > this.limits.upper + this.margin) {
        this.status = 'Position is outside the travel limits'
        return false
      }
    }
    this.still = null
    this.setup = n
    this.start = this.t
    this.active = true
    this.samples = []
    if (this.pass()) {
      delete this.runs[this.pass()]
      this.fit = { gains: null, summary: `${Object.keys(this.runs).length}/4 runs collected` }
    }
    this.status = `Running: ${this.describe(n)}`
    return true
  }

  /** Has it stayed still long enough to be against a stop? */
  stalled(elapsed) {
    if (elapsed < 0.2 || Math.abs(this.v) > this.limits.speed * 0.02) { this.still = null; return false }
    this.still ??= this.t
    return this.t - this.still >= 0.25
  }

  home(elapsed) {
    if (Math.abs(this.v) > this.limits.speed) return this.stop('Speed limit reached while homing; lower the homing voltage')
    if (elapsed >= this.limits.seconds) return this.stop('Homing timed out before reaching the stop')
    if (this.stalled(elapsed)) {
      this.reference(this.stopAt(false))
      this.referenced = true
      this.lastStop = { upper: false, position: this.stopAt(false) }
      this.homeArmed = false
      return this.stop('Homed at the lower stop')
    }
    this.motor = { volts: this.setup.target }
  }

  stop(reason, normal = false) {
    this.neutral()
    this.armed = false
    if (!this.active) return
    this.active = false
    this.status = reason
    if (normal && this.pass()) { this.runs[this.pass()] = this.samples; this.fitPending = true }
  }

  // --- Mechanism ---
  feedforward(g, x, v, a) {
    const gravity = this.axis === 'PIVOT' ? g.kG * Math.cos(x) : this.axis === 'ELEVATOR' ? g.kG : 0
    return g.kS * Math.sign(v) + g.kV * v + g.kA * a + gravity
  }

  profileStep(target) {
    const { limits: l, truth: p } = this
    const cruise = l.speed * 0.9
    const step = l.accel * DT
    this.ref ??= { x: p.bounded ? this.position : 0, v: this.v }
    const old = this.ref
    let v
    if (p.bounded) {
      const error = clamp(target, l.lower, l.upper) - old.x
      // Fastest speed that can still stop at the target.
      const want = Math.sign(error) * Math.min(cruise, Math.max(0, Math.sqrt(2 * l.accel * Math.abs(error) + step * step / 4) - step / 2))
      v = old.v + clamp(want - old.v, -step, step)
      if (Math.abs(error) < 1e-3 && Math.abs(v) < step) { this.ref = { x: target, v: 0 }; return 0 }
    } else v = old.v + clamp(clamp(target, -cruise, cruise) - old.v, -step, step)
    this.ref = { x: p.bounded ? old.x + ((old.v + v) / 2) * DT : 0, v }
    return (v - old.v) / DT
  }

  move() {
    const { motor, limits: l, plant, truth: p } = this
    if (!motor) { this.volts = 0; this.trueV = 0; return }
    let volts = motor.volts
    if (motor.setpoint !== undefined) {
      const a = this.profileStep(motor.setpoint)
      const g = this.gains
      const error = p.bounded ? this.ref.x - this.position : this.ref.v - this.v
      this.integral += error * DT
      volts = this.feedforward(g, this.ref.x, this.ref.v, a) + g.kP * error + g.kI * this.integral +
        (p.bounded ? g.kD * (this.ref.v - this.v) : 0)
    }
    volts = clamp(volts, -l.volts, l.volts)
    // Volts and motion on the real mechanism; a backward motor pushes the other way.
    const way = Math.sign(this.scale)
    this.volts = 0
    const max = l.amps / (STALL_AMPS / 12)
    const dt = DT / 20
    for (let i = 0; i < 20; i++) {
      const emf = plant.kV * this.trueV
      const gravity = this.axis === 'PIVOT' ? plant.kG * Math.cos(this.x) : this.axis === 'ELEVATOR' ? plant.kG : 0
      const applied = emf + clamp(volts * way - emf, -max, max)
      this.volts += (applied * way) / 20
      const drive = applied - gravity
      if (this.trueV === 0 && Math.abs(drive) <= plant.kS) continue
      const dir = Math.sign(this.trueV !== 0 ? this.trueV : drive)
      const steady = (drive - plant.kS * dir) / plant.kV
      let next = steady + (this.trueV - steady) * Math.exp((-dt * plant.kV) / plant.kA)
      if (this.trueV !== 0 && Math.sign(next) !== Math.sign(this.trueV)) next = 0
      this.x += 0.5 * (this.trueV + next) * dt
      this.trueV = next
      if (p.bounded) {
        const c = clamp(this.x, p.lower, p.upper)
        if (c !== this.x) this.trueV = 0
        this.x = c
      }
    }
  }

  // --- Characterization ---
  characterize() {
    const got = Object.keys(this.runs).length
    if (got < 4) return { gains: null, summary: `${got}/4 runs collected` }
    const { bounded } = this.truth
    const rows = []
    const y = []
    const counts = PASSES.map((pass) => {
      const s = this.runs[pass]
      const before = rows.length
      for (let i = 2; i + 2 < s.length; i++) {
        const v = s[i].v
        if ((pass.endsWith('-') ? -v : v) < Math.max(1e-4, this.limits.speed * 0.01)) continue
        let num = 0
        let den = 0
        const w = s.slice(i - 2, i + 3)
        const mt = w.reduce((a, b) => a + b.t / 5, 0)
        const mv = w.reduce((a, b) => a + b.v / 5, 0)
        for (const q of w) { num += (q.t - mt) * (q.v - mv); den += (q.t - mt) ** 2 }
        const row = [Math.sign(v), v, num / den]
        if (bounded) row.push(this.axis === 'PIVOT' ? Math.cos(s[i].x) : 1)
        rows.push(row)
        y.push(s[i].volts)
      }
      return rows.length - before
    })
    const list = `[${counts.join(', ')}]`
    if (counts.some((c) => c < 8)) return { gains: null, summary: `Too few usable samples per pass: ${list}` }
    const c = leastSquares(rows, y)
    const rss = rows.reduce((a, r, i) => a + (r.reduce((s, q, j) => s + q * c[j], 0) - y[i]) ** 2, 0)
    const mean = y.reduce((a, b) => a + b, 0) / y.length
    const r2 = 1 - rss / y.reduce((a, b) => a + (b - mean) ** 2, 0)
    const [kS, kV, kA, kG = 0] = c
    const tau = bounded ? 0.25 : Math.min(0.2, (0.75 * kA) / kV)
    const kP = bounded ? kA / (tau * tau) : Math.max(0, kA / tau - kV)
    const kD = bounded ? Math.max(0, (2 * kA) / tau - kV) : 0
    const quality = `${list} samples, RMSE ${Math.sqrt(rss / y.length).toFixed(3)} V, R² ${r2.toFixed(3)}`
    if (!(kS >= 0 && kV > 0 && kA > 0 && r2 >= 0.85)) return { gains: null, summary: `Rejected voltage model: ${quality}` }
    return { gains: { kP, kI: 0, kD, kS, kV, kA, kG }, summary: quality }
  }

  showGains(g) { return G.map((k) => `${k}=${g[k].toPrecision(6)}`).join(', ') }

  showLimits(l) {
    const { units: u, bounded } = this.truth
    const motion = `speed ${num(l.speed)} ${u}/s, accel ${num(l.accel)} ${u}/s², ${num(l.volts)} V, ${num(l.amps)} A, ${num(l.seconds)} s`
    if (!bounded) return motion
    return this.measured ? `travel ${num(l.lower)} to ${num(l.upper)} ${u}, ${motion}` : `travel not set, ${motion}`
  }

  /** What a tile on the Bench or Bench Gains tab shows, by its NetworkTables topic. */
  read(topic) {
    const key = topic.replace(/^.*\/Bench\//, '')
    if (key in this.field) return this.field[key]
    switch (key) {
      case 'Status': return this.status
      case 'SettingsStatus': return this.settings
      case 'NextRun': return this.nextRun
      case 'Target': return this.axis
      case 'Active': return this.active
      case 'HomeArmed': return this.homeArmed
      case 'Referenced': return !this.truth.bounded || this.referenced
      case 'Position': return this.position
      case 'Velocity': return this.v
      case 'AppliedVolts': return this.volts
      case 'Fit': return this.fit.summary
      case 'CandidatePIDF': return this.fit.gains ? this.showGains(this.fit.gains) : ''
      case 'Setup': return this.setupLine()
      case 'TalonVoltageSlot': {
        const r = this.axis === 'ELEVATOR' ? this.perTurn : this.axis === 'PIVOT' ? 2 * Math.PI : 1
        const scale = { kP: r, kI: r, kD: r, kS: 1, kV: r, kA: r, kG: 1 }
        return 'new Slot0Configs()' + G.map((k) => `.with${k.toUpperCase()}(${(this.gains[k] * scale[k]).toPrecision(8)})`).join('')
      }
      case 'EffectiveLimits': return this.showLimits(this.limits)
    }
    return ''
  }
}

function leastSquares(rows, y) {
  const n = rows[0].length
  const m = Array.from({ length: n }, (_, i) => [
    ...Array.from({ length: n }, (_, j) => rows.reduce((a, r) => a + r[i] * r[j], 0)),
    rows.reduce((a, r, k) => a + r[i] * y[k], 0),
  ])
  for (let i = 0; i < n; i++) {
    let p = i
    for (let r = i + 1; r < n; r++) if (Math.abs(m[r][i]) > Math.abs(m[p][i])) p = r
    ;[m[i], m[p]] = [m[p], m[i]]
    for (let r = 0; r < n; r++) {
      if (r === i) continue
      const f = m[r][i] / m[i][i]
      for (let k = i; k <= n; k++) m[r][k] -= f * m[i][k]
    }
  }
  return m.map((r, i) => r[n] / r[i])
}
