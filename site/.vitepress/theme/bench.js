// A JavaScript copy of bench mode for the interactive docs. It follows MechanismBench,
// MechanismIOSim, ProfiledReference and MechanismCharacterization in the robot code, so the
// messages, stops and motion match the simulator. If those change, change this too.

export const DT = 0.02

const PROFILES = {
  ELEVATOR: {
    units: 'm', bounded: true, reference: 0, margin: 0.05, homing: -0.5,
    limits: { lower: 0, upper: 1.5, speed: 1.8, accel: 4, volts: 6, amps: 40, seconds: 6 },
    gains: { kP: 2.4, kI: 0, kD: 0.2, kS: 0.2, kV: 1, kA: 0.15, kG: 0.7 },
  },
  PIVOT: {
    units: 'rad', bounded: true, ratio: 60, reference: -1.2, margin: 0.05, homing: -1,
    limits: { lower: -1.2, upper: 1.4, speed: 3, accel: 6, volts: 6, amps: 40, seconds: 6 },
    gains: { kP: 2.4, kI: 0, kD: 0.2, kS: 0.2, kV: 1, kA: 0.15, kG: 0.6 },
  },
  ROLLER: {
    units: 'rot', bounded: false, reference: 0, margin: 0, homing: null,
    limits: { lower: 0, upper: 0, speed: 25, accel: 60, volts: 6, amps: 40, seconds: 6 },
    gains: { kP: 0.33, kI: 0, kD: 0, kS: 0.2, kV: 1, kA: 0.15, kG: 0 },
  },
}
const ZERO = { kP: 0, kI: 0, kD: 0, kS: 0, kV: 0, kA: 0, kG: 0 }
const STALL_AMPS = 366
const PASSES = ['RAMP+', 'RAMP-', 'STEP+', 'STEP-']

const clamp = (v, lo, hi) => Math.min(hi, Math.max(lo, v))
/** A double the way Java prints it. */
const java = (v) => (Number.isInteger(v) ? v.toFixed(1) : String(v))
const G = ['kP', 'kI', 'kD', 'kS', 'kV', 'kA', 'kG']
const L = { Lower: 'lower', Upper: 'upper', Speed: 'speed', Acceleration: 'accel', Volts: 'volts', Amps: 'amps', Seconds: 'seconds' }

export class BenchSim {
  constructor(axis, { profile, zeroGains = false, startAt, realRatio } = {}) {
    this.axis = axis
    this.profile = { ...PROFILES[axis], ...profile }
    const p = this.profile
    this.plant = p.gains
    this.limits = { ...p.limits }
    this.gains = zeroGains ? { ...ZERO } : { ...p.gains }
    // What the dashboard fields hold. Keys are topics under /Tunables/Bench/.
    this.field = { Test: 'Jog', Volts: 1, RampVoltsPerSecond: 1, Setpoint: p.reference }
    for (const k of G) this.field[`Gains/${k}`] = this.gains[k]
    for (const k in L) this.field[`Limits/${k}`] = p.limits[L[k]]
    this.limitsChanged = false
    this.refused = false
    this.x = startAt ?? p.reference // where it really is; `position` is what the encoder says
    this.v = 0
    this.volts = 0
    // A profile with the wrong gear ratio makes the encoder read every distance by this factor.
    this.scale = realRatio ? realRatio / p.ratio : 1
    this.offset = p.bounded ? this.x : 0
    this.enabled = false
    this.bumper = false
    this.armed = false
    this.active = false
    this.referenced = false
    this.homeArmed = false
    this.status = 'Set up the test while disabled'
    this.settings = ''
    this.setup = null
    this.runs = {}
    this.fit = { gains: null, summary: '0/4 runs collected' }
    this.t = 0
    this.neutral()
  }

  get position() { return (this.x - this.offset) * this.scale }

  /** Declares that the mechanism is at `position` right now. */
  reference(position) { this.offset = this.x - position / this.scale }
  get closedLoop() { return this.motor?.setpoint !== undefined }

  neutral() { this.motor = null; this.ref = null; this.integral = 0 }

  /** Someone moves the mechanism by hand. Only possible while disabled. */
  push(x) {
    if (this.enabled) return
    this.x = clamp(x, this.profile.limits.lower, this.profile.limits.upper)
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
    const p = this.profile
    const hard = p.limits
    const next = Object.fromEntries(Object.entries(L).map(([k, v]) => [v, this.field[`Limits/${k}`]]))
    if (!p.bounded) next.lower = next.upper = 0
    const ok = ['speed', 'accel', 'volts', 'amps', 'seconds'].every((k) => next[k] > 0 && next[k] <= hard[k]) &&
      (!p.bounded || (next.lower >= hard.lower && next.upper <= hard.upper && next.upper - next.lower > 2 * p.margin))
    if (!ok) {
      this.settings = `Limits must stay inside the verified profile: ${this.showLimits(hard)}`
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
    const p = this.profile
    if (name === 'Home') {
      if (p.homing == null) {
        this.settings = 'Auto home needs MechanismProfile.Homing in the profile, at the reference hard stop'
        return
      }
      this.homeArmed = !this.homeArmed
      this.settings = this.homeArmed
        ? 'Auto home armed: enable Utility and hold the left bumper'
        : 'Auto home cancelled; the next hold runs the selected test'
    } else if (name === 'SetReference') {
      if (this.enabled) { this.settings = 'Disable before setting the reference'; return }
      if (!p.bounded) { this.settings = 'A roller has no position reference'; return }
      this.reference(p.reference)
      this.referenced = true
      this.rememberStop(p.reference)
      this.settings = `Reference set: position is now ${java(p.reference)} ${p.units}`
    } else if (name === 'SetLowerStop') this.setStop(p.limits.lower)
    else if (name === 'SetUpperStop') this.setStop(p.limits.upper)
    else if (name === 'UseFittedGains') {
      if (!this.fit.gains) { this.settings = `No fitted gains yet: ${this.fit.summary}`; return }
      for (const k of G) this.field[`Gains/${k}`] = this.fit.gains[k]
      this.applyGains()
    } else if (name === 'ClearRuns') {
      this.clearRuns()
      this.settings = 'Characterization runs cleared'
    }
  }

  setStop(stop) {
    const p = this.profile
    if (this.enabled) { this.settings = 'Disable before setting the reference'; return }
    if (!p.bounded) { this.settings = 'A roller has no position reference'; return }
    const from = this.knownStop
    const check = this.referenced && from != null && from !== stop
    let ok = `Reference set: position is now ${java(stop)} ${p.units}`
    if (check) {
      const scale = (this.position - from) / (stop - from)
      const travel = `${Math.abs(this.position - from).toFixed(3)} of ${Math.abs(stop - from).toFixed(3)} ${p.units} travel`
      if (Math.abs(scale) < 0.02) {
        this.settings = 'Position has not changed since the other stop. Move to this stop first'
        return
      }
      if (Math.abs(scale - 1) > 0.02) {
        this.referenced = false
        this.settings = scale < 0
          ? 'Wrong direction: position moved away from this stop. Flip clockwisePositive'
          : `Wrong gear ratio: measured ${travel}` +
            (p.ratio ? `. Try ${(p.ratio * scale).toPrecision(4)} instead of ${p.ratio.toPrecision(4)}` : '')
        return
      }
      ok = `Gear ratio OK: measured ${travel}`
    }
    this.reference(stop)
    this.referenced = true
    this.rememberStop(stop)
    this.settings = ok
  }

  rememberStop(position) {
    const { lower, upper } = this.profile.limits
    this.knownStop = position === lower || position === upper ? position : null
  }

  next() {
    if (this.homeArmed) return { action: 'Home', target: this.profile.homing }
    const { Test, Volts, RampVoltsPerSecond, Setpoint } = this.field
    if (Test === 'Setpoint') return { action: Test, target: Setpoint }
    return { action: Test, target: Volts, rate: RampVoltsPerSecond }
  }

  describe({ action, target, rate }) {
    const { units, bounded } = this.profile
    switch (action) {
      case 'Jog': return `Jog at ${target.toFixed(2)} V`
      case 'Step': return `Step to ${target.toFixed(2)} V`
      case 'Ramp': return `Ramp at ${rate.toFixed(2)} V/s up to ${target.toFixed(2)} V`
      case 'Setpoint': return `Setpoint ${target.toFixed(3)} ${bounded ? units : units + '/s'}`
      default: return `Auto home at ${target.toFixed(2)} V`
    }
  }

  problem({ action, target, rate }) {
    const { gains, limits: l, profile: p } = this
    if (action === 'Setpoint') {
      if (!(gains.kP > 0 || gains.kV > 0)) {
        return 'Set kP or kV before a setpoint test (Use fitted gains after characterizing)'
      }
      if (p.bounded && !(target > l.lower + p.margin && target < l.upper - p.margin)) {
        return `Setpoint must be between ${(l.lower + p.margin).toFixed(3)} and ${(l.upper - p.margin).toFixed(3)} ${p.units}`
      }
      if (!p.bounded && Math.abs(target) > l.speed * 0.9) {
        return `Setpoint must be within ±${(l.speed * 0.9).toFixed(3)} ${p.units}/s (90% of the speed limit)`
      }
    } else if (action === 'Home') {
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
    const { setup, limits: l, profile: p } = this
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
    const travel = p.bounded &&
      ((Math.max(direction, this.v) > 0 && this.position >= l.upper - p.margin) ||
        (Math.min(direction, this.v) < 0 && this.position <= l.lower + p.margin))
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
    const p = this.profile
    const why = this.problem(n)
    if (why) { this.status = why; return false }
    if (n.action === 'Home') {
      this.referenced = false
      const span = p.limits.upper - p.limits.lower
      this.reference(n.target < 0 ? p.limits.upper + span : p.limits.lower - span)
      this.still = null
    } else if (p.bounded && !this.referenced) {
      this.status = 'Set the position reference or press Auto home first'
      return false
    } else if (p.bounded && (this.position < this.limits.lower - 1e-9 || this.position > this.limits.upper + 1e-9)) {
      this.status = 'Measured position is outside the session bounds'
      return false
    }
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

  home(elapsed) {
    const p = this.profile
    if (Math.abs(this.v) > this.limits.speed) return this.stop('Speed limit reached while homing; lower the homing voltage')
    if (elapsed >= this.limits.seconds) return this.stop('Homing timed out before reaching the stop')
    const still = elapsed >= 0.2 && Math.abs(this.v) <= Math.max(1e-3, p.limits.speed * 0.02)
    if (!still) this.still = null
    else this.still ??= this.t
    if (still && this.t - this.still >= 0.25) {
      this.reference(p.reference)
      this.referenced = true
      this.rememberStop(p.reference)
      this.homeArmed = false
      return this.stop(`Homed at ${java(p.reference)} ${p.units}`)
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
    const { limits: l, profile: p } = this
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
    const { motor, limits: l, plant, profile: p } = this
    if (!motor) { this.volts = 0; this.v = 0; return }
    let volts = motor.volts
    if (motor.setpoint !== undefined) {
      const a = this.profileStep(motor.setpoint)
      const g = this.gains
      const error = p.bounded ? this.ref.x - this.position : this.ref.v - this.v
      this.integral += error * DT
      volts = this.feedforward(g, this.ref.x, this.ref.v, a) + g.kP * error + g.kI * this.integral +
        (p.bounded ? g.kD * (this.ref.v - this.v) : 0)
    }
    this.volts = volts = clamp(volts, -l.volts, l.volts)
    const max = l.amps / (STALL_AMPS / 12)
    const dt = DT / 20
    for (let i = 0; i < 20; i++) {
      const emf = plant.kV * this.v
      const gravity = this.axis === 'PIVOT' ? plant.kG * Math.cos(this.x) : this.axis === 'ELEVATOR' ? plant.kG : 0
      const drive = emf + clamp(volts - emf, -max, max) - gravity
      if (this.v === 0 && Math.abs(drive) <= plant.kS) continue
      const dir = Math.sign(this.v !== 0 ? this.v : drive)
      const steady = (drive - plant.kS * dir) / plant.kV
      let next = steady + (this.v - steady) * Math.exp((-dt * plant.kV) / plant.kA)
      if (this.v !== 0 && Math.sign(next) !== Math.sign(this.v)) next = 0
      this.x += 0.5 * (this.v + next) * dt
      this.v = next
      if (p.bounded) {
        const c = clamp(this.x, p.limits.lower, p.limits.upper)
        if (c !== this.x) this.v = 0
        this.x = c
      }
    }
  }

  // --- Characterization ---
  characterize() {
    const got = Object.keys(this.runs).length
    if (got < 4) return { gains: null, summary: `${got}/4 runs collected` }
    const { bounded } = this.profile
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
    const { units: u, bounded } = this.profile
    const motion = `speed ${java(l.speed)} ${u}/s, accel ${java(l.accel)} ${u}/s², ${java(l.volts)} V, ${java(l.amps)} A, ${java(l.seconds)} s`
    return bounded ? `travel ${java(l.lower)} to ${java(l.upper)} ${u}, ${motion}` : motion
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
      case 'Referenced': return !this.profile.bounded || this.referenced
      case 'Position': return this.position
      case 'Velocity': return this.v * this.scale
      case 'AppliedVolts': return this.volts
      case 'Fit': return this.fit.summary
      case 'CandidatePIDF': return this.fit.gains ? this.showGains(this.fit.gains) : ''
      case 'GainsJava': return `new MechanismProfile.Gains(${G.map((k) => this.gains[k].toPrecision(6)).join(', ')})`
      case 'TalonVoltageSlot': {
        const r = this.axis === 'PIVOT' ? 2 * Math.PI : 1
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
