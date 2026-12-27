<script setup>
import { computed, onBeforeUnmount, onMounted, ref, shallowRef, triggerRef } from 'vue'
import layout from '../../../src/main/deploy/elastic-layout.json'
import { BenchSim, DT } from './bench.js'
import { SCRIPTS } from './scripts.js'
import Mechanism from './Mechanism.vue'

const props = defineProps({
  script: { type: String, required: true },
})

const { axis, steps, zeroGains, speed = 1 } = SCRIPTS[props.script]
const tabs = Object.fromEntries(
  ['Bench', 'Bench Gains'].map((n) => [n, layout.tabs.find((t) => t.name === n).grid_layout.containers]))
const HISTORY = 6 / DT

let clock = 0
let acted = false
const make = () => new BenchSim(axis, { zeroGains })
const sim = shallowRef(make())
const at = ref(0)
const playing = ref(false)
const pressed = ref(false)
const tab = ref('Bench')
const root = ref(null)
const screen = ref(null)
const trace = shallowRef([])

const step = computed(() => steps[at.value])
const topicOf = (w) => w.properties.topic.replace(/^.*\/Bench\//, '')
const isTile = (w) => {
  const t = step.value.tile
  if (!t) return false
  const topic = topicOf(w)
  return topic === t || topic === `Buttons/${t}`
}

function go(i) {
  at.value = i
  clock = 0
  acted = false
  pressed.value = false
  if (step.value.tile) {
    for (const [name, tiles] of Object.entries(tabs)) if (tiles.some(isTile)) tab.value = name
    follow()
  }
}

/** On a narrow screen, scroll the dashboard sideways to the tile in use. */
function follow() {
  requestAnimationFrame(() => {
    const el = screen.value
    const tile = el?.querySelector('.tile.focus')
    if (!tile || el.scrollWidth <= el.clientWidth) return
    el.scrollTo({ left: tile.offsetLeft - (el.clientWidth - tile.offsetWidth) / 2, behavior: 'smooth' })
  })
}

function restart() {
  sim.value = make()
  trace.value = []
  tab.value = 'Bench'
  go(0)
}

function tick() {
  const s = sim.value
  const { kind, tile, value, secs } = step.value
  clock += DT
  let done = false
  if (kind === 'hold') {
    s.enabled = true
    if (clock < 0.7) s.bumper = false
    else if (!acted) {
      s.bumper = true
      const over = clock > 0.8 && !s.active
      if (over || clock > 0.7 + secs) { acted = true; clock = 0; s.bumper = false }
    } else if (clock > 1.7) done = true
    if (acted && clock < 0.02) clock = 0.7
  } else if (kind === 'off') {
    s.enabled = false
    s.bumper = false
    done = clock > 1.8
  } else {
    s.enabled = false
    if (clock > 1 && !acted && kind !== 'look') {
      acted = true
      if (kind === 'set') s.set(tile.replace(/^.*\//, ''), value)
      else s.press(tile.replace(/^.*\//, ''))
    }
    pressed.value = kind === 'press' && acted && clock < 1.35
    done = clock > (kind === 'look' ? secs : 2.3)
  }
  s.tick()
  const p = s.profile
  trace.value.push({
    y: p.bounded ? s.position : s.v,
    r: s.closedLoop && s.ref ? (p.bounded ? s.ref.x : s.ref.v) : null,
    u: s.volts,
  })
  if (trace.value.length > HISTORY) trace.value.shift()
  if (done) at.value + 1 < steps.length ? go(at.value + 1) : restart()
}

let frame = 0
let last = 0
let bank = 0
let visible = false
let watcher
function loop(now) {
  frame = requestAnimationFrame(loop)
  bank = Math.min(bank + ((now - last) / 1000) * speed, 0.2)
  last = now
  if (!playing.value || !visible) { bank = 0; return }
  if (bank < DT) return
  while (bank >= DT) { tick(); bank -= DT }
  triggerRef(sim)
  triggerRef(trace)
}
onMounted(() => {
  playing.value = !matchMedia('(prefers-reduced-motion: reduce)').matches
  watcher = new IntersectionObserver(([e]) => { visible = e.isIntersecting }, { threshold: 0.1 })
  watcher.observe(root.value)
  frame = requestAnimationFrame((t) => { last = t; loop(t) })
})
onBeforeUnmount(() => { cancelAnimationFrame(frame); watcher?.disconnect() })

// --- Plot ---
const W = 300
const H = 92
const range = computed(() => {
  const { bounded, limits } = sim.value.profile
  return bounded ? [limits.lower, limits.upper] : [-7, 7]
})
const line = (key, [lo, hi]) => trace.value
  .map((p, i) => (p[key] == null || p[key] < lo - 0.1 || p[key] > hi + 0.1 ? null : `${((i + HISTORY - trace.value.length) / HISTORY * W).toFixed(1)},${(H - 4 - ((p[key] - lo) / (hi - lo)) * (H - 8)).toFixed(1)}`))
  .filter(Boolean).join(' ')
const actual = computed(() => line('y', range.value))
const wanted = computed(() => line('r', range.value))
const volts = computed(() => line('u', [-7, 7]))
const unit = computed(() => (sim.value.profile.bounded ? sim.value.profile.units : 'rot/s'))
const reading = computed(() => (sim.value.profile.bounded ? sim.value.position : sim.value.v))

const goal = computed(() => (sim.value.active && sim.value.setup.action === 'Setpoint' ? sim.value.setup.target : null))

// --- Tiles ---
const place = (w) => ({
  gridColumn: `${w.x / 128 + 1} / span ${w.width / 128}`,
  gridRow: `${w.y / 128 + 1} / span ${w.height / 128}`,
})
const show = (w) => {
  const v = sim.value.read(w.properties.topic)
  if (typeof v !== 'number') return v
  const digits = w.properties.show_submit_button || topicOf(w).includes('/') ? 4 : 3
  return Number.isInteger(v) ? v.toFixed(1) : w.properties.show_submit_button ? String(+v.toFixed(digits)) : v.toFixed(digits)
}
</script>

<template>
  <figure ref="root" class="demo" :aria-label="`Animated example: ${axis.toLowerCase()} in bench mode`">
    <div class="stage">
      <Mechanism :axis="axis" :limits="sim.profile.limits" :x="sim.x" :goal="goal" />
      <div class="plot">
        <div class="state">
          <span>Robot: <b>{{ sim.enabled ? 'enabled' : 'disabled' }}</b></span>
          <span>Left bumper: <b>{{ sim.bumper ? 'held' : 'released' }}</b></span>
        </div>
        <svg :viewBox="`0 0 ${W} ${H}`" preserveAspectRatio="none" aria-hidden="true">
          <polyline :points="volts" class="u" /><polyline :points="wanted" class="r" /><polyline :points="actual" class="y" />
        </svg>
        <div class="key">
          <span class="y">{{ sim.profile.bounded ? 'Position' : 'Speed' }} <b>{{ reading.toFixed(2) }} {{ unit }}</b></span>
          <span class="r">Setpoint</span>
          <span class="u">Volts <b>{{ sim.volts.toFixed(1) }}</b></span>
        </div>
      </div>
    </div>

    <div class="elastic">
      <div class="tabs" aria-hidden="true">
        <span v-for="(_, name) in tabs" :key="name" :class="{ open: name === tab }">{{ name }}</span>
      </div>
      <div ref="screen" class="screen" tabindex="0" role="group" aria-label="Copy of the Elastic bench tabs">
        <div class="grid">
          <div v-for="w in tabs[tab]" :key="w.title" class="tile" :style="place(w)"
            :class="{ focus: isTile(w), big: w.type === 'Large Text Display' }">
            <div class="title">{{ w.title }}</div>
            <div v-if="w.type === 'Boolean Box'" class="box" :class="{ yes: show(w) }" />
            <div v-else-if="w.type === 'Toggle Button'" class="button" :class="{ down: isTile(w) && pressed }">{{ w.title }}</div>
            <div v-else class="value"><span>{{ show(w) }}</span></div>
          </div>
        </div>
      </div>
    </div>

    <figcaption>
      <p class="say">{{ step.say }}</p>
      <span class="count">{{ at + 1 }} / {{ steps.length }}</span>
      <button type="button" @click="playing = !playing">{{ playing ? 'Pause' : 'Play' }}</button>
      <button type="button" @click="restart">Restart</button>
    </figcaption>
  </figure>
</template>
