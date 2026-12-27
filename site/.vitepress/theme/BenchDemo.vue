<script setup>
import { computed, onBeforeUnmount, onMounted, ref, shallowRef, triggerRef } from 'vue'
import layout from '../../../src/main/deploy/elastic-layout.json'
import { BenchSim, DT } from './bench.js'
import { SCRIPTS } from './scripts.js'
import Field from './Field.vue'
import Mechanism from './Mechanism.vue'

const props = defineProps({
  script: { type: String, required: true },
})

const { axis, steps, saved, startAt } = SCRIPTS[props.script]
const tabs = Object.fromEntries(
  ['Bench', 'Bench Gains'].map((n) => [n, layout.tabs.find((t) => t.name === n).grid_layout.containers]))
const HISTORY = 6 / DT

let clock = 0
let acted = false
let ran = false
let idle = 0
const make = () => new BenchSim(axis, { saved, startAt })
const sim = shallowRef(make())
const at = ref(0)
const watching = ref(false) // "Show me" is doing the steps
const flash = ref('')
const tab = ref('Bench')
const root = ref(null)
const screen = ref(null)
const trace = shallowRef([])
let bumperHeld = false // on-screen button or keyboard
let padHeld = false // a real gamepad

const step = computed(() => steps[at.value])
const topicOf = (w) => w.properties.topic.replace(/^.*\/Bench\//, '')
const hintTile = computed(() => step.value?.tile)
const hintTab = computed(() => Object.keys(tabs).find((n) => tabs[n].some((w) => topicOf(w) === hintTile.value)))
const hintControl = computed(() => {
  if (step.value?.kind === 'off') return 'enable'
  if (step.value?.kind !== 'run') return null
  return sim.value.enabled ? 'bumper' : 'enable'
})

function go(i) {
  at.value = i
  clock = 0
  acted = false
  ran = false
  if (i >= steps.length) { watching.value = false; return }
  if (watching.value && hintTab.value) tab.value = hintTab.value
  scrollToHint()
}

/** On a narrow screen, scroll the dashboard sideways to the highlighted tile. */
function scrollToHint() {
  requestAnimationFrame(() => {
    const el = screen.value
    const tile = el?.querySelector('.tile.hint')
    if (!tile || el.scrollWidth <= el.clientWidth) return
    el.scrollTo({ left: tile.offsetLeft - (el.clientWidth - tile.offsetWidth) / 2, behavior: 'smooth' })
  })
}

function openTab(name) { takeOver(); tab.value = name; scrollToHint() }

function restart() {
  bumperHeld = false
  sim.value = make()
  trace.value = []
  tab.value = 'Bench'
  go(0)
}

function showMe() {
  if (watching.value) { takeOver(); return }
  if (at.value >= steps.length) restart()
  watching.value = true
  go(at.value)
}

// --- What the reader does ---
function takeOver() {
  if (!watching.value) return
  watching.value = false
  sim.value.bumper = false
  acted = false
}
function edit(topic, value) { takeOver(); sim.value.set(topic, value); refresh() }
function push(topic) {
  takeOver()
  click(topic)
  if (step.value?.kind === 'press' && step.value.tile === topic) acted = true
  refresh()
}
function click(topic) {
  sim.value.press(topic.replace('Buttons/', ''))
  flash.value = topic
  setTimeout(() => { flash.value = '' }, 250)
}
function moveByHand(x) { takeOver(); sim.value.push(x); refresh() }
function toggleEnable() { takeOver(); sim.value.enabled = !sim.value.enabled; refresh() }
function hold(on, event) {
  if (on) { takeOver(); event?.pointerId != null && event.currentTarget.setPointerCapture(event.pointerId) }
  bumperHeld = on
  refresh()
}
function refresh() { idle = 0; triggerRef(sim) }

/** Has the reader finished the current step? */
function finished(s) {
  const { kind, tile, value, done } = step.value
  if (kind === 'set') return s.field[tile] === value
  if (kind === 'press') return acted
  if (kind === 'off') return !s.enabled
  if (kind === 'drag') return Math.abs(s.x - value) < 0.01
  if (kind === 'run') {
    ran ||= s.active || s.refused
    return ran && !s.active && (done ? !!done(s) : !s.refused)
  }
  return false
}

/** One 20 ms step of "Show me". Returns true when the step is over. */
function perform(s) {
  const { kind, tile, value, secs } = step.value
  clock += DT
  if (kind === 'run') {
    s.enabled = true
    if (!acted) {
      s.bumper = clock > 0.7
      if ((clock > 0.8 && !s.active) || clock > 0.7 + secs) { acted = true; clock = 0 }
      return false
    }
    s.bumper = false
    return clock > 1
  }
  if (kind === 'off') { s.enabled = false; return clock > 1.5 }
  if (kind === 'look') return clock > 3.5
  if (kind === 'drag') {
    s.enabled = false
    if (clock > 1) s.push(s.x + Math.sign(value - s.x) * Math.min(Math.abs(value - s.x), 0.02))
    return clock > 1.5 && s.x === value
  }
  if (clock > 1 && !acted) {
    acted = true
    if (kind === 'set') s.set(tile, value)
    else click(tile)
  }
  return clock > 2.2
}

function tick() {
  const s = sim.value
  let over = false
  if (watching.value) over = perform(s)
  else s.bumper = bumperHeld || padHeld
  s.tick()
  const p = s.truth
  trace.value.push({
    y: p.bounded ? s.position : s.v,
    r: s.closedLoop && s.ref ? (p.bounded ? s.ref.x : s.ref.v) : null,
    u: s.volts,
  })
  if (trace.value.length > HISTORY) trace.value.shift()
  if (!watching.value && step.value) over = finished(s)
  if (over) go(at.value + 1)
}

let frame = 0
let last = 0
let bank = 0
let visible = false
let watcher
function loop(now) {
  frame = requestAnimationFrame(loop)
  bank = Math.min(bank + (now - last) / 1000, 0.2)
  last = now
  const pad = [...(navigator.getGamepads?.() ?? [])].some((g) => g?.buttons[4]?.pressed)
  if (pad && !padHeld && visible) { takeOver(); idle = 0 }
  padHeld = pad
  // Nothing moves while disabled, so stop drawing after a moment.
  if (sim.value.enabled || watching.value) idle = 0
  if (!visible || idle > 0.5) { bank = 0; return }
  if (bank < DT) return
  while (bank >= DT) { tick(); bank -= DT; idle += DT }
  triggerRef(sim)
  triggerRef(trace)
}
onMounted(() => {
  watcher = new IntersectionObserver(([e]) => {
    visible = e.isIntersecting
    if (!visible) bumperHeld = false
  }, { threshold: 0.1 })
  watcher.observe(root.value)
  frame = requestAnimationFrame((t) => { last = t; loop(t) })
})
onBeforeUnmount(() => { cancelAnimationFrame(frame); watcher?.disconnect() })

// --- Plot ---
const W = 300
const H = 92
const range = computed(() => {
  const { bounded, lower, upper } = sim.value.truth
  if (!bounded) return [-7, 7]
  if (sim.value.measured) return [lower, upper]
  const reach = (upper - lower) * Math.abs(sim.value.scale)
  return [-reach, reach]
})
const line = (key, [lo, hi]) => trace.value
  .map((p, i) => (p[key] == null || p[key] < lo - 0.1 || p[key] > hi + 0.1 ? null : `${((i + HISTORY - trace.value.length) / HISTORY * W).toFixed(1)},${(H - 4 - ((p[key] - lo) / (hi - lo)) * (H - 8)).toFixed(1)}`))
  .filter(Boolean).join(' ')
const actual = computed(() => line('y', range.value))
const wanted = computed(() => line('r', range.value))
const volts = computed(() => line('u', [-7, 7]))
const unit = computed(() => (sim.value.truth.bounded ? (sim.value.measured ? sim.value.truth.units : '(not set)') : 'rot/s'))
const reading = computed(() => (sim.value.truth.bounded ? sim.value.position : sim.value.v))

const goal = computed(() => (sim.value.active && sim.value.setup.action === 'Setpoint' ? sim.value.setup.target : null))

// --- Tiles ---
const place = (w) => ({
  gridColumn: `${w.x / 128 + 1} / span ${w.width / 128}`,
  gridRow: `${w.y / 128 + 1} / span ${w.height / 128}`,
})
const show = (w) => {
  const v = sim.value.read(w.properties.topic)
  return typeof v === 'number' ? v.toFixed(3) : v
}
const editable = (w) => w.properties.topic.startsWith('/Tunables/')
const TESTS = ['Jog', 'Step', 'Ramp', 'Setpoint']
</script>

<template>
  <figure ref="root" class="demo" :aria-label="`Interactive simulator: ${axis.toLowerCase()} in bench mode`">
    <div class="stage">
      <Mechanism :axis="axis" :limits="sim.truth" :x="sim.x" :goal="goal"
        :movable="!sim.enabled && sim.truth.bounded" :hint="step?.kind === 'drag'" @move="moveByHand" />
      <div class="plot">
        <div class="controls">
          <button type="button" :class="{ hint: hintControl === 'enable', on: sim.enabled }" :aria-pressed="sim.enabled" @click="toggleEnable">
            {{ sim.enabled ? 'Disable' : 'Enable' }}
          </button>
          <button type="button" class="bumper" :class="{ hint: hintControl === 'bumper', on: sim.bumper }" :aria-pressed="sim.bumper"
            @pointerdown="hold(true, $event)" @pointerup="hold(false)" @pointercancel="hold(false)" @blur="hold(false)" @contextmenu.prevent
            @keydown.space.prevent="!$event.repeat && hold(true)" @keyup.space.prevent="hold(false)">
            Hold left bumper
          </button>
        </div>
        <svg :viewBox="`0 0 ${W} ${H}`" preserveAspectRatio="none" aria-hidden="true">
          <polyline :points="volts" class="u" /><polyline :points="wanted" class="r" /><polyline :points="actual" class="y" />
        </svg>
        <div class="key">
          <span class="y">{{ sim.truth.bounded ? 'Position' : 'Speed' }} <b>{{ reading.toFixed(2) }} {{ unit }}</b></span>
          <span class="r">Setpoint</span>
          <span class="u">Volts <b>{{ sim.volts.toFixed(1) }}</b></span>
        </div>
      </div>
    </div>

    <div class="elastic">
      <div class="tabs">
        <button v-for="(_, name) in tabs" :key="name" type="button" :aria-pressed="name === tab"
          :class="{ open: name === tab, hint: name !== tab && name === hintTab }" @click="openTab(name)">{{ name }}</button>
      </div>
      <div ref="screen" class="screen" tabindex="0" role="group" aria-label="Elastic bench tabs">
        <div class="grid">
          <div v-for="w in tabs[tab]" :key="w.title" class="tile" :style="place(w)"
            :class="{ hint: topicOf(w) === hintTile, big: w.type === 'Large Text Display' }">
            <div class="title">{{ w.title }}</div>
            <div v-if="w.type === 'Boolean Box'" class="box" :class="{ yes: show(w) }" role="img" :aria-label="show(w) ? 'Yes' : 'No'" />
            <button v-else-if="w.type === 'Toggle Button'" type="button" class="button" :class="{ down: flash === topicOf(w) }" @click="push(topicOf(w))">{{ w.title }}</button>
            <Field v-else-if="editable(w)" :label="w.title" :value="sim.field[topicOf(w)]"
              :options="w.type === 'ComboBox Chooser' ? TESTS : undefined" @commit="edit(topicOf(w), $event)" />
            <div v-else class="value"><span>{{ show(w) }}</span></div>
          </div>
        </div>
      </div>
    </div>

    <figcaption>
      <p class="say">{{ step ? step.say : 'That is all the steps. Keep trying things, or restart.' }}</p>
      <span v-if="step" class="count">{{ at + 1 }} / {{ steps.length }}</span>
      <button v-if="step?.kind === 'look' && !watching" type="button" @click="go(at + 1)">Next</button>
      <button type="button" @click="showMe">{{ watching ? 'Stop' : 'Show me' }}</button>
      <button type="button" @click="restart">Restart</button>
    </figcaption>
  </figure>
</template>
