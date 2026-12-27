<script setup>
import { computed, ref } from 'vue'

const props = defineProps({
  axis: { type: String, required: true },
  limits: { type: Object, required: true },
  x: { type: Number, required: true }, // position in mechanism units
  goal: { type: Number, default: null },
  movable: Boolean, // can be dragged by hand
  hint: Boolean,
})
const emit = defineEmits(['move'])

const svg = ref(null)
const grabbed = { offset: null } // offset between the pointer and the mechanism
function pointerAt(event) {
  const p = new DOMPoint(event.clientX, event.clientY).matrixTransform(svg.value.getScreenCTM().inverse())
  return props.axis === 'PIVOT' ? Math.atan2(112 - p.y, p.x - 130) : (206 - p.y) / 100
}
function down(event) {
  if (!props.movable) return
  event.currentTarget.setPointerCapture(event.pointerId)
  grabbed.offset = props.x - pointerAt(event)
}
function drag(event) {
  if (grabbed.offset === null || !props.movable) return
  const to = pointerAt(event) + grabbed.offset
  // Past straight up or down the angle wraps around; ignore that jump.
  if (Math.abs(to - props.x) < 2) emit('move', to)
}
function nudge(event) {
  const way = { ArrowUp: 1, ArrowRight: 1, ArrowDown: -1, ArrowLeft: -1 }[event.key]
  if (!way || !props.movable) return
  event.preventDefault()
  emit('move', props.x + way * 0.05)
}
const deg = (rad) => (-rad * 180) / Math.PI
const Y = (m) => 206 - m * 100 // elevator height in the drawing
const arc = computed(() => {
  const { lower, upper } = props.limits
  const p = (a, r) => `${(130 + r * Math.cos(a)).toFixed(1)} ${(112 - r * Math.sin(a)).toFixed(1)}`
  return { path: `M${p(lower, 118)}A118 118 0 0 0 ${p(upper, 118)}`, lower, upper }
})
</script>

<template>
  <svg ref="svg" class="mech" viewBox="0 0 320 260" role="img" :aria-label="`${axis.toLowerCase()} drawing`">
    <g v-if="axis === 'ELEVATOR'">
      <g class="scale">
        <g v-for="m in [0, 0.5, 1, 1.5]" :key="m"><path :d="`M232 ${Y(m)}h14`" /><text x="252" :y="Y(m) + 4">{{ m.toFixed(1) }} m</text></g>
      </g>
      <path class="frame" d="M106 22v206M206 22v206" />
      <path class="frame thin" d="M106 24h100" />
      <path class="belt" d="M156 26v198" />
      <path class="stop" d="M112 219h20M180 219h20M112 31h20M180 31h20" />
      <path v-if="goal !== null" class="goal" :d="`M76 ${Y(goal)}h160`" />
      <g :transform="`translate(0 ${Y(x)})`" class="grip" :class="{ movable, hint }" :tabindex="movable ? 0 : -1" role="slider" aria-label="Move by hand"
        :aria-valuenow="x.toFixed(2)" :aria-valuemin="limits.lower" :aria-valuemax="limits.upper" :aria-disabled="!movable"
        @pointerdown="down" @pointermove="drag" @pointerup="grabbed.offset = null" @pointercancel="grabbed.offset = null" @keydown="nudge">
        <rect class="part" x="98" y="-13" width="116" height="26" rx="3" />
        <path class="part" d="M98-7H42v9h56z" />
        <circle class="hole" cx="118" cy="0" r="4" /><circle class="hole" cx="194" cy="0" r="4" /><circle class="hole" cx="156" cy="0" r="6" />
      </g>
      <path class="base" d="M70 236h172" />
    </g>

    <g v-else-if="axis === 'PIVOT'">
      <path class="travel" :d="arc.path" />
      <path class="scaleline" d="M130 112h134" />
      <text class="label" x="268" y="116">0°</text>
      <text v-for="a in [arc.lower, arc.upper]" :key="`t${a}`" class="label" :x="a > 0 ? 182 : 132 + 134 * Math.cos(a)" :y="a > 0 ? 18 : 116 - 134 * Math.sin(a)">{{ Math.round(a * 180 / Math.PI) }}°</text>
      <path class="frame" d="M130 112v122" />
      <path class="base" d="M56 236h100" />
      <g v-for="a in [arc.lower, arc.upper]" :key="a" :transform="`rotate(${deg(a)} 130 112)`">
        <path class="stop" :d="a < 0 ? 'M196 128h30' : 'M196 96h30'" />
      </g>
      <g v-if="goal !== null" :transform="`rotate(${deg(goal)} 130 112)`"><path class="goal" d="M130 112h118" /></g>
      <g :transform="`rotate(${deg(x)} 130 112)`" class="grip" :class="{ movable, hint }" :tabindex="movable ? 0 : -1" role="slider" aria-label="Move by hand"
        :aria-valuenow="x.toFixed(2)" :aria-valuemin="limits.lower" :aria-valuemax="limits.upper" :aria-disabled="!movable"
        @pointerdown="down" @pointermove="drag" @pointerup="grabbed.offset = null" @pointercancel="grabbed.offset = null" @keydown="nudge">
        <path class="part" d="M122 101h92l18 6v10l-18 6h-92z" />
        <circle class="hole" cx="162" cy="112" r="5" /><circle class="hole" cx="182" cy="112" r="4" /><circle class="hole" cx="200" cy="112" r="3" />
      </g>
      <circle class="hub" cx="130" cy="112" r="17" /><circle class="hole" cx="130" cy="112" r="5" />
    </g>

    <g v-else>
      <path class="belt" d="M67 162 110 88M87 198 172 202" />
      <path class="base" d="M50 236h220" />
      <path class="frame" d="M88 178v56M176 126v108" />
      <g :transform="`rotate(${(x * 360) % 360} 176 126)`">
        <circle class="part" cx="176" cy="126" r="76" />
        <circle class="hole" v-for="i in 6" :key="i" :cx="176 + 44 * Math.cos(i * Math.PI / 3)" :cy="126 + 44 * Math.sin(i * Math.PI / 3)" r="13" />
        <path class="mark" d="M176 50v20" />
      </g>
      <circle class="hub" cx="176" cy="126" r="17" />
      <g :transform="`rotate(${(x * 1080) % 360} 88 174)`">
        <circle class="hub" cx="88" cy="174" r="24" /><path class="mark" d="M88 151v12" />
      </g>
      <circle class="hole" cx="176" cy="126" r="5" /><circle class="hole" cx="88" cy="174" r="4" />
    </g>
  </svg>
</template>
