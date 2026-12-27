<script setup>
// An editable dashboard value. It keeps what you are typing until you press Enter or leave it.
import { ref, watch } from 'vue'

const props = defineProps({ label: String, value: [Number, String], options: Array })
const emit = defineEmits(['commit'])
const show = (v) => (typeof v === 'number' ? (Number.isInteger(v) ? v.toFixed(1) : String(+v.toFixed(4))) : v)
const text = ref(show(props.value))
const editing = ref(false)
watch(() => props.value, (v) => { if (!editing.value) text.value = show(v) })

function commit() {
  editing.value = false
  const n = Number(text.value.replace('−', '-'))
  if (text.value.trim() && Number.isFinite(n) && text.value !== show(props.value)) emit('commit', n)
  else text.value = show(props.value)
}
</script>

<template>
  <select v-if="options" :value="value" :aria-label="label" @change="emit('commit', $event.target.value)">
    <option v-for="o in options" :key="o">{{ o }}</option>
  </select>
  <input v-else v-model="text" type="text" autocomplete="off" :aria-label="label"
    @focus="editing = true; $event.target.select()" @blur="commit" @keydown.enter="$event.target.blur()">
</template>
