import DefaultTheme from 'vitepress/theme'
import './demo.css'
import BenchDemo from './BenchDemo.vue'

export default {
  extends: DefaultTheme,
  enhanceApp({ app }) {
    app.component('BenchDemo', BenchDemo)
  },
}
