import { defineConfig } from 'vitepress'

const repo = 'https://github.com/FRC1466/2027RobotTemplate'

export default defineConfig({
  title: 'Bench mode',
  description: 'Test and tune one FRC mechanism on its own, live from Elastic. Team 1466.',
  base: '/2027RobotTemplate/',
  cleanUrls: true,
  vite: { server: { fs: { allow: ['..'] } } },
  themeConfig: {
    search: { provider: 'local' },
    socialLinks: [{ icon: 'github', link: repo }],
    editLink: { pattern: `${repo}/edit/wpilib-2027-beta/site/:path`, text: 'Edit this page' },
    sidebar: [
      { text: 'Getting started', items: [
        { text: 'Overview', link: '/' },
        { text: 'Start in the simulator', link: '/start' },
        { text: 'The Elastic dashboard', link: '/dashboard' },
        { text: 'Home and Set reference', link: '/position' },
      ] },
      { text: 'Mechanisms', items: [
        { text: 'Elevator', link: '/elevator' },
        { text: 'Pivot', link: '/pivot' },
        { text: 'Roller', link: '/roller' },
      ] },
      { text: 'Real robot', items: [
        { text: 'Set up real hardware', link: '/hardware' },
        { text: 'Characterize and tune', link: '/tune' },
      ] },
      { text: 'Reference', items: [
        { text: 'Messages and fixes', link: '/messages' },
        { text: 'Profile fields', link: '/profile' },
      ] },
    ],
  },
})
