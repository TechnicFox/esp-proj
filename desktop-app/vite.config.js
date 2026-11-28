import { defineConfig } from 'vite'

export default defineConfig({
  root: '.',
  publicDir: 'src',
  build: {
    outDir: '../dist',
    emptyOutDir: true,
  },
  server: {
    port: 1420,
    strictPort: true,
  },
})
