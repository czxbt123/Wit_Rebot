import { defineConfig } from 'vite'

export default defineConfig({
  root: './',
  base: '/static/',
  publicDir: 'public',
  build: {
    outDir: '../static',
    emptyOutDir: true,
    rollupOptions: {
      input: {
        main: './index.html'
      }
    }
  },
  server: {
    port: 3000,
    proxy: {
      '/api': {
        target: 'http://127.0.0.1:8088',
        changeOrigin: true
      },
      '/arm_description': {
        target: 'http://127.0.0.1:8088',
        changeOrigin: true
      },
      '/description': {
        target: 'http://127.0.0.1:8088',
        changeOrigin: true
      },
      '/ws': {
        target: 'http://127.0.0.1:8088',
        ws: true
      }
    }
  }
})
