import react from '@vitejs/plugin-react'
import { defineConfig } from 'vite'

// https://vite.dev/config/
// `npm run dev`: the backend serves /api and /ws (start it with --dev-origin http://localhost:5173).
export default defineConfig({
  plugins: [react()],
  // two pages: the app (index.html) and the overview (overview.html, served at /overview: Overview.tsx)
  build: { rollupOptions: { input: { main: 'index.html', overview: 'overview.html' } } },
  server: {
    proxy: {
      '/api': { target: 'http://127.0.0.1:8073', changeOrigin: true },
      '/ws': { target: 'ws://127.0.0.1:8073', ws: true, changeOrigin: true },
    },
  },
})
