import { defineConfig } from 'vite'
import react from '@vitejs/plugin-react'
const api = process.env.XIVIX_API ?? 'http://127.0.0.1:8000'
export default defineConfig({ plugins: [react()], build: { chunkSizeWarningLimit: 900 }, server: { proxy: { '/api': { target: api, ws: true } } }, preview: { proxy: { '/api': { target: api, ws: true } } } })
