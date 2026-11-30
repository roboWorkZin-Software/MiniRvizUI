import react from '@vitejs/plugin-react'
import { defineConfig } from 'vite'
import { mappingProcessManagerPlugin } from './server/mappingProcessManager.js'

// https://vite.dev/config/
export default defineConfig({
  plugins: [react(), mappingProcessManagerPlugin()],
})
