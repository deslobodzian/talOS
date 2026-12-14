// Standalone Vite build configuration for the talOS Autonomous & Spatial Path
// Builder (`studio/auto/web/auto.html` -> `studio/auto/dist/`).
//
// Deliberately separate from `studio/vite.config.mjs` so Studio's webroot
// (`studio/dist/` and `STUDIO_STAMP.txt`) stays untouched.
import {resolve} from 'node:path';

export default {
  root: resolve('auto/web'),
  base: './',
  resolve: {
    alias: {
      '@shared': resolve('shared'),
    },
  },
  build: {
    outDir: resolve('auto/dist'),
    emptyOutDir: true,
    sourcemap: false,
    rollupOptions: {
      input: {
        auto: resolve('auto/web/auto.html'),
      },
    },
  },
  server: {
    host: '127.0.0.1',
    port: 5174,
    proxy: {
      '/api': 'http://127.0.0.1:5806',
    },
  },
};
