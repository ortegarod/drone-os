import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';
import { createAuthMiddleware } from './auth.mjs';

export default defineConfig(() => {
  const authMiddleware = createAuthMiddleware();
  const fleetTarget = process.env.FLEET_API_TARGET || 'http://127.0.0.1:8090';
  const cameraTarget = process.env.CAMERA_PROXY_TARGET || 'http://127.0.0.1:8080';

  return {
    plugins: [
      react(),
      {
        name: 'droneos-auth',
        configureServer(server) {
          server.middlewares.use(authMiddleware);
        },
        configurePreviewServer(server) {
          server.middlewares.use(authMiddleware);
        },
      },
    ],
    build: {
      outDir: 'dist',
      emptyOutDir: true,
    },
    server: {
      host: '0.0.0.0',
      port: 3000,
      allowedHosts: true,
      proxy: {
        '/api/v1': {
          target: fleetTarget,
          changeOrigin: true,
          ws: true,
        },
        '/camera': {
          target: cameraTarget,
          changeOrigin: true,
          rewrite: (p) => p.replace(/^\/camera/, ''),
        },
      },
    },
  };
});
