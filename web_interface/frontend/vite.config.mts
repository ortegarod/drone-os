import { defineConfig, type PreviewServer, type ViteDevServer } from 'vite';
import react from '@vitejs/plugin-react';
import { allowedHostnames, createOriginGuard, createWebAuth } from './auth.mjs';
import { createPluginFrameMiddleware, pluginFrameBuild } from './plugin-frame.mjs';

export default defineConfig(() => {
  const guard = createOriginGuard();
  // Same list the guard checks; never `true` (that lets any site reach the dev server by DNS rebinding)
  const allowedHosts = allowedHostnames();

  const mount = (server: ViteDevServer | PreviewServer, dev: boolean) => {
    // Same login and proxies as the production server (server.js), so tests here cover both
    const auth = createWebAuth();
    const httpServer = server.httpServer;
    // Vite's HMR listener takes only its own handshakes; every other one is checked here and
    // either refused (the guard answers and closes it) or proxied to the fleet API.
    httpServer?.on('upgrade', (req, socket, head) => {
      if (guard.upgrade(req, socket)) auth.upgrade(req, socket, head);
    });
    httpServer?.on('close', () => auth.close());
    server.middlewares.use(guard);
    server.middlewares.use(auth.middleware);
    // dev: the plugin frame is bundled on request; preview: served from dist like server.js
    server.middlewares.use(createPluginFrameMiddleware({ dev }));
  };

  return {
    plugins: [
      react(),
      pluginFrameBuild(),
      {
        name: 'droneos-auth',
        configureServer: (server) => mount(server, true),
        configurePreviewServer: (server) => mount(server, false),
      },
    ],
    build: {
      outDir: 'dist',
      emptyOutDir: true,
    },
    server: {
      host: '0.0.0.0',
      port: 3000,
      allowedHosts,
    },
    preview: {
      allowedHosts,
    },
  };
});
