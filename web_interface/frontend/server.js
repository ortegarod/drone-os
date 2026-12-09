const express = require('express');
const { createProxyMiddleware } = require('http-proxy-middleware');
const path = require('path');
const { createAuthMiddleware } = require('./auth.mjs');

function createApp(options = {}) {
  const app = express();
  const fleetTarget = options.fleetTarget || process.env.FLEET_API_TARGET || 'http://127.0.0.1:8090';
  const cameraTarget = options.cameraTarget || process.env.CAMERA_PROXY_TARGET || 'http://127.0.0.1:8080';

  // Auto-login (allowed peer CIDRs only), session cookie endpoints, and /camera auth gate
  app.use(createAuthMiddleware({
    env: options.env,
    logger: options.logger,
  }));

  // Proxy API requests — use pathFilter (http-proxy-middleware v3)
  // In Express 5 + HPM v3, app.use() strips the mount path before forwarding.
  // Using app.use('/') with pathFilter preserves the full original URL.

  // Fleet API: all drone state and commands (HTTP + the telemetry WebSocket)
  const fleetApi = createProxyMiddleware({
    target: fleetTarget,
    changeOrigin: true,
    pathFilter: '/api/v1',
    ws: true,
  });
  app.use('/', fleetApi);

  // Dispatch and other plugins are reached through the fleet API (/api/v1/plugins/<id>/...).

  // Camera streams (MJPEG) from the camera proxy, gated by session cookie above
  app.use('/', createProxyMiddleware({
    target: cameraTarget,
    changeOrigin: true,
    pathFilter: '/camera',
    pathRewrite: { '^/camera': '' },
  }));

  // Serve static production build
  app.use(express.static(path.join(__dirname, 'dist')));

  // SPA fallback - MUST be last
  app.get('/{*path}', (_req, res) => {
    res.sendFile(path.join(__dirname, 'dist', 'index.html'));
  });

  return { app, fleetApi };
}

if (require.main === module) {
  const { app, fleetApi } = createApp();
  const server = app.listen(3000, '0.0.0.0', () => {
    console.log('DroneOS frontend serving on :3000 (production build)');
  });
  server.on('upgrade', fleetApi.upgrade);
}

module.exports = { createApp };
