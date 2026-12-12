const express = require('express');
const path = require('path');
const { createOriginGuard, createWebAuth } = require('./auth.mjs');
const { createPluginFrameMiddleware } = require('./plugin-frame.mjs');

function createApp(options = {}) {
  const app = express();

  // Host/Origin checks and security headers on every request (pages, API, camera)
  const guard = createOriginGuard({ env: options.env, logger: options.logger });
  app.use(guard);

  // Login (session cookie, auto-login) and the fleet API (/api/v1, HTTP and WebSocket) and camera
  // (/camera) proxies, which add the session's key so the browser never holds it.
  // Plugins are reached through the fleet API (/api/v1/plugins/<id>/...).
  const auth = createWebAuth({
    env: options.env,
    logger: options.logger,
    now: options.now,
    sweepMs: options.sweepMs,
    fleetTarget: options.fleetTarget,
    cameraTarget: options.cameraTarget,
  });
  app.use(auth.middleware);

  // The sandboxed page plugin UIs run in (its own CSP; built into dist/plugin-frame by `vite build`)
  app.use(createPluginFrameMiddleware({ env: options.env || process.env }));

  // Serve static production build
  app.use(express.static(path.join(__dirname, 'dist')));

  // SPA fallback - MUST be last
  // (answered here so a missing build keeps the guard's security headers)
  app.get('/{*path}', (_req, res) => {
    res.sendFile(path.join(__dirname, 'dist', 'index.html'), (err) => {
      if (err && !res.headersSent) res.status(404).type('text/plain').send('UI not built\n');
    });
  });

  // WebSocket handshakes: same Host/Origin rules, then the fleet API proxy (telemetry, events)
  const upgrade = (req, socket, head) => {
    if (!guard.upgrade(req, socket)) return;
    if (!auth.upgrade(req, socket, head)) socket.destroy();
  };

  return { app, auth, upgrade };
}

if (require.main === module) {
  const { app, upgrade } = createApp();
  const bind = process.env.DRONEOS_WEB_BIND || '0.0.0.0';
  const server = app.listen(3000, bind, () => {
    console.log(`DroneOS frontend serving on ${bind}:3000 (production build)`);
  });
  server.on('upgrade', upgrade);
}

module.exports = { createApp };
