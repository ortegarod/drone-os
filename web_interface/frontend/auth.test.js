'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const http = require('node:http');
const os = require('node:os');
const path = require('node:path');
const { afterEach, describe, test } = require('node:test');

const cleanups = [];

/** Close a test server for good: destroy every socket it has, upgraded WebSockets included. */
function closer(server) {
  const sockets = new Set();
  server.on('connection', (s) => { sockets.add(s); s.on('close', () => sockets.delete(s)); });
  return () => new Promise((resolve) => {
    for (const s of sockets) s.destroy();
    server.close(() => resolve());
  });
}
afterEach(async () => {
  while (cleanups.length > 0) {
    const fn = cleanups.pop();
    try {
      await fn();
    } catch {
      // ignore cleanup errors
    }
  }
});

function makeTempTokensFile(tokensObj) {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'droneos-auth-test-'));
  const file = path.join(dir, 'tokens.json');
  fs.writeFileSync(file, JSON.stringify(tokensObj), { mode: 0o600 });
  cleanups.push(() => fs.rmSync(dir, { recursive: true, force: true }));
  return file;
}

async function startMockCameraUpstream() {
  const received = [];
  const server = http.createServer((req, res) => {
    received.push({ method: req.method, url: req.url, headers: { ...req.headers } });
    res.writeHead(200, { 'Content-Type': 'text/plain' });
    res.end('mjpeg-frame-ok');
  });
  const close = closer(server);
  await new Promise((resolve) => server.listen(0, '127.0.0.1', resolve));
  cleanups.push(close);
  const { port } = server.address();
  return {
    url: `http://127.0.0.1:${port}`,
    received,
  };
}

function httpRequest(baseUrl, reqPath, { method = 'GET', headers = {}, localAddress } = {}) {
  const u = new URL(reqPath, baseUrl);
  return new Promise((resolve, reject) => {
    const req = http.request(
      {
        hostname: u.hostname,
        port: u.port,
        path: u.pathname + u.search,
        method,
        headers,
        localAddress,
        agent: false,
      },
      (res) => {
        const chunks = [];
        res.on('data', (c) => chunks.push(c));
        res.on('end', () => {
          const text = Buffer.concat(chunks).toString('utf8');
          let json = null;
          try {
            json = JSON.parse(text);
          } catch {
            // non-JSON response
          }
          resolve({
            status: res.statusCode,
            headers: res.headers,
            text,
            json,
          });
        });
      }
    );
    req.on('error', reject);
    req.end();
  });
}

const ENV_KEYS = [
  'AUTO_LOGIN_OPERATOR',
  'AUTO_LOGIN_ALLOW_CIDRS',
  'AUTO_LOGIN_KEY_FILE',
  'DRONEOS_WEB_SESSIONS',
  'DRONEOS_WEB_SESSION_IDLE_S',
  'DRONEOS_WEB_SESSION_MAX_S',
  'FLEET_API_TOKENS',
  'CAMERA_PROXY_TARGET',
  'FLEET_API_TARGET',
  'DRONEOS_WEB_ORIGINS',
];

function withSavedEnv(overrides) {
  const prev = {};
  for (const k of ENV_KEYS) {
    prev[k] = process.env[k];
    if (Object.prototype.hasOwnProperty.call(overrides, k)) {
      if (overrides[k] === undefined) delete process.env[k];
      else process.env[k] = overrides[k];
    } else {
      delete process.env[k];
    }
  }
  cleanups.push(() => {
    for (const k of ENV_KEYS) {
      if (prev[k] === undefined) delete process.env[k];
      else process.env[k] = prev[k];
    }
  });
}

async function startExpressServer({ env, cameraTarget, logs }) {
  withSavedEnv({ ...env, CAMERA_PROXY_TARGET: cameraTarget });
  delete require.cache[require.resolve('./server.js')];

  const origListen = http.Server.prototype.listen;
  let legacyServer = null;
  http.Server.prototype.listen = function patchedListen(...args) {
    if (args[0] === 3000) {
      legacyServer = this;
      return origListen.call(this, 0, '127.0.0.1');
    }
    return origListen.apply(this, args);
  };

  let serverMod;
  try {
    serverMod = require('./server.js');
  } finally {
    http.Server.prototype.listen = origListen;
  }

  if (serverMod && typeof serverMod.createApp === 'function') {
    const { app, upgrade } = serverMod.createApp({
      env: process.env,
      cameraTarget,
      logger: (msg) => logs.push(msg),
    });
    const srv = await new Promise((resolve) => {
      const s = app.listen(0, '127.0.0.1', () => resolve(s));
    });
    srv.on('upgrade', upgrade);
    cleanups.push(closer(srv));
    return allowOwnOrigin(env, `http://127.0.0.1:${srv.address().port}`);
  }

  if (!legacyServer.listening) {
    await new Promise((resolve) => legacyServer.once('listening', resolve));
  }
  cleanups.push(() => new Promise((resolve) => legacyServer.close(() => resolve())));
  return `http://127.0.0.1:${legacyServer.address().port}`;
}

async function startViteServer({ env, cameraTarget }) {
  withSavedEnv({ ...env, CAMERA_PROXY_TARGET: cameraTarget });
  const { createServer } = await import('vite');
  const vite = await createServer({
    configFile: path.join(__dirname, 'vite.config.mts'),
    logLevel: 'silent',
    server: {
      host: '127.0.0.1',
      port: 0,
      strictPort: false,
      hmr: false,
    },
  });
  const close = closer(vite.httpServer);
  await vite.listen();
  cleanups.push(async () => { await close(); await vite.close(); });
  const addr = vite.httpServer.address();
  return allowOwnOrigin(env, `http://127.0.0.1:${addr.port}`);
}

// Test servers listen on a random port, so the allowed origin is set once it's known (read per request).
function allowOwnOrigin(env, baseUrl) {
  if (!Object.prototype.hasOwnProperty.call(env, 'DRONEOS_WEB_ORIGINS')) {
    process.env.DRONEOS_WEB_ORIGINS = `${baseUrl},${baseUrl.replace('127.0.0.1', 'localhost')}`;
  }
  return baseUrl;
}

// A stand-in fleet API: records every HTTP request and WebSocket handshake it receives.
// operators: {key: {operator, role}}; only keys listed there are checked (others pass, as SDK tests need).
async function startMockFleetUpstream({ operators = {}, respond } = {}) {
  const received = [];
  const upgrades = [];
  const revoked = new Set();
  const server = http.createServer((req, res) => {
    const key = String(req.headers.authorization || '').replace(/^Bearer /, '');
    const known = Object.prototype.hasOwnProperty.call(operators, key) && !revoked.has(key);
    if (req.url === '/api/v1/me') {
      res.writeHead(known ? 200 : 401, { 'Content-Type': 'application/json' });
      res.end(JSON.stringify(known ? operators[key] : { detail: 'missing or invalid token' }));
      return;
    }
    received.push({ method: req.method, url: req.url, headers: { ...req.headers } });
    if (revoked.has(key)) {
      res.writeHead(401, { 'Content-Type': 'application/json' });
      res.end(JSON.stringify({ detail: 'missing or invalid token' }));
      return;
    }
    if (respond && respond(req, res)) return;
    res.writeHead(200, { 'Content-Type': 'application/json' });
    res.end(JSON.stringify({ ok: true, path: req.url }));
  });
  const openSockets = new Set();
  server.on('upgrade', (req, socket) => {
    upgrades.push({ url: req.url, headers: { ...req.headers } });
    const accept = require('node:crypto').createHash('sha1')
      .update(req.headers['sec-websocket-key'] + '258EAFA5-E914-47DA-95CA-C5AB0DC85B11').digest('base64');
    socket.write('HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n'
      + `Sec-WebSocket-Accept: ${accept}\r\n\r\n`);
    openSockets.add(socket);
    socket.on('error', () => {});
    socket.on('close', () => openSockets.delete(socket));
  });

  const close = closer(server);
  await new Promise((resolve) => server.listen(0, '127.0.0.1', resolve));
  cleanups.push(close);
  return {
    url: `http://127.0.0.1:${server.address().port}`, received, upgrades, revoke: (k) => revoked.add(k),
  };
}

/** Open a WebSocket through the server and keep it; resolves {status, closed} (closed: when the server cuts it). */
function wsOpen(baseUrl, reqPath, headers = {}) {
  const u = new URL(reqPath, baseUrl);
  return new Promise((resolve, reject) => {
    const req = http.request({
      hostname: u.hostname, port: u.port, path: u.pathname + u.search, agent: false,
      headers: { Connection: 'Upgrade', Upgrade: 'websocket', 'Sec-WebSocket-Version': '13',
        'Sec-WebSocket-Key': 'dGhlIHNhbXBsZSBub25jZQ==', ...headers },
    });
    req.on('upgrade', (res, socket) => {
      socket.on('error', () => {});
      cleanups.push(() => socket.destroy());
      resolve({ status: res.statusCode, closed: new Promise((r) => socket.once('close', r)) });
    });
    req.on('response', (res) => { res.resume(); resolve({ status: res.statusCode, closed: Promise.resolve() }); });
    req.on('error', reject);
    req.end();
  });
}

/** Send a WebSocket handshake; resolves with the HTTP status the server answered (101 if upgraded). */
function wsHandshake(baseUrl, reqPath, headers = {}) {
  const u = new URL(reqPath, baseUrl);
  return new Promise((resolve, reject) => {
    const req = http.request({
      hostname: u.hostname,
      port: u.port,
      path: u.pathname + u.search,
      agent: false,
      headers: {
        Connection: 'Upgrade',
        Upgrade: 'websocket',
        'Sec-WebSocket-Version': '13',
        'Sec-WebSocket-Key': 'dGhlIHNhbXBsZSBub25jZQ==',
        ...headers,
      },
    });
    req.on('upgrade', (res, socket) => { socket.destroy(); resolve({ status: res.statusCode }); });
    req.on('response', (res) => { res.resume(); resolve({ status: res.statusCode, headers: res.headers }); });
    req.on('error', (e) => (e.code === 'ECONNRESET' ? resolve({ status: 0 }) : reject(e)));
    req.end();
  });
}

function cookieOf(res) {
  const sc = Array.isArray(res.headers['set-cookie']) ? res.headers['set-cookie'][0] : res.headers['set-cookie'];
  return sc ? sc.split(';')[0] : '';
}

async function loginWith(baseUrl, key) {
  const res = await httpRequest(baseUrl, '/api/session', {
    method: 'POST',
    headers: { Origin: baseUrl, Authorization: `Bearer ${key}` },
  });
  assert.equal(res.status, 200, res.text);
  return { res, cookie: cookieOf(res) };
}

function makeKeyFile(key) {
  const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'droneos-auth-test-'));
  const file = path.join(dir, 'web_auto_login_key');
  fs.writeFileSync(file, `${key}\n`, { mode: 0o600 });
  cleanups.push(() => fs.rmSync(dir, { recursive: true, force: true }));
  return file;
}

function runServerContractSuite(label, startServer) {
  describe(`${label}: login, sessions and camera`, () => {
    test('auto-login is POST only, logs the operator in with an HttpOnly cookie and never returns the key', async () => {
      const key = 'tok-auto-pilot-998877';
      const fleet = await startMockFleetUpstream({ operators: { [key]: { operator: 'pilot1', role: 'pilot' } } });
      const camera = await startMockCameraUpstream();
      const baseUrl = await startServer({
        env: { FLEET_API_TARGET: fleet.url, AUTO_LOGIN_OPERATOR: 'pilot1', AUTO_LOGIN_KEY_FILE: makeKeyFile(key) },
        cameraTarget: camera.url,
        logs: [],
      });

      const get = await httpRequest(baseUrl, '/api/auto-login');
      assert.equal(get.status, 405);
      assert.equal(get.text.includes(key), false);

      const ok = await httpRequest(baseUrl, '/api/auto-login', { method: 'POST', headers: { Origin: baseUrl } });
      assert.equal(ok.status, 200);
      assert.equal(ok.json.operator, 'pilot1');
      assert.equal(ok.json.role, 'pilot');
      assert.equal(ok.text.includes(key), false);
      assert.equal(JSON.stringify(ok.headers).includes(key), false);
      const setCookie = String(ok.headers['set-cookie']);
      assert.match(setCookie, /^droneos_session=[0-9a-f]{64};/);
      assert.match(setCookie, /HttpOnly/);
      assert.match(setCookie, /SameSite=Strict/);
      assert.match(setCookie, /Path=\//);
      assert.equal(ok.headers['cache-control'], 'no-store');

      const anon = await httpRequest(baseUrl, '/api/session');
      assert.deepEqual([anon.status, anon.json], [200, { operator: null, role: null }]);
      const me = await httpRequest(baseUrl, '/api/session', { headers: { Cookie: cookieOf(ok) } });
      assert.equal(me.status, 200);
      assert.equal(me.json.operator, 'pilot1');
      assert.ok(Date.parse(me.json.expires_at) > Date.now());
      assert.equal(me.text.includes(key), false);

      // Without an allowed Origin the login endpoints refuse (cross-site login CSRF)
      const noOrigin = await httpRequest(baseUrl, '/api/auto-login', { method: 'POST' });
      assert.equal(noOrigin.status, 403);
    });

    test('auto-login refuses admin accounts, a key of another operator, an unset operator and a peer outside the CIDRs', async () => {
      const adminKey = 'tok-auto-admin-1';
      const otherKey = 'tok-auto-other-2';
      const fleet = await startMockFleetUpstream({ operators: {
        [adminKey]: { operator: 'boss', role: 'admin' },
        [otherKey]: { operator: 'someone', role: 'pilot' },
      } });
      const camera = await startMockCameraUpstream();
      const logs = [];
      const baseUrl = await startServer({
        env: { FLEET_API_TARGET: fleet.url, AUTO_LOGIN_OPERATOR: 'boss', AUTO_LOGIN_KEY_FILE: makeKeyFile(adminKey) },
        cameraTarget: camera.url,
        logs,
      });
      const post = () => httpRequest(baseUrl, '/api/auto-login', { method: 'POST', headers: { Origin: baseUrl } });

      const admin = await post();
      assert.equal(admin.status, 403);
      assert.deepEqual(admin.json, { detail: 'auto-login refuses admin accounts' });
      assert.equal(admin.headers['set-cookie'], undefined);

      process.env.AUTO_LOGIN_OPERATOR = 'pilot1';
      process.env.AUTO_LOGIN_KEY_FILE = makeKeyFile(otherKey);
      const mismatch = await post();
      assert.equal(mismatch.status, 404);
      assert.equal(mismatch.headers['set-cookie'], undefined);

      process.env.AUTO_LOGIN_KEY_FILE = path.join(os.tmpdir(), 'no-such-auto-login-key');
      assert.equal((await post()).status, 404);

      process.env.AUTO_LOGIN_ALLOW_CIDRS = '127.0.0.1/32';
      const denied = await httpRequest(baseUrl, '/api/auto-login', {
        method: 'POST',
        localAddress: '127.0.0.2',
        headers: { Origin: baseUrl, 'X-Forwarded-For': '127.0.0.1', 'X-Real-IP': '127.0.0.1' },
      });
      assert.equal(denied.status, 404);
      assert.deepEqual(denied.json, { detail: 'auto-login off' });

      delete process.env.AUTO_LOGIN_OPERATOR;
      delete process.env.AUTO_LOGIN_ALLOW_CIDRS;
      assert.deepEqual((await post()).json, { detail: 'auto-login off' });
      for (const line of logs) {
        assert.equal(line.includes(adminKey) || line.includes(otherKey), false, line);
        assert.equal(line.includes('\n'), false);
      }
    });

    test('POST /api/session checks the key with the fleet API (accounts and plugin keys too), sets a random cookie, and rejects bad keys', async () => {
      const accountKey = 'acct-key-only-known-to-fleet-api';
      const fleet = await startMockFleetUpstream({ operators: { [accountKey]: { operator: 'alice', role: 'viewer' } } });
      const camera = await startMockCameraUpstream();
      const tokensFile = makeTempTokensFile({ 'file-key': 'pilot1' });
      const baseUrl = await startServer({
        env: { FLEET_API_TARGET: fleet.url, FLEET_API_TOKENS: tokensFile },
        cameraTarget: camera.url,
        logs: [],
      });

      const missing = await httpRequest(baseUrl, '/api/session', { method: 'POST', headers: { Origin: baseUrl } });
      assert.equal(missing.status, 401);
      assert.equal(missing.headers['set-cookie'], undefined);
      for (const bad of ['wrong-token-value', 'toString', 'file-key']) {
        const r = await httpRequest(baseUrl, '/api/session', {
          method: 'POST',
          headers: { Origin: baseUrl, Authorization: `Bearer ${bad}` },
        });
        assert.equal(r.status, 401, bad);
        assert.equal(r.headers['set-cookie'], undefined);
      }

      const { res, cookie } = await loginWith(baseUrl, accountKey);
      assert.deepEqual({ operator: res.json.operator, role: res.json.role }, { operator: 'alice', role: 'viewer' });
      const sid = cookie.split('=')[1];
      assert.match(sid, /^[0-9a-f]{64}$/);
      assert.equal(res.text.includes(accountKey), false);
      assert.equal(String(res.headers['set-cookie']).includes(accountKey), false);

      const cam = await httpRequest(baseUrl, '/camera/stream?topic=/drone1/camera', { headers: { Cookie: cookie } });
      assert.equal(cam.status, 200);
      assert.equal(camera.received.length, 1);
      assert.equal(camera.received[0].url, '/stream?topic=/drone1/camera');
      assert.equal(camera.received[0].headers.cookie, undefined);

      // Fleet API down at login -> 503, no cookie
      const downUrl = await startServer({
        env: { FLEET_API_TARGET: 'http://127.0.0.1:9' }, cameraTarget: camera.url, logs: [],
      });
      const down = await httpRequest(downUrl, '/api/session', {
        method: 'POST', headers: { Origin: downUrl, Authorization: `Bearer ${accountKey}` },
      });
      assert.equal(down.status, 503);
      assert.equal(down.headers['set-cookie'], undefined);
    });

    test('the API proxy puts the session key upstream and strips the cookie and client X-DroneOS headers', async () => {
      const key = 'tok-proxy-pilot';
      const fleet = await startMockFleetUpstream({ operators: { [key]: { operator: 'pilot1', role: 'pilot' } } });
      const camera = await startMockCameraUpstream();
      const baseUrl = await startServer({ env: { FLEET_API_TARGET: fleet.url }, cameraTarget: camera.url, logs: [] });
      const { cookie } = await loginWith(baseUrl, key);
      fleet.received.length = 0;

      const noSession = await httpRequest(baseUrl, '/api/v1/drones');
      assert.equal(noSession.status, 401);
      assert.equal(fleet.received.length, 0);

      const r = await httpRequest(baseUrl, '/api/v1/drones/drone1/hold', {
        method: 'POST',
        headers: {
          Cookie: cookie, Origin: baseUrl, Authorization: 'Bearer something-else',
          'X-DroneOS-Client': 'evil', 'X-DroneOS-Operator': 'admin', 'X-DroneOS-Caller': 'fleet-api',
          'X-DroneOS-UI-Plugin': 'patrol',
        },
      });
      assert.equal(r.status, 200);
      assert.equal(fleet.received.length, 1);
      const h = fleet.received[0].headers;
      assert.equal(h.authorization, `Bearer ${key}`);
      assert.equal(h.cookie, undefined);
      assert.equal(h['x-droneos-client'], 'command-center');
      assert.equal(h['x-droneos-operator'], undefined);
      assert.equal(h['x-droneos-caller'], undefined);
      assert.equal(h['x-droneos-ui-plugin'], 'patrol');

      const bad = await httpRequest(baseUrl, '/api/v1/drones', {
        headers: { Cookie: cookie, 'X-DroneOS-UI-Plugin': 'a b/../x' },
      });
      assert.equal(bad.status, 200);
      assert.equal(fleet.received[1].headers['x-droneos-ui-plugin'], undefined);

      // WebSocket: the key goes in the upstream handshake's Authorization, never in the URL
      const ws = await wsHandshake(baseUrl, '/api/v1/telemetry?hz=5&raw=1', { Cookie: cookie, Origin: baseUrl });
      assert.equal(ws.status, 101);
      assert.equal(fleet.upgrades.length, 1);
      assert.equal(fleet.upgrades[0].headers.authorization, `Bearer ${key}`);
      assert.equal(fleet.upgrades[0].headers.cookie, undefined);
      assert.equal(fleet.upgrades[0].url.includes('token'), false);
      const wsNone = await wsHandshake(baseUrl, '/api/v1/telemetry', { Origin: baseUrl });
      assert.equal(wsNone.status, 401);
      assert.equal(fleet.upgrades.length, 1);
    });

    test('plugin responses are sandboxed and lose cookies and CORS headers', async () => {
      const key = 'tok-plugin-viewer';
      const fleet = await startMockFleetUpstream({
        operators: { [key]: { operator: 'pilot1', role: 'pilot' } },
        respond: (req, res) => {
          res.writeHead(200, {
            'Content-Type': 'text/html', 'Set-Cookie': 'droneos_session=evil', 'Access-Control-Allow-Origin': '*',
            'Content-Security-Policy': "default-src *",
          });
          res.end('<script>alert(1)</script>');
          return true;
        },
      });
      const camera = await startMockCameraUpstream();
      const baseUrl = await startServer({ env: { FLEET_API_TARGET: fleet.url }, cameraTarget: camera.url, logs: [] });
      const { cookie } = await loginWith(baseUrl, key);
      const r = await httpRequest(baseUrl, '/api/v1/plugins/patrol/reports/r1/report.html?download=1', { headers: { Cookie: cookie } });
      assert.equal(r.status, 200);
      const csp = String(r.headers['content-security-policy']);
      assert.match(csp, /^sandbox;/);
      assert.equal(/allow-same-origin|allow-scripts/.test(csp), false);
      assert.equal(r.headers['x-content-type-options'], 'nosniff');
      assert.equal(r.headers['set-cookie'], undefined);
      assert.equal(r.headers['access-control-allow-origin'], undefined);
    });

    test('a key the fleet API stops accepting ends the session; DELETE logs out', async () => {
      const keyOne = 'tok-cam-one-abcdef';
      const keyTwo = 'tok-cam-two-654321';
      const fleet = await startMockFleetUpstream({ operators: {
        [keyOne]: { operator: 'pilot1', role: 'pilot' },
        [keyTwo]: { operator: 'pilot2', role: 'pilot' },
      } });
      const camera = await startMockCameraUpstream();
      const baseUrl = await startServer({ env: { FLEET_API_TARGET: fleet.url }, cameraTarget: camera.url, logs: [] });

      assert.equal((await httpRequest(baseUrl, '/camera/stream')).status, 401);
      const forged = await httpRequest(baseUrl, '/camera/stream', { headers: { Cookie: `droneos_session=${keyOne}` } });
      assert.equal(forged.status, 401);
      assert.equal((await httpRequest(baseUrl, '/%63amera/stream')).status, 401);
      assert.equal(camera.received.length, 0);

      const one = (await loginWith(baseUrl, keyOne)).cookie;
      assert.equal((await httpRequest(baseUrl, '/camera/stream', { headers: { Cookie: one } })).status, 200);

      // Revoked in the fleet API: the next API call gets its 401, and the session is gone
      fleet.revoke(keyOne);
      const api = await httpRequest(baseUrl, '/api/v1/drones', { headers: { Cookie: one } });
      assert.equal(api.status, 401);
      for (let i = 0; i < 50; i += 1) {
        if ((await httpRequest(baseUrl, '/api/session', { headers: { Cookie: one } })).json.operator === null) break;
        await new Promise((r) => setTimeout(r, 20));
      }
      assert.deepEqual((await httpRequest(baseUrl, '/api/session', { headers: { Cookie: one } })).json, { operator: null, role: null });
      assert.equal((await httpRequest(baseUrl, '/camera/stream', { headers: { Cookie: one } })).status, 401);
      assert.equal(camera.received.length, 1);

      const two = (await loginWith(baseUrl, keyTwo)).cookie;
      assert.equal((await httpRequest(baseUrl, '/camera/stream', { headers: { Cookie: two } })).status, 200);
      const del = await httpRequest(baseUrl, '/api/session', { method: 'DELETE', headers: { Origin: baseUrl, Cookie: two } });
      assert.equal(del.status, 204);
      assert.match(String(del.headers['set-cookie']), /Max-Age=0/);
      assert.equal((await httpRequest(baseUrl, '/camera/stream', { headers: { Cookie: two } })).status, 401);
      assert.equal((await httpRequest(baseUrl, '/api/v1/drones', { headers: { Cookie: two } })).status, 401);
      assert.equal(camera.received.length, 2);
    });

    test('the web server never reads the fleet API tokens file', async () => {
      const key = 'tok-never-read';
      const tokensFile = makeTempTokensFile({ [key]: 'pilot1' });
      const fleet = await startMockFleetUpstream({ operators: { [key]: { operator: 'pilot1', role: 'pilot' } } });
      const camera = await startMockCameraUpstream();
      const reads = spyTokenReads(tokensFile);
      const baseUrl = await startServer({
        env: { FLEET_API_TARGET: fleet.url, FLEET_API_TOKENS: tokensFile, AUTO_LOGIN_OPERATOR: 'pilot1',
          AUTO_LOGIN_KEY_FILE: makeKeyFile(key) },
        cameraTarget: camera.url,
        logs: [],
      });
      const auto = await httpRequest(baseUrl, '/api/auto-login', { method: 'POST', headers: { Origin: baseUrl } });
      assert.equal(auto.status, 200);
      const { cookie } = await loginWith(baseUrl, key);
      await httpRequest(baseUrl, '/camera/stream', { headers: { Cookie: cookie } });
      await httpRequest(baseUrl, '/api/v1/drones', { headers: { Cookie: cookie } });
      assert.equal(reads(), 0);
    });
  });
}

function spyTokenReads(file) {
  const origRead = fs.readFileSync;
  const origOpen = fs.openSync;
  let n = 0;
  fs.readFileSync = function spyRead(p, ...rest) {
    if (String(p) === file) n += 1;
    return origRead.call(this, p, ...rest);
  };
  fs.openSync = function spyOpen(p, ...rest) {
    if (String(p) === file) n += 1;
    return origOpen.call(this, p, ...rest);
  };
  cleanups.push(() => { fs.readFileSync = origRead; fs.openSync = origOpen; });
  return () => n;
}

function runGuardSuite(label, startServer) {
  describe(`${label}: Host and Origin guard`, () => {
    test('a Host not in DRONEOS_WEB_ORIGINS gets 421 on pages, API, login and WebSocket, and nothing reaches the fleet API', async () => {
      const fleet = await startMockFleetUpstream();
      const camera = await startMockCameraUpstream();
      const logs = [];
      const baseUrl = await startServer({
        env: { FLEET_API_TARGET: fleet.url, AUTO_LOGIN_OPERATOR: 'pilot1' },
        cameraTarget: camera.url,
        logs,
      });
      const port = new URL(baseUrl).port;
      const rebind = { Host: `rebind.example:${port}` };

      const page = await httpRequest(baseUrl, '/', { headers: rebind });
      assert.equal(page.status, 421);
      assert.match(page.text, /DRONEOS_WEB_ORIGINS/);
      for (const [method, p] of [['GET', '/api/session'], ['POST', '/api/auto-login'], ['GET', '/api/v1/drones'],
        ['POST', '/api/session'], ['GET', '/camera/stream']]) {
        const r = await httpRequest(baseUrl, p, { method, headers: { ...rebind, Origin: `http://rebind.example:${port}` } });
        assert.equal(r.status, 421, `${method} ${p}`);
        assert.equal(r.headers['set-cookie'], undefined);
        assert.match(r.text, /not allowed|isn't allowed/);
      }
      const ws = await wsHandshake(baseUrl, '/api/v1/telemetry?hz=5', { ...rebind, Origin: `http://rebind.example:${port}` });
      assert.equal(ws.status, 421);
      assert.equal(fleet.received.length, 0);
      assert.equal(fleet.upgrades.length, 0);
      assert.equal(camera.received.length, 0);

      // The allowed host still works
      const ok = await httpRequest(baseUrl, '/api/v1/drones', { headers: { Authorization: 'Bearer sdk-key' } });
      assert.equal(ok.status, 200);
      assert.equal(fleet.received.length, 1);
    });

    test('unsafe requests and WebSocket handshakes need an allowed Origin unless they only carry a bearer key', async () => {
      const fleet = await startMockFleetUpstream();
      const camera = await startMockCameraUpstream();
      const baseUrl = await startServer({ env: { FLEET_API_TARGET: fleet.url }, cameraTarget: camera.url, logs: [] });
      const cookie = { Cookie: `droneos_session=${'a'.repeat(64)}` };

      for (const headers of [
        { ...cookie, Origin: 'http://rebind.example' },
        { ...cookie },
        { ...cookie, Origin: baseUrl, 'Sec-Fetch-Site': 'same-site' },
        { ...cookie, Authorization: 'Bearer sdk-key', Origin: 'http://evil.example' },
      ]) {
        const r = await httpRequest(baseUrl, '/api/v1/drones/drone1/kill', { method: 'POST', headers });
        assert.equal(r.status, 403, JSON.stringify(headers));
        assert.deepEqual(r.json, { detail: 'origin not allowed' });
      }
      const ws = await wsHandshake(baseUrl, '/api/v1/telemetry', { ...cookie, Origin: 'http://rebind.example' });
      assert.equal(ws.status, 403);
      const wsNoOrigin = await wsHandshake(baseUrl, '/api/v1/telemetry', { ...cookie });
      assert.equal(wsNoOrigin.status, 403);
      const login = await httpRequest(baseUrl, '/api/session', {
        method: 'POST',
        headers: { Authorization: 'Bearer sdk-key', Origin: 'http://evil.example' },
      });
      assert.equal(login.status, 403);
      assert.equal(fleet.received.length, 0);
      assert.equal(fleet.upgrades.length, 0);

      // SDK style: bearer key, no cookie, no Origin -> forwarded unchanged
      const sdk = await httpRequest(baseUrl, '/api/v1/drones/drone1/hold', {
        method: 'POST',
        headers: { Authorization: 'Bearer sdk-key', 'X-DroneOS-Client': 'command-center', 'X-DroneOS-Operator': 'admin' },
      });
      assert.equal(sdk.status, 200);
      assert.equal(fleet.received.length, 1);
      assert.equal(fleet.received[0].headers.authorization, 'Bearer sdk-key');
      assert.equal(fleet.received[0].headers['x-droneos-client'], undefined);
      assert.equal(fleet.received[0].headers['x-droneos-operator'], undefined);
      const sdkWs = await wsHandshake(baseUrl, '/api/v1/events', { Authorization: 'Bearer sdk-key' });
      assert.equal(sdkWs.status, 101);
      assert.equal(fleet.upgrades.length, 1);
    });

    test('a refused WebSocket stays refused after HTTP traffic (the proxy never subscribes to upgrades on its own)', async () => {
      const fleet = await startMockFleetUpstream();
      const camera = await startMockCameraUpstream();
      const baseUrl = await startServer({ env: { FLEET_API_TARGET: fleet.url }, cameraTarget: camera.url, logs: [] });
      await httpRequest(baseUrl, '/api/v1/drones', { headers: { Authorization: 'Bearer sdk-key' } });
      const ws = await wsHandshake(baseUrl, '/api/v1/telemetry', { Origin: 'http://rebind.example' });
      assert.equal(ws.status, 403);
      assert.equal(fleet.upgrades.length, 0);
    });

    test('every response forbids framing and MIME sniffing', async () => {
      const fleet = await startMockFleetUpstream();
      const camera = await startMockCameraUpstream();
      const baseUrl = await startServer({ env: { FLEET_API_TARGET: fleet.url }, cameraTarget: camera.url, logs: [] });
      for (const p of ['/', '/api/session', '/api/v1/drones']) {
        const r = await httpRequest(baseUrl, p, { headers: { Authorization: 'Bearer sdk-key' } });
        assert.equal(r.headers['x-frame-options'], 'DENY', p);
        assert.equal(r.headers['x-content-type-options'], 'nosniff', p);
        assert.match(String(r.headers['content-security-policy']), /frame-ancestors 'none'/, p);
        assert.equal(r.headers['access-control-allow-origin'], undefined, p);
      }
    });
  });
}

describe('Session lifetime (production server, fake clock)', () => {
  async function start({ env = {}, clock, fleet, sweepMs }) {
    const camera = await startMockCameraUpstream();
    withSavedEnv({ ...env, FLEET_API_TARGET: fleet.url, CAMERA_PROXY_TARGET: camera.url });
    const { createApp } = require('./server.js');
    const { app, auth, upgrade } = createApp({ env: process.env, logger: () => {}, now: () => clock.t, sweepMs });
    const srv = await new Promise((resolve) => { const s = app.listen(0, '127.0.0.1', () => resolve(s)); });
    srv.on('upgrade', upgrade);
    const close = closer(srv);
    cleanups.push(() => { auth.close(); return close(); });
    const baseUrl = `http://127.0.0.1:${srv.address().port}`;
    process.env.DRONEOS_WEB_ORIGINS = baseUrl;
    return baseUrl;
  }

  test('a session ends after the idle timeout, and after the absolute one even when in use', async () => {
    const key = 'tok-clock';
    const fleet = await startMockFleetUpstream({ operators: { [key]: { operator: 'pilot1', role: 'pilot' } } });
    const clock = { t: 1_000_000 };
    const baseUrl = await start({ env: { DRONEOS_WEB_SESSION_IDLE_S: '100', DRONEOS_WEB_SESSION_MAX_S: '1000' }, clock, fleet });
    const alive = async (cookie) => (await httpRequest(baseUrl, '/api/v1/drones', { headers: { Cookie: cookie } })).status;

    let { cookie } = await loginWith(baseUrl, key);
    clock.t += 99_000;
    assert.equal(await alive(cookie), 200);
    clock.t += 99_000;                       // active every 99 s: still logged in
    assert.equal(await alive(cookie), 200);
    clock.t += 100_000;                      // idle 100 s
    assert.equal(await alive(cookie), 401);

    ({ cookie } = await loginWith(baseUrl, key));
    for (let i = 0; i < 10; i += 1) {
      clock.t += 99_000;
      assert.equal(await alive(cookie), 200, `step ${i}`);
    }
    clock.t += 10_000;                       // 1000 s after login
    assert.equal(await alive(cookie), 401);
  });

  test('a revoked key cuts the open telemetry socket; an open socket alone keeps the session from idling out', async () => {
    const key = 'tok-live-socket';
    const fleet = await startMockFleetUpstream({ operators: { [key]: { operator: 'pilot1', role: 'pilot' } } });
    const clock = { t: 2_000_000 };
    const baseUrl = await start({ env: { DRONEOS_WEB_SESSION_IDLE_S: '100' }, clock, fleet, sweepMs: 20 });
    const { cookie } = await loginWith(baseUrl, key);
    const ws = await wsOpen(baseUrl, '/api/v1/telemetry?hz=5', { Cookie: cookie, Origin: baseUrl });
    assert.equal(ws.status, 101);
    clock.t += 500_000;                       // no requests, but the socket is open
    await new Promise((r) => setTimeout(r, 100));
    assert.equal((await httpRequest(baseUrl, '/api/session', { headers: { Cookie: cookie } })).json.operator, 'pilot1');
    fleet.revoke(key);
    clock.t += 31_000;
    const cut = await Promise.race([ws.closed.then(() => 'closed'), new Promise((r) => setTimeout(() => r('open'), 2000))]);
    assert.equal(cut, 'closed');
    assert.equal((await httpRequest(baseUrl, '/api/session', { headers: { Cookie: cookie } })).json.operator, null);
  });

  test('one operator logging in again and again only ends their own oldest sessions', async () => {
    const a = 'tok-many-a';
    const b = 'tok-other-b';
    const fleet = await startMockFleetUpstream({ operators: { [a]: { operator: 'viewer1', role: 'viewer' }, [b]: { operator: 'pilot1', role: 'pilot' } } });
    const baseUrl = await start({ clock: { t: 1_000 }, fleet });
    const pilot = (await loginWith(baseUrl, b)).cookie;
    const first = (await loginWith(baseUrl, a)).cookie;
    let last = '';
    for (let i = 0; i < 20; i += 1) last = (await loginWith(baseUrl, a)).cookie;
    const who = async (c) => (await httpRequest(baseUrl, '/api/session', { headers: { Cookie: c } })).json.operator;
    assert.equal(await who(pilot), 'pilot1');
    assert.equal(await who(first), null);
    assert.equal(await who(last), 'viewer1');
  });

  test('defaults are 2 h idle and 12 h absolute', async () => {
    const key = 'tok-defaults';
    const fleet = await startMockFleetUpstream({ operators: { [key]: { operator: 'pilot1', role: 'pilot' } } });
    const clock = { t: 5_000_000 };
    const baseUrl = await start({ clock, fleet });
    const { res } = await loginWith(baseUrl, key);
    assert.equal(Date.parse(res.json.expires_at), 5_000_000 + 12 * 3600 * 1000);
    assert.match(String(res.headers['set-cookie']), new RegExp(`Max-Age=${12 * 3600};`));
    const { cookie } = await loginWith(baseUrl, key);
    const who = async () => (await httpRequest(baseUrl, '/api/session', { headers: { Cookie: cookie } })).json.operator;
    clock.t += 2 * 3600 * 1000 - 1000;
    assert.equal(await who(), 'pilot1');
    clock.t += 2 * 3600 * 1000;
    assert.equal(await who(), null);
  });

  test('with DRONEOS_WEB_SESSIONS a session survives a web-server restart, and the file is private and holds no session id', async () => {
    const key = 'tok-persist';
    const fleet = await startMockFleetUpstream({ operators: { [key]: { operator: 'pilot1', role: 'pilot' } } });
    const dir = fs.mkdtempSync(path.join(os.tmpdir(), 'droneos-sessions-'));
    cleanups.push(() => fs.rmSync(dir, { recursive: true, force: true }));
    const file = path.join(dir, 'sessions.json');
    const clock = { t: 9_000_000 };
    const first = await start({ env: { DRONEOS_WEB_SESSIONS: file }, clock, fleet });
    const { cookie } = await loginWith(first, key);
    const sid = cookie.split('=')[1];
    assert.equal(fs.statSync(file).mode & 0o777, 0o600);
    assert.equal(fs.readFileSync(file, 'utf8').includes(sid), false);

    const second = await start({ env: { DRONEOS_WEB_SESSIONS: file }, clock, fleet });
    const me = await httpRequest(second, '/api/session', { headers: { Cookie: cookie } });
    assert.equal(me.status, 200);
    assert.equal(me.json.operator, 'pilot1');

    // Logged out on one server: gone from the file too
    await httpRequest(second, '/api/session', { method: 'DELETE', headers: { Origin: second, Cookie: cookie } });
    const third = await start({ env: { DRONEOS_WEB_SESSIONS: file }, clock, fleet });
    assert.equal((await httpRequest(third, '/api/session', { headers: { Cookie: cookie } })).json.operator, null);
  });

  test('over HTTPS (an https origin) the cookie is __Host- and Secure', async () => {
    const key = 'tok-https';
    const fleet = await startMockFleetUpstream({ operators: { [key]: { operator: 'pilot1', role: 'pilot' } } });
    const baseUrl = await start({ clock: { t: 1 }, fleet });
    const port = new URL(baseUrl).port;
    process.env.DRONEOS_WEB_ORIGINS = `https://cc.example.ts.net:${port}`;
    const res = await httpRequest(baseUrl, '/api/session', {
      method: 'POST',
      headers: { Host: `cc.example.ts.net:${port}`, Origin: `https://cc.example.ts.net:${port}`, Authorization: `Bearer ${key}` },
    });
    assert.equal(res.status, 200);
    assert.match(String(res.headers['set-cookie']), /^__Host-droneos_session=[0-9a-f]{64}; Path=\/;.*HttpOnly; SameSite=Strict; Secure$/);
    const me = await httpRequest(baseUrl, '/api/session', {
      headers: { Host: `cc.example.ts.net:${port}`, Cookie: cookieOf(res) },
    });
    assert.equal(me.status, 200);
  });
});

runServerContractSuite('Express production server (server.js)', startExpressServer);
runGuardSuite('Express production server (server.js)', startExpressServer);
runGuardSuite('Vite dev server (vite.config.mts)', startViteServer);
runServerContractSuite('Vite dev server (vite.config.mts)', startViteServer);

describe('Plugin frame page (Vite dev server, bundled on request)', () => {
  test('the frame page is sandboxed with no network, frameable only by the command center; only its runtime gets CORS', async () => {
    const fleet = await startMockFleetUpstream();
    const camera = await startMockCameraUpstream();
    const baseUrl = await startViteServer({ env: { FLEET_API_TARGET: fleet.url }, cameraTarget: camera.url });
    const page = await httpRequest(baseUrl, '/plugin-frame.html');
    assert.equal(page.status, 200);
    const csp = String(page.headers['content-security-policy']);
    assert.match(csp, /^sandbox allow-scripts;/);
    assert.equal(/allow-same-origin/.test(csp), false);
    assert.match(csp, /connect-src 'none'/);
    assert.match(csp, new RegExp(`frame-ancestors ${baseUrl}( |;|$)`));
    assert.match(csp, new RegExp(`script-src ${baseUrl} blob:;`));
    assert.equal(page.headers['x-frame-options'], undefined);
    assert.equal(page.headers['access-control-allow-origin'], undefined);
    assert.equal(/<script>|<script [^>]*>[^<]/.test(page.text), false, 'no inline script');
    const src = page.text.match(/src="([^"]+runtime\.js[^"]*)"/)[1];
    const js = await httpRequest(baseUrl, src, { headers: { Origin: 'null' } });
    assert.equal(js.status, 200);
    assert.equal(js.headers['access-control-allow-origin'], '*');
    assert.match(String(js.headers['content-type']), /javascript/);
    // The app's own pages and the API never get CORS
    for (const p of ['/', '/api/v1/drones', '/api/session']) {
      const r = await httpRequest(baseUrl, p, { headers: { Origin: 'null', Authorization: 'Bearer sdk-key' } });
      assert.equal(r.headers['access-control-allow-origin'], undefined, p);
    }
  });
});

describe('Vite allowedHosts', () => {
  test('server and preview allowedHosts are the hostnames from DRONEOS_WEB_ORIGINS, never true', async () => {
    withSavedEnv({ DRONEOS_WEB_ORIGINS: 'http://cc.example.ts.net:3000, https://cc.example.ts.net,http://[::1]:3000' });
    const { resolveConfig } = await import('vite');
    const dev = await resolveConfig({ configFile: path.join(__dirname, 'vite.config.mts'), logLevel: 'silent' }, 'serve');
    assert.deepEqual(dev.server.allowedHosts, ['cc.example.ts.net', '::1']);
    assert.deepEqual(dev.preview.allowedHosts, ['cc.example.ts.net', '::1']);
    const src = fs.readFileSync(path.join(__dirname, 'vite.config.mts'), 'utf8');
    assert.equal(/allowedHosts:\s*true/.test(src), false);
  });
});

describe('Shared auth module CIDR, IPv4-mapped IPv6, and refusal logging', () => {
  test('handles default loopback, IPv4/IPv6 CIDRs, IPv4-mapped IPv6, and fails closed on invalid CIDRs', async () => {
    const { isPeerAllowed, parseAllowCidrs } = await import('./auth.mjs');
    const warnings = [];
    const logger = (m) => warnings.push(m);

    // Default allowlist (unset / empty): loopback IPv4, ::1, and IPv4-mapped loopback
    const defList = parseAllowCidrs('', logger);
    assert.equal(isPeerAllowed('127.0.0.1', defList, logger), true);
    assert.equal(isPeerAllowed('127.255.0.5', defList, logger), true);
    assert.equal(isPeerAllowed('::1', defList, logger), true);
    assert.equal(isPeerAllowed('::ffff:127.0.0.1', defList, logger), true);
    assert.equal(isPeerAllowed('::ffff:7f00:1', defList, logger), true);
    assert.equal(isPeerAllowed('198.51.100.8', defList, logger), false);
    assert.equal(isPeerAllowed('::ffff:198.51.100.8', defList, logger), false);
    assert.equal(isPeerAllowed('2001:db8::1', defList, logger), false);

    // Custom IPv4 + IPv6 CIDRs
    const custom = parseAllowCidrs('198.51.100.0/24, 2001:db8::/32', logger);
    assert.equal(isPeerAllowed('198.51.100.42', custom, logger), true);
    assert.equal(isPeerAllowed('::ffff:198.51.100.42', custom, logger), true);
    assert.equal(isPeerAllowed('2001:db8::cafe', custom, logger), true);
    assert.equal(isPeerAllowed('127.0.0.1', custom, logger), false);
    assert.equal(isPeerAllowed('::1', custom, logger), false);
    assert.equal(isPeerAllowed('203.0.113.5', custom, logger), false);

    // Malformed entries fail closed
    const bad = parseAllowCidrs('not-a-cidr, 127.0.0.0/99', logger);
    assert.equal(isPeerAllowed('127.0.0.1', bad, logger), false);
    assert.equal(warnings.length, 2);
  });

  test('refused auto-login logs one line per refusal without the key and reads no key file', async () => {
    const { createWebAuth } = await import('./auth.mjs');
    const secret = 'super-secret-operator-token';
    const keyFile = makeKeyFile(secret);
    const reads = spyTokenReads(keyFile);
    const logs = [];
    const auth = createWebAuth({
      env: { AUTO_LOGIN_OPERATOR: 'pilot1', AUTO_LOGIN_ALLOW_CIDRS: '127.0.0.0/8,::1', AUTO_LOGIN_KEY_FILE: keyFile },
      logger: (msg) => logs.push(msg),
    });
    cleanups.push(() => auth.close());

    let status = 0;
    let body = '';
    const done = new Promise((resolve) => {
      auth.middleware({
        method: 'POST',
        url: '/api/auto-login',
        headers: { 'x-forwarded-for': '127.0.0.1' },
        socket: { remoteAddress: '::ffff:198.51.100.25' },
        resume() {},
      }, {
        set statusCode(c) { status = c; },
        get statusCode() { return status; },
        setHeader() {},
        end(chunk) { body = chunk || ''; resolve(); },
      }, () => { throw new Error('next() must not be called for /api/auto-login'); });
    });
    await done;

    assert.equal(status, 404);
    assert.deepEqual(JSON.parse(body), { detail: 'auto-login off' });
    assert.equal(reads(), 0);
    assert.equal(logs.length, 1);
    assert.equal(logs[0].includes(secret), false);
    assert.match(logs[0], /198\.51\.100\.25/);
  });
});
