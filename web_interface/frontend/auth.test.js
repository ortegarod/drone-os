'use strict';

const assert = require('node:assert/strict');
const fs = require('node:fs');
const http = require('node:http');
const os = require('node:os');
const path = require('node:path');
const { afterEach, describe, test } = require('node:test');

const cleanups = [];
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
    received.push({ method: req.method, url: req.url });
    res.writeHead(200, { 'Content-Type': 'text/plain' });
    res.end('mjpeg-frame-ok');
  });
  await new Promise((resolve) => server.listen(0, '127.0.0.1', resolve));
  cleanups.push(() => new Promise((resolve) => server.close(() => resolve())));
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
  'FLEET_API_TOKENS',
  'CAMERA_PROXY_TARGET',
  'FLEET_API_TARGET',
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
    const { app } = serverMod.createApp({
      env: process.env,
      cameraTarget,
      logger: (msg) => logs.push(msg),
    });
    const srv = await new Promise((resolve) => {
      const s = app.listen(0, '127.0.0.1', () => resolve(s));
    });
    cleanups.push(() => new Promise((resolve) => srv.close(() => resolve())));
    return `http://127.0.0.1:${srv.address().port}`;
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
  await vite.listen();
  cleanups.push(() => vite.close());
  const addr = vite.httpServer.address();
  return `http://127.0.0.1:${addr.port}`;
}

function runServerContractSuite(label, startServer) {
  describe(`${label}: auto-login and camera session auth`, () => {
    test('auto-login: loopback peer gets key when operator is set; unset operator or disallowed peer gets 404 even with X-Forwarded-For', async () => {
      const secretKey = 'tok-alpha-secret-998877';
      const tokensFile = makeTempTokensFile({ [secretKey]: 'admin' });
      const logs = [];
      const upstream = await startMockCameraUpstream();

      const baseUrl = await startServer({
        env: {
          AUTO_LOGIN_OPERATOR: 'admin',
          FLEET_API_TOKENS: tokensFile,
        },
        cameraTarget: upstream.url,
        logs,
      });

      // 1. Loopback peer 127.0.0.1 with operator set -> returns key
      const okRes = await httpRequest(baseUrl, '/api/auto-login');
      assert.equal(okRes.status, 200);
      assert.deepEqual(okRes.json, { key: secretKey });
      assert.equal(okRes.headers['cache-control'], 'no-store');

      // 2. Peer outside allowlist -> 404 {detail: "auto-login off"} even with X-Forwarded-For: 127.0.0.1,
      //    and does not read the tokens file
      process.env.AUTO_LOGIN_ALLOW_CIDRS = '127.0.0.1/32';
      process.env.FLEET_API_TOKENS = path.join(os.tmpdir(), 'nonexistent-tokens-should-not-be-read.json');

      const deniedRes = await httpRequest(baseUrl, '/api/auto-login', {
        localAddress: '127.0.0.2',
        headers: {
          'X-Forwarded-For': '127.0.0.1',
          'X-Real-IP': '127.0.0.1',
        },
      });
      assert.equal(deniedRes.status, 404);
      assert.deepEqual(deniedRes.json, { detail: 'auto-login off' });
      assert.equal(deniedRes.text.includes(secretKey), false);
      if (logs.length > 0) {
        assert.equal(logs.length, 1);
        assert.equal(logs[0].includes(secretKey), false);
        assert.equal(logs[0].includes('\n'), false);
      }

      // 3. Operator unset -> 404 {detail: "auto-login off"} without reading tokens file
      delete process.env.AUTO_LOGIN_OPERATOR;
      delete process.env.AUTO_LOGIN_ALLOW_CIDRS;
      const offRes = await httpRequest(baseUrl, '/api/auto-login');
      assert.equal(offRes.status, 404);
      assert.deepEqual(offRes.json, { detail: 'auto-login off' });
    });

    test('POST /api/session validates bearer token, sets HttpOnly + SameSite=Strict random session cookie, and rejects bad keys', async () => {
      const secretKey = 'tok-session-operator-112233';
      const tokensFile = makeTempTokensFile({ [secretKey]: 'pilot1' });
      const upstream = await startMockCameraUpstream();

      const baseUrl = await startServer({
        env: { FLEET_API_TOKENS: tokensFile },
        cameraTarget: upstream.url,
        logs: [],
      });

      // Missing header -> 401
      const missingRes = await httpRequest(baseUrl, '/api/session', { method: 'POST' });
      assert.equal(missingRes.status, 401);
      assert.equal(missingRes.headers['set-cookie'], undefined);

      // Bad key -> 401
      const badRes = await httpRequest(baseUrl, '/api/session', {
        method: 'POST',
        headers: { Authorization: 'Bearer wrong-token-value' },
      });
      assert.equal(badRes.status, 401);
      assert.equal(badRes.headers['set-cookie'], undefined);

      // Prototype property name -> 401
      const protoRes = await httpRequest(baseUrl, '/api/session', {
        method: 'POST',
        headers: { Authorization: 'Bearer toString' },
      });
      assert.equal(protoRes.status, 401);

      // Valid key -> 204 with HttpOnly + SameSite=Strict + Path=/ and random value != key
      const validRes = await httpRequest(baseUrl, '/api/session', {
        method: 'POST',
        headers: { Authorization: `Bearer ${secretKey}` },
      });
      assert.equal(validRes.status, 204);
      const setCookie = Array.isArray(validRes.headers['set-cookie'])
        ? validRes.headers['set-cookie'][0]
        : validRes.headers['set-cookie'];
      assert.ok(setCookie, 'expected Set-Cookie header');
      assert.match(setCookie, /HttpOnly/i);
      assert.match(setCookie, /SameSite=Strict/i);
      assert.match(setCookie, /Path=\//i);

      const cookiePair = setCookie.split(';')[0];
      const cookieVal = cookiePair.split('=')[1];
      assert.ok(cookieVal && cookieVal.length >= 32);
      assert.notEqual(cookieVal, secretKey);
      assert.equal(setCookie.includes(secretKey), false);
    });

    test('/camera requires a valid session, proxies when valid, and returns 401 after key removal or DELETE /api/session', async () => {
      const keyOne = 'tok-cam-one-abcdef';
      const keyTwo = 'tok-cam-two-654321';
      const tokensFile = makeTempTokensFile({
        [keyOne]: 'pilot1',
        [keyTwo]: 'pilot2',
      });
      const upstream = await startMockCameraUpstream();

      const baseUrl = await startServer({
        env: { FLEET_API_TOKENS: tokensFile },
        cameraTarget: upstream.url,
        logs: [],
      });

      // 1. Without a session -> 401 and nothing proxied
      const unauthCam = await httpRequest(baseUrl, '/camera/stream?topic=/drone1/camera');
      assert.equal(unauthCam.status, 401);
      assert.equal(upstream.received.length, 0);

      // Forged cookie holding the raw key itself -> 401 and nothing proxied
      const forgedCam = await httpRequest(baseUrl, '/camera/stream?topic=/drone1/camera', {
        headers: { Cookie: `droneos_session=${keyOne}` },
      });
      assert.equal(forgedCam.status, 401);
      assert.equal(upstream.received.length, 0);

      // Encoded path bypass attempt without session -> 401 and nothing proxied
      const encodedCam = await httpRequest(baseUrl, '/%63amera/stream');
      assert.equal(encodedCam.status, 401);
      assert.equal(upstream.received.length, 0);

      // 2. Establish session with valid keyOne -> /camera is proxied
      const loginRes = await httpRequest(baseUrl, '/api/session', {
        method: 'POST',
        headers: { Authorization: `Bearer ${keyOne}` },
      });
      assert.equal(loginRes.status, 204);
      const cookieHeader = (Array.isArray(loginRes.headers['set-cookie'])
        ? loginRes.headers['set-cookie'][0]
        : loginRes.headers['set-cookie']).split(';')[0];

      const authedCam = await httpRequest(baseUrl, '/camera/stream?topic=/drone1/camera', {
        headers: { Cookie: cookieHeader },
      });
      assert.equal(authedCam.status, 200);
      assert.equal(authedCam.text, 'mjpeg-frame-ok');
      assert.equal(upstream.received.length, 1);
      assert.equal(upstream.received[0].url, '/stream?topic=/drone1/camera');

      // 3. Remove keyOne from the tokens file -> existing session gets 401 and nothing proxied
      fs.writeFileSync(tokensFile, JSON.stringify({ [keyTwo]: 'pilot2' }));
      const revokedCam = await httpRequest(baseUrl, '/camera/stream?topic=/drone1/camera', {
        headers: { Cookie: cookieHeader },
      });
      assert.equal(revokedCam.status, 401);
      assert.equal(upstream.received.length, 1);

      // 4. Establish session with keyTwo, verify /camera works, then DELETE /api/session -> 401 after logout
      const loginTwo = await httpRequest(baseUrl, '/api/session', {
        method: 'POST',
        headers: { Authorization: `Bearer ${keyTwo}` },
      });
      assert.equal(loginTwo.status, 204);
      const cookieTwo = (Array.isArray(loginTwo.headers['set-cookie'])
        ? loginTwo.headers['set-cookie'][0]
        : loginTwo.headers['set-cookie']).split(';')[0];

      const okTwo = await httpRequest(baseUrl, '/camera/stream?topic=/drone2/camera', {
        headers: { Cookie: cookieTwo },
      });
      assert.equal(okTwo.status, 200);
      assert.equal(upstream.received.length, 2);

      const delRes = await httpRequest(baseUrl, '/api/session', {
        method: 'DELETE',
        headers: { Cookie: cookieTwo },
      });
      assert.equal(delRes.status, 204);
      const clearSetCookie = Array.isArray(delRes.headers['set-cookie'])
        ? delRes.headers['set-cookie'][0]
        : delRes.headers['set-cookie'];
      assert.match(clearSetCookie, /Max-Age=0/i);

      const afterLogout = await httpRequest(baseUrl, '/camera/stream?topic=/drone2/camera', {
        headers: { Cookie: cookieTwo },
      });
      assert.equal(afterLogout.status, 401);
      assert.equal(upstream.received.length, 2);
    });
  });
}

runServerContractSuite('Express production server (server.js)', startExpressServer);
runServerContractSuite('Vite dev server (vite.config.mts)', startViteServer);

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

  test('refused auto-login logs one line per refusal without the key and never reads the tokens file', async () => {
    const { createAuthMiddleware } = await import('./auth.mjs');
    const secret = 'super-secret-operator-token';
    const tokensFile = makeTempTokensFile({ [secret]: 'admin' });
    const logs = [];

    const origReadFileSync = fs.readFileSync;
    let tokenReads = 0;
    fs.readFileSync = function spyRead(p, ...rest) {
      if (p === tokensFile) tokenReads += 1;
      return origReadFileSync.call(this, p, ...rest);
    };
    cleanups.push(() => {
      fs.readFileSync = origReadFileSync;
    });

    const mw = createAuthMiddleware({
      env: {
        AUTO_LOGIN_OPERATOR: 'admin',
        AUTO_LOGIN_ALLOW_CIDRS: '127.0.0.0/8,::1',
        FLEET_API_TOKENS: tokensFile,
      },
      logger: (msg) => logs.push(msg),
    });

    let status = 0;
    let body = '';
    const req = {
      method: 'GET',
      url: '/api/auto-login',
      headers: { 'x-forwarded-for': '127.0.0.1' },
      socket: { remoteAddress: '::ffff:198.51.100.25' },
      resume() {},
    };
    const res = {
      set statusCode(c) { status = c; },
      get statusCode() { return status; },
      setHeader() {},
      end(chunk) { body = chunk || ''; },
    };

    mw(req, res, () => {
      throw new Error('next() must not be called for /api/auto-login');
    });

    assert.equal(status, 404);
    assert.deepEqual(JSON.parse(body), { detail: 'auto-login off' });
    assert.equal(tokenReads, 0);
    assert.equal(logs.length, 1);
    assert.equal(logs[0].includes(secret), false);
    assert.match(logs[0], /198\.51\.100\.25/);
  });
});
