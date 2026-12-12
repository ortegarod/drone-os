import crypto from 'node:crypto';
import fs from 'node:fs';
import net from 'node:net';
import path from 'node:path';
import { createProxyMiddleware } from 'http-proxy-middleware';

export const DEFAULT_ALLOW_CIDRS = '127.0.0.0/8,::1';
export const DEFAULT_WEB_ORIGINS = 'http://localhost:3000,http://127.0.0.1:3000';
export const SESSION_COOKIE = 'droneos_session';
// Name used when the page is served over HTTPS (Secure, host-only, Path=/)
export const SECURE_SESSION_COOKIE = '__Host-droneos_session';
export const DEFAULT_AUTO_LOGIN_KEY_FILE = '/run/secrets/web_auto_login_key';

const MAX_SESSIONS = 1024;
const MAX_SESSIONS_PER_OPERATOR = 16;   // a new login past this ends that operator's oldest session
const SESSION_ID_RE = /^[0-9a-f]{64}$/;
const SAFE_METHODS = new Set(['GET', 'HEAD', 'OPTIONS']);

function sanitizeLogValue(val) {
  return String(val ?? '').replace(/[\r\n\t]/g, ' ').slice(0, 128);
}

/**
 * Parse DRONEOS_WEB_ORIGINS: the comma-separated origins operators browse to
 * (e.g. "http://cc.example.ts.net:3000,https://cc.example.ts.net").
 * Returns the exact origins, the Host header values they imply, and their hostnames (for Vite).
 * Unset or blank means the local defaults; invalid entries are logged and ignored.
 */
export function parseWebOrigins(raw, logger = console.warn) {
  const effective = raw === undefined || raw === null || String(raw).trim() === ''
    ? DEFAULT_WEB_ORIGINS
    : String(raw);
  const origins = new Set();
  const hosts = new Set();
  const hostnames = new Set();
  for (const item of effective.split(',').map((s) => s.trim()).filter(Boolean)) {
    let u;
    try {
      u = new URL(item);
    } catch {
      logger(`[auth] ignoring invalid web origin: ${sanitizeLogValue(item)}`);
      continue;
    }
    if ((u.protocol !== 'http:' && u.protocol !== 'https:') || u.username || u.password
        || (u.pathname !== '/' && u.pathname !== '') || u.search || u.hash) {
      logger(`[auth] ignoring web origin that isn't scheme://host[:port]: ${sanitizeLogValue(item)}`);
      continue;
    }
    origins.add(u.origin);
    hosts.add(u.host.toLowerCase());
    hostnames.add(u.hostname.toLowerCase().replace(/^\[|\]$/g, ''));
  }
  return { origins, hosts, hostnames: [...hostnames] };
}

/** Hostnames from DRONEOS_WEB_ORIGINS, for Vite's server/preview allowedHosts (never `true`). */
export function allowedHostnames(env = process.env) {
  return parseWebOrigins(env.DRONEOS_WEB_ORIGINS, () => {}).hostnames;
}

function bearerOf(req) {
  const h = typeof req.headers.authorization === 'string' ? req.headers.authorization : '';
  const m = h.match(/^Bearer\s+(\S+)\s*$/i);
  return m ? m[1] : '';
}

function sessionCookieValues(req) {
  return [
    ...getCookieValues(req.headers.cookie, SECURE_SESSION_COOKIE),
    ...getCookieValues(req.headers.cookie, SESSION_COOKIE),
  ];
}

function hasSessionCookie(req) {
  return sessionCookieValues(req).length > 0;
}

/**
 * Host/Origin rules for one request or WebSocket handshake. Returns null if it may go on,
 * else {status, detail}.
 * - Host must be one DRONEOS_WEB_ORIGINS implies (DNS rebinding): 421.
 * - Unsafe methods and WebSocket handshakes must carry an allowed Origin, and Sec-Fetch-Site
 *   (when sent) must be same-origin: 403. A request that carries only a bearer key and no
 *   session cookie isn't cookie-authenticated, so it's exempt (SDK clients), except on the
 *   login endpoints.
 */
function checkRequest(req, allowed, { upgrade = false, path: reqPath = '' } = {}) {
  const host = String(req.headers.host || '').toLowerCase();
  if (!allowed.hosts.has(host)) {
    return { status: 421, detail: `host ${sanitizeLogValue(host) || '(none)'} not allowed; add it to DRONEOS_WEB_ORIGINS` };
  }
  const unsafe = upgrade || !SAFE_METHODS.has(String(req.method || 'GET').toUpperCase());
  if (!unsafe) return null;
  const loginPath = reqPath === '/api/session' || reqPath === '/api/auto-login';
  if (!loginPath && bearerOf(req) && !hasSessionCookie(req)) return null;
  const origin = typeof req.headers.origin === 'string' ? req.headers.origin : '';
  if (!origin || !allowed.origins.has(origin)) {
    return { status: 403, detail: 'origin not allowed' };
  }
  const site = req.headers['sec-fetch-site'];
  if (site !== undefined && site !== 'same-origin') {
    return { status: 403, detail: 'origin not allowed' };
  }
  return null;
}

const SECURITY_HEADERS = {
  'X-Content-Type-Options': 'nosniff',
  'Referrer-Policy': 'same-origin',
  'X-Frame-Options': 'DENY',
  'Content-Security-Policy': "frame-ancestors 'none'",
};

/**
 * Connect/Express middleware that runs before everything else (pages, API, camera):
 * the Host/Origin rules above plus anti-framing and nosniff headers on every response.
 * guard.upgrade(req, socket) applies the same rules to a WebSocket handshake; it answers and
 * closes the socket itself when it refuses, and returns whether the handshake may go on.
 */
export function createOriginGuard(options = {}) {
  const env = options.env || process.env;
  const logger = options.logger || ((msg) => console.warn(msg));
  let cachedRaw = Symbol('uninitialized');
  let cached = null;
  const allowed = () => {
    const raw = env.DRONEOS_WEB_ORIGINS;
    if (raw !== cachedRaw || !cached) {
      cachedRaw = raw;
      cached = parseWebOrigins(raw, logger);
    }
    return cached;
  };

  function guard(req, res, next) {
    const rawUrl = req.originalUrl || req.url || '/';
    const reqPath = normalizeUrlPath(rawUrl.split('?')[0]);
    for (const [k, v] of Object.entries(SECURITY_HEADERS)) res.setHeader(k, v);
    const refusal = checkRequest(req, allowed(), { path: reqPath });
    if (!refusal) return next();
    logger(`[auth] ${refusal.status} ${sanitizeLogValue(req.method)} ${sanitizeLogValue(reqPath)}: ${refusal.detail}`
      + (refusal.status === 403 ? ` (origin ${sanitizeLogValue(req.headers.origin || 'none')})` : ''));
    if (refusal.status === 421 && !reqPath.startsWith('/api/')) {
      drainSmallRequest(req, res);
      res.statusCode = 421;
      res.setHeader('Content-Type', 'text/plain; charset=utf-8');
      res.setHeader('Cache-Control', 'no-store');
      res.end(`This address (${sanitizeLogValue(req.headers.host || '')}) isn't allowed. `
        + 'Ask the admin to add it to DRONEOS_WEB_ORIGINS.\n');
      return;
    }
    return sendJson(req, res, refusal.status, { detail: refusal.detail });
  }

  guard.upgrade = function upgrade(req, socket) {
    const reqPath = normalizeUrlPath(String(req.url || '/').split('?')[0]);
    const refusal = checkRequest(req, allowed(), { upgrade: true, path: reqPath });
    if (!refusal) return true;
    logger(`[auth] ${refusal.status} WebSocket ${sanitizeLogValue(reqPath)}: ${refusal.detail}`
      + (refusal.status === 403 ? ` (origin ${sanitizeLogValue(req.headers.origin || 'none')})` : ''));
    rejectUpgrade(socket, refusal.status, refusal.detail);
    return false;
  };

  return guard;
}

const STATUS_TEXT = { 401: 'Unauthorized', 403: 'Forbidden', 421: 'Misdirected Request' };

/** Answer a WebSocket handshake with a plain HTTP error and close the socket. */
export function rejectUpgrade(socket, status, detail) {
  const body = JSON.stringify({ detail });
  try {
    socket.end(
      `HTTP/1.1 ${status} ${STATUS_TEXT[status] || 'Error'}\r\n`
      + 'Content-Type: application/json\r\nCache-Control: no-store\r\nConnection: close\r\n'
      + `Content-Length: ${Buffer.byteLength(body)}\r\n\r\n${body}`
    );
  } catch {
    // socket already gone
  }
  socket.destroy?.();
}

/**
 * Parse a comma-separated list of IPv4/IPv6 CIDRs (or single addresses) into a net.BlockList.
 * An unset or blank string defaults to loopback only (127.0.0.0/8 and ::1).
 * Invalid entries are logged and ignored (failing closed if none are valid).
 */
export function parseAllowCidrs(raw, logger = console.warn) {
  const effective = raw === undefined || raw === null || String(raw).trim() === ''
    ? DEFAULT_ALLOW_CIDRS
    : String(raw);

  const blockList = new net.BlockList();
  const items = effective.split(',').map((s) => s.trim()).filter(Boolean);

  for (const item of items) {
    const parts = item.split('/');
    if (parts.length > 2) {
      logger(`[auth] ignoring invalid CIDR entry: ${sanitizeLogValue(item)}`);
      continue;
    }
    const addr = parts[0].trim();
    const version = net.isIP(addr);
    if (version === 0) {
      logger(`[auth] ignoring invalid CIDR address: ${sanitizeLogValue(item)}`);
      continue;
    }
    const family = version === 4 ? 'ipv4' : 'ipv6';
    if (parts.length === 1) {
      blockList.addAddress(addr, family);
      continue;
    }
    const prefixStr = parts[1].trim();
    if (!/^\d+$/.test(prefixStr)) {
      logger(`[auth] ignoring invalid CIDR prefix: ${sanitizeLogValue(item)}`);
      continue;
    }
    const prefix = Number(prefixStr);
    const maxPrefix = version === 4 ? 32 : 128;
    if (prefix < 0 || prefix > maxPrefix) {
      logger(`[auth] ignoring out-of-range CIDR prefix: ${sanitizeLogValue(item)}`);
      continue;
    }
    blockList.addSubnet(addr, prefix, family);
  }

  return blockList;
}

function extractMappedIpv4(ipv6) {
  const dotted = ipv6.match(/^::ffff:(\d+\.\d+\.\d+\.\d+)$/i);
  if (dotted && net.isIP(dotted[1]) === 4) {
    return dotted[1];
  }
  const hex = ipv6.match(/^::ffff:([0-9a-f]{1,4}):([0-9a-f]{1,4})$/i);
  if (hex) {
    const hi = parseInt(hex[1], 16);
    const lo = parseInt(hex[2], 16);
    const candidate = `${(hi >> 8) & 0xff}.${hi & 0xff}.${(lo >> 8) & 0xff}.${lo & 0xff}`;
    if (net.isIP(candidate) === 4) {
      return candidate;
    }
  }
  return null;
}

/**
 * Check whether a socket remoteAddress belongs to the allowed BlockList (or CIDR string).
 * Handles IPv4, IPv6, IPv6 zone indices, and IPv4-mapped IPv6 addresses in both directions.
 */
export function isPeerAllowed(remoteAddress, allowListOrRaw, logger = console.warn) {
  if (!remoteAddress || typeof remoteAddress !== 'string') {
    return false;
  }
  const clean = remoteAddress.trim().replace(/%.*$/, '');
  const version = net.isIP(clean);
  if (version === 0) {
    return false;
  }
  const blockList = allowListOrRaw instanceof net.BlockList
    ? allowListOrRaw
    : parseAllowCidrs(allowListOrRaw, logger);

  if (version === 4) {
    return blockList.check(clean, 'ipv4') || blockList.check(`::ffff:${clean}`, 'ipv6');
  }

  if (blockList.check(clean, 'ipv6')) {
    return true;
  }
  const mappedV4 = extractMappedIpv4(clean);
  if (mappedV4) {
    return blockList.check(mappedV4, 'ipv4');
  }
  return false;
}

function getCookieValues(cookieHeader, name) {
  if (!cookieHeader || typeof cookieHeader !== 'string') return [];
  const values = [];
  const parts = cookieHeader.split(';');
  for (const part of parts) {
    const eq = part.indexOf('=');
    if (eq === -1) continue;
    const k = part.slice(0, eq).trim();
    if (k === name) {
      values.push(part.slice(eq + 1).trim());
      if (values.length >= 8) break;
    }
  }
  return values;
}

function drainSmallRequest(req, res) {
  const len = Number(req.headers['content-length'] || 0);
  if (Number.isFinite(len) && len <= 4096) {
    req.resume();
  } else {
    res.setHeader('Connection', 'close');
  }
}

function sendJson(req, res, status, payload) {
  drainSmallRequest(req, res);
  res.statusCode = status;
  res.setHeader('Content-Type', 'application/json');
  res.setHeader('Cache-Control', 'no-store');
  res.end(JSON.stringify(payload));
}

function normalizeUrlPath(rawPath) {
  try {
    const u = new URL(rawPath, 'http://localhost');
    const decoded = decodeURIComponent(u.pathname);
    return path.posix.normalize(decoded);
  } catch {
    return '';
  }
}


const ONE_SECOND = 1000;
const REVALIDATE_MS = 30 * ONE_SECOND;          // re-check a session's key with the fleet API at most this often
const CAMERA_GRACE_MS = 5 * 60 * ONE_SECOND;    // camera keeps working this long while the fleet API is unreachable
const SWEEP_MS = 30 * ONE_SECOND;
const PLUGIN_ID_RE = /^[a-z0-9][a-z0-9_-]{0,63}$/i;
// Plugin-served documents (e.g. report.html opened in a tab) get an opaque origin and no scripts.
const PLUGIN_RESPONSE_CSP = "sandbox; default-src 'none'; img-src 'self' data:; style-src 'unsafe-inline'";

function seconds(raw, fallback) {
  const n = Number(raw);
  return Number.isFinite(n) && n > 0 ? n : fallback;
}

function hashSid(sid) {
  return crypto.createHash('sha256').update(sid, 'utf8').digest('hex');
}

function pathOf(req) {
  const rawUrl = req.originalUrl || req.url || '/';
  const q = rawUrl.indexOf('?');
  const rawPath = q === -1 ? rawUrl : rawUrl.slice(0, q);
  return { rawPath, normPath: normalizeUrlPath(rawPath) };
}

function isUnder(p, prefix) {
  return p === prefix || p.startsWith(prefix + '/');
}

/**
 * Server-side login for the browser. The browser only ever holds an HttpOnly session cookie;
 * the operator key stays here and is added when requests are proxied to the fleet API.
 *
 * - POST /api/session (Authorization: Bearer <key>) checks the key with the fleet API's
 *   /api/v1/me (so tokens-file operators, accounts and plugin tokens all work), then sets the
 *   cookie. GET returns {operator, role, expires_at}; DELETE logs out.
 * - POST /api/auto-login: for AUTO_LOGIN_OPERATOR from a peer in AUTO_LOGIN_ALLOW_CIDRS, with the
 *   one key in AUTO_LOGIN_KEY_FILE. Never returns the key; refuses admin accounts.
 * - /api/v1/** (HTTP and WebSocket): with a session, the client's Authorization, Cookie and
 *   X-DroneOS-* headers are replaced by the session's key and X-DroneOS-Client: command-center.
 *   Without one, a request that brings its own bearer key goes through as it is (SDK clients).
 * - /camera/** needs a session whose key the fleet API still accepts.
 *
 * Sessions end after DRONEOS_WEB_SESSION_IDLE_S without activity (an open telemetry socket counts)
 * or DRONEOS_WEB_SESSION_MAX_S after login, and as soon as the fleet API rejects their key.
 * With DRONEOS_WEB_SESSIONS set they're kept in that file (mode 600) and survive a restart.
 *
 * Returns { middleware(req, res, next), upgrade(req, socket, head) -> handled?, close() }.
 * Run the Host/Origin guard (createOriginGuard) before both.
 */
export function createWebAuth(options = {}) {
  const env = options.env || process.env;
  const logger = options.logger || ((msg) => console.warn(msg));
  const now = options.now || Date.now;
  const fleetTarget = options.fleetTarget || env.FLEET_API_TARGET || 'http://127.0.0.1:8090';
  const cameraTarget = options.cameraTarget || env.CAMERA_PROXY_TARGET || 'http://127.0.0.1:8080';
  const idleMs = () => seconds(env.DRONEOS_WEB_SESSION_IDLE_S, 2 * 3600) * ONE_SECOND;
  const maxMs = () => seconds(env.DRONEOS_WEB_SESSION_MAX_S, 12 * 3600) * ONE_SECOND;
  const storeFile = typeof env.DRONEOS_WEB_SESSIONS === 'string' ? env.DRONEOS_WEB_SESSIONS.trim() : '';

  /** sha256(sid) -> {key, operator, role, created, lastSeen, validatedAt, sockets} */
  const sessions = new Map();

  // -- persistence -----------------------------------------------------------
  let saveTimer = null;
  function saveNow() {
    if (saveTimer) { clearTimeout(saveTimer); saveTimer = null; }
    if (!storeFile) return;
    const out = {};
    for (const [h, s] of sessions) {
      out[h] = { key: s.key, operator: s.operator, role: s.role, created: s.created, lastSeen: s.lastSeen, validatedAt: s.validatedAt };
    }
    const tmp = `${storeFile}.${crypto.randomBytes(6).toString('hex')}.tmp`;
    try {
      // A new file (wx), private from the start, then swapped in
      fs.writeFileSync(tmp, JSON.stringify({ version: 1, sessions: out }), { mode: 0o600, flag: 'wx' });
      fs.renameSync(tmp, storeFile);
    } catch (e) {
      try { fs.rmSync(tmp, { force: true }); } catch { /* nothing to clean */ }
      logger(`[auth] could not save sessions to ${sanitizeLogValue(storeFile)}: ${sanitizeLogValue(e.code || e.message)}`);
    }
  }
  function saveSoon() {
    if (!storeFile || saveTimer) return;
    saveTimer = setTimeout(saveNow, 5 * ONE_SECOND);
    saveTimer.unref?.();
  }
  function load() {
    if (!storeFile) return;
    let parsed;
    try {
      parsed = JSON.parse(fs.readFileSync(storeFile, 'utf8'));
    } catch (e) {
      if (e.code !== 'ENOENT') logger(`[auth] ignoring unreadable session file ${sanitizeLogValue(storeFile)}`);
      return;
    }
    for (const [h, s] of Object.entries(parsed?.sessions || {})) {
      if (!/^[0-9a-f]{64}$/.test(h) || !s || typeof s.key !== 'string' || !s.key
          || typeof s.operator !== 'string' || ![s.created, s.lastSeen, s.validatedAt].every(Number.isFinite)) continue;
      const rec = { key: s.key, operator: s.operator, role: String(s.role || ''), created: s.created,
        lastSeen: s.lastSeen, validatedAt: s.validatedAt, sockets: new Set() };
      if (!expired(rec)) sessions.set(h, rec);
    }
  }

  // -- sessions --------------------------------------------------------------
  function expired(rec) {
    const t = now();
    return t - rec.created >= maxMs() || (t - rec.lastSeen >= idleMs() && rec.sockets.size === 0);
  }
  function drop(h, reason) {
    const rec = sessions.get(h);
    if (!rec) return;
    sessions.delete(h);
    for (const sock of rec.sockets) sock.destroy();
    if (reason) logger(`[auth] session for ${sanitizeLogValue(rec.operator)} ended: ${reason}`);
    saveNow();
  }
  function lookup(req) {
    for (const sid of sessionCookieValues(req)) {
      if (!SESSION_ID_RE.test(sid)) continue;
      const h = hashSid(sid);
      const rec = sessions.get(h);
      if (!rec) continue;
      if (expired(rec)) { drop(h, 'expired'); continue; }
      return { h, rec };
    }
    return null;
  }
  function touch(rec) {
    rec.lastSeen = now();
    saveSoon();
  }
  const sweep = setInterval(() => {
    for (const [h, rec] of sessions) {
      if (now() - rec.created >= maxMs()) drop(h, 'expired');
      else if (rec.sockets.size > 0) {
        // Live telemetry or video on screen counts as activity; its key is still re-checked
        touch(rec);
        revalidate(h, rec).catch(() => {});
      } else if (expired(rec)) drop(h, 'expired');
    }
  }, options.sweepMs || SWEEP_MS);
  sweep.unref?.();

  // HTTPS if the socket is TLS, or every allowed origin for this Host is https (TLS ends in a proxy)
  function isHttps(req) {
    if (req.socket?.encrypted) return true;
    const host = String(req.headers.host || '').toLowerCase();
    const schemes = [...parseWebOrigins(env.DRONEOS_WEB_ORIGINS, () => {}).origins]
      .map((o) => new URL(o)).filter((u) => u.host.toLowerCase() === host).map((u) => u.protocol);
    return schemes.length > 0 && schemes.every((p) => p === 'https:');
  }
  function cookieFor(req, value, maxAgeS) {
    const secure = isHttps(req);
    const name = secure ? SECURE_SESSION_COOKIE : SESSION_COOKIE;
    return `${name}=${value}; Path=/; Max-Age=${maxAgeS}; HttpOnly; SameSite=Strict${secure ? '; Secure' : ''}`;
  }
  function info(rec) {
    return { operator: rec.operator, role: rec.role, expires_at: new Date(rec.created + maxMs()).toISOString() };
  }

  /** Ask the fleet API who a key belongs to: {status: 200, operator, role} | {status: 401} | {status: 503}. */
  async function whoIs(key) {
    try {
      const r = await fetch(new URL('/api/v1/me', fleetTarget), {
        headers: { Authorization: `Bearer ${key}`, 'X-DroneOS-Client': 'command-center' },
        signal: AbortSignal.timeout(5 * ONE_SECOND),
      });
      if (r.status === 401 || r.status === 403) return { status: 401 };
      if (!r.ok) return { status: 503 };
      const body = await r.json();
      if (typeof body?.operator !== 'string' || !body.operator) return { status: 503 };
      return { status: 200, operator: body.operator, role: String(body.role || '') };
    } catch {
      return { status: 503 };
    }
  }

  /** Re-check a session's key if it's stale; false (and the session is gone) if the fleet API rejects it. */
  async function revalidate(h, rec, { graceMs = Infinity } = {}) {
    if (now() - rec.validatedAt < REVALIDATE_MS) return true;
    // One /me check per session at a time
    if (!rec.checking) rec.checking = whoIs(rec.key).finally(() => { rec.checking = null; });
    const who = await rec.checking;
    if (who.status === 401) { drop(h, 'key rejected by the fleet API'); return false; }
    if (who.status === 200) {
      rec.validatedAt = now();
      rec.role = who.role;
      saveSoon();
      return true;
    }
    return now() - rec.validatedAt < graceMs;
  }

  function startSession(req, res, key, who) {
    for (const sid of sessionCookieValues(req)) {
      if (SESSION_ID_RE.test(sid)) drop(hashSid(sid));
    }
    // One operator's logins only ever push out that operator's own oldest sessions
    const own = [...sessions].filter(([, r]) => r.operator === who.operator);
    for (const [h] of own.slice(0, Math.max(0, own.length - MAX_SESSIONS_PER_OPERATOR + 1))) drop(h);
    if (sessions.size >= MAX_SESSIONS) {
      logger('[auth] login refused: too many sessions');
      return sendJson(req, res, 503, { detail: 'too many sessions; try again later' });
    }
    const sid = crypto.randomBytes(32).toString('hex');
    const t = now();
    const rec = { key, operator: who.operator, role: who.role, created: t, lastSeen: t, validatedAt: t, sockets: new Set() };
    sessions.set(hashSid(sid), rec);
    saveNow();
    res.setHeader('Set-Cookie', cookieFor(req, sid, Math.floor(maxMs() / ONE_SECOND)));
    return sendJson(req, res, 200, info(rec));
  }

  // -- proxies ---------------------------------------------------------------
  // A bearer-only request (SDK): its own key goes through; cookies and X-DroneOS-* audit headers don't
  function stripClientHeaders(req) {
    for (const k of Object.keys(req.headers)) {
      const lower = k.toLowerCase();
      if (lower === 'cookie' || lower.startsWith('x-droneos-')) delete req.headers[k];
    }
  }

  function setUpstreamHeaders(req, rec) {
    for (const k of Object.keys(req.headers)) {
      const lower = k.toLowerCase();
      if (lower === 'authorization' || lower === 'cookie'
          || (lower.startsWith('x-droneos-') && lower !== 'x-droneos-ui-plugin')) {
        delete req.headers[k];
      }
    }
    // The command center names the plugin UI a call is made for (audit only); keep it if it's a plain id
    const plugin = req.headers['x-droneos-ui-plugin'];
    if (typeof plugin !== 'string' || !PLUGIN_ID_RE.test(plugin)) delete req.headers['x-droneos-ui-plugin'];
    req.headers.authorization = `Bearer ${rec.key}`;
    req.headers['x-droneos-client'] = 'command-center';
  }

  const fleetProxy = createProxyMiddleware({
    target: fleetTarget,
    changeOrigin: true,
    ws: false,
    on: {
      proxyRes(proxyRes, req) {
        const hdrs = proxyRes.headers;
        delete hdrs['set-cookie'];
        for (const k of Object.keys(hdrs)) if (k.startsWith('access-control-')) delete hdrs[k];
        const { rawPath, normPath } = pathOf(req);
        if (isUnder(rawPath, '/api/v1/plugins') || isUnder(normPath, '/api/v1/plugins')) {
          delete hdrs['x-frame-options'];
          hdrs['content-security-policy'] = PLUGIN_RESPONSE_CSP;
          hdrs['x-content-type-options'] = 'nosniff';
        }
        const sess = req.droneosSession;
        if (proxyRes.statusCode === 401 && sess) {
          sess.rec.validatedAt = 0;
          revalidate(sess.h, sess.rec).catch(() => {});
        }
      },
    },
  });
  const cameraProxy = createProxyMiddleware({
    target: cameraTarget,
    changeOrigin: true,
    pathRewrite: { '^/camera': '' },
  });

  // -- endpoints -------------------------------------------------------------
  async function sessionEndpoint(req, res) {
    if (req.method === 'POST') {
      const key = bearerOf(req);
      if (!key) return sendJson(req, res, 401, { detail: 'invalid key' });
      const who = await whoIs(key);
      if (who.status === 401) return sendJson(req, res, 401, { detail: 'invalid key' });
      if (who.status !== 200) return sendJson(req, res, 503, { detail: 'fleet API unreachable' });
      return startSession(req, res, key, who);
    }
    if (req.method === 'GET') {
      // Not logged in is a normal answer on page load, not an error
      const s = lookup(req);
      if (!s || !(await revalidate(s.h, s.rec))) return sendJson(req, res, 200, { operator: null, role: null });
      touch(s.rec);
      return sendJson(req, res, 200, info(s.rec));
    }
    if (req.method === 'DELETE') {
      for (const sid of sessionCookieValues(req)) {
        if (SESSION_ID_RE.test(sid)) drop(hashSid(sid));
      }
      drainSmallRequest(req, res);
      const secure = isHttps(req);
      res.statusCode = 204;
      res.setHeader('Set-Cookie', [
        `${SESSION_COOKIE}=; Path=/; Max-Age=0; HttpOnly; SameSite=Strict${secure ? '; Secure' : ''}`,
        ...(secure ? [`${SECURE_SESSION_COOKIE}=; Path=/; Max-Age=0; HttpOnly; SameSite=Strict; Secure`] : []),
      ]);
      res.setHeader('Cache-Control', 'no-store');
      res.end();
      return undefined;
    }
    return sendJson(req, res, 405, { detail: 'method not allowed' });
  }

  async function autoLogin(req, res) {
    if (req.method !== 'POST') return sendJson(req, res, 405, { detail: 'method not allowed' });
    const off = (why) => {
      if (why) logger(`[auth] auto-login refused: ${why}`);
      return sendJson(req, res, 404, { detail: 'auto-login off' });
    };
    const name = typeof env.AUTO_LOGIN_OPERATOR === 'string' ? env.AUTO_LOGIN_OPERATOR.trim() : '';
    if (!name) return off('');
    const peer = req.socket ? req.socket.remoteAddress : '';
    if (!isPeerAllowed(peer, getBlockList(), logger)) return off(`peer ${sanitizeLogValue(peer || 'unknown')} not in AUTO_LOGIN_ALLOW_CIDRS`);
    const file = (typeof env.AUTO_LOGIN_KEY_FILE === 'string' && env.AUTO_LOGIN_KEY_FILE.trim()) || DEFAULT_AUTO_LOGIN_KEY_FILE;
    let key = '';
    try {
      key = fs.readFileSync(file, 'utf8').trim();
    } catch {
      return off(`key file ${sanitizeLogValue(file)} unreadable`);
    }
    if (!key || /\s/.test(key)) return off(`key file ${sanitizeLogValue(file)} doesn't hold one key`);
    const who = await whoIs(key);
    if (who.status === 401) return off('the fleet API rejects the key in AUTO_LOGIN_KEY_FILE');
    if (who.status !== 200) return sendJson(req, res, 503, { detail: 'fleet API unreachable' });
    if (who.operator !== name) return off(`the key belongs to ${sanitizeLogValue(who.operator)}, not AUTO_LOGIN_OPERATOR`);
    if (who.role === 'admin') {
      logger(`[auth] auto-login refused: ${sanitizeLogValue(name)} is an admin; admins log in with their key`);
      return sendJson(req, res, 403, { detail: 'auto-login refuses admin accounts' });
    }
    return startSession(req, res, key, who);
  }

  let cachedCidrRaw = Symbol('uninitialized');
  let cachedBlockList = null;
  function getBlockList() {
    const raw = env.AUTO_LOGIN_ALLOW_CIDRS;
    if (raw !== cachedCidrRaw || !cachedBlockList) {
      cachedCidrRaw = raw;
      cachedBlockList = parseAllowCidrs(raw, logger);
    }
    return cachedBlockList;
  }

  async function handle(req, res, next) {
    const { rawPath, normPath } = pathOf(req);
    if (rawPath === '/api/session' || normPath === '/api/session') return sessionEndpoint(req, res);
    if (rawPath === '/api/auto-login' || normPath === '/api/auto-login') return autoLogin(req, res);

    if (isUnder(rawPath, '/api/v1') || isUnder(normPath, '/api/v1')) {
      const s = lookup(req);
      if (s) {
        touch(s.rec);
        setUpstreamHeaders(req, s.rec);
        req.droneosSession = s;
      } else if (bearerOf(req)) {
        stripClientHeaders(req);
      } else {
        return sendJson(req, res, 401, { detail: 'not logged in' });
      }
      return fleetProxy(req, res, next);
    }

    if (rawPath.startsWith('/camera') || normPath.startsWith('/camera')) {
      const s = lookup(req);
      if (!s || !(await revalidate(s.h, s.rec, { graceMs: CAMERA_GRACE_MS }))) {
        return sendJson(req, res, 401, { detail: 'unauthorized' });
      }
      if (!isUnder(rawPath, '/camera') || rawPath !== normPath) return sendJson(req, res, 404, { detail: 'not found' });
      touch(s.rec);
      delete req.headers.cookie;
      delete req.headers.authorization;
      // A video stream belongs to the session: logout, expiry or a revoked key ends it
      const sock = req.socket;
      s.rec.sockets.add(sock);
      res.once('close', () => s.rec.sockets.delete(sock));
      return cameraProxy(req, res, next);
    }
    return next();
  }

  function middleware(req, res, next) {
    handle(req, res, next).catch((e) => {
      logger(`[auth] ${sanitizeLogValue(e?.message || e)}`);
      if (!res.headersSent) sendJson(req, res, 500, { detail: 'internal error' });
    });
  }

  /** WebSocket handshake for /api/v1/** (after the guard); false if the path isn't ours. */
  function upgrade(req, socket, head) {
    const { rawPath, normPath } = pathOf(req);
    if (!isUnder(rawPath, '/api/v1') || rawPath !== normPath) return false;
    const s = lookup(req);
    if (s) {
      touch(s.rec);
      setUpstreamHeaders(req, s.rec);
      s.rec.sockets.add(socket);
      socket.once('close', () => s.rec.sockets.delete(socket));
    } else if (bearerOf(req)) {
      stripClientHeaders(req);
    } else {
      rejectUpgrade(socket, 401, 'not logged in');
      return true;
    }
    fleetProxy.upgrade(req, socket, head);
    return true;
  }

  load();
  return {
    middleware,
    upgrade,
    close() { clearInterval(sweep); saveNow(); },
  };
}
