import crypto from 'node:crypto';
import fs from 'node:fs';
import net from 'node:net';
import path from 'node:path';

export const DEFAULT_ALLOW_CIDRS = '127.0.0.0/8,::1';
export const SESSION_COOKIE = 'droneos_session';

const MAX_SESSIONS = 1024;
const SESSION_ID_RE = /^[0-9a-f]{64}$/;

function sanitizeLogValue(val) {
  return String(val ?? '').replace(/[\r\n\t]/g, ' ').slice(0, 128);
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

function readTokenEntries(filePath) {
  const parsed = JSON.parse(fs.readFileSync(filePath, 'utf8'));
  if (!parsed || typeof parsed !== 'object' || Array.isArray(parsed)) {
    throw new Error('invalid tokens structure');
  }
  const entries = [];
  for (const [k, op] of Object.entries(parsed)) {
    if (typeof k === 'string' && k.length > 0 && typeof op === 'string' && op.length > 0) {
      entries.push([k, op]);
    }
  }
  return entries;
}

function sha256(value) {
  return crypto.createHash('sha256').update(value, 'utf8').digest();
}

function isValidTokenInFile(candidateKey, tokensFile) {
  if (!candidateKey || typeof candidateKey !== 'string') return false;
  const file = typeof tokensFile === 'string' ? tokensFile.trim() : '';
  if (!file) return false;
  let entries;
  try {
    entries = readTokenEntries(file);
  } catch {
    return false;
  }
  const candidateDigest = sha256(candidateKey);
  let matched = false;
  for (const [k] of entries) {
    const keyDigest = sha256(k);
    if (crypto.timingSafeEqual(keyDigest, candidateDigest) && k === candidateKey) {
      matched = true;
    }
  }
  return matched;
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

/**
 * Shared Connect/Express middleware implementing:
 * - GET /api/auto-login (TCP peer CIDR allowlist + AUTO_LOGIN_OPERATOR)
 * - POST /api/session and DELETE /api/session (HttpOnly, SameSite=Strict session cookie)
 * - /camera request session + live token-file gate
 */
export function createAuthMiddleware(options = {}) {
  const env = options.env || process.env;
  const logger = options.logger || ((msg) => console.warn(msg));
  const sessions = new Map();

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

  return function authMiddleware(req, res, next) {
    const rawUrl = req.originalUrl || req.url || '/';
    const qIdx = rawUrl.indexOf('?');
    const rawPath = qIdx === -1 ? rawUrl : rawUrl.slice(0, qIdx);
    const normPath = normalizeUrlPath(rawPath);

    // 1. Auto-login endpoint
    if (rawPath === '/api/auto-login' || normPath === '/api/auto-login') {
      if (req.method !== 'GET') {
        return sendJson(req, res, 405, { detail: 'method not allowed' });
      }
      const name = typeof env.AUTO_LOGIN_OPERATOR === 'string' ? env.AUTO_LOGIN_OPERATOR.trim() : '';
      if (!name) {
        return sendJson(req, res, 404, { detail: 'auto-login off' });
      }

      const peer = req.socket ? req.socket.remoteAddress : '';
      if (!isPeerAllowed(peer, getBlockList(), logger)) {
        logger(`[auth] auto-login refused for peer ${sanitizeLogValue(peer || 'unknown')}`);
        return sendJson(req, res, 404, { detail: 'auto-login off' });
      }

      const file = typeof env.FLEET_API_TOKENS === 'string' ? env.FLEET_API_TOKENS.trim() : '';
      if (!file) {
        logger('[auth] auto-login refused: tokens file path unset');
        return sendJson(req, res, 404, { detail: 'auto-login off' });
      }

      let entries;
      try {
        entries = readTokenEntries(file);
      } catch {
        return sendJson(req, res, 500, { detail: 'failed to read tokens' });
      }
      const match = entries.find(([, op]) => op === name);
      if (!match) {
        return sendJson(req, res, 404, { detail: 'no key for ' + name });
      }
      return sendJson(req, res, 200, { key: match[0] });
    }

    // 2. Camera session endpoint
    if (rawPath === '/api/session' || normPath === '/api/session') {
      const secureFlag = req.socket && req.socket.encrypted ? '; Secure' : '';

      if (req.method === 'POST') {
        const authHeader = typeof req.headers.authorization === 'string' ? req.headers.authorization : '';
        const m = authHeader.match(/^Bearer\s+(.+)$/i);
        const key = m ? m[1].trim() : '';
        if (!key || !isValidTokenInFile(key, env.FLEET_API_TOKENS)) {
          return sendJson(req, res, 401, { detail: 'unauthorized' });
        }

        for (const oldSid of getCookieValues(req.headers.cookie, SESSION_COOKIE)) {
          sessions.delete(oldSid);
        }
        while (sessions.size >= MAX_SESSIONS) {
          const oldest = sessions.keys().next().value;
          if (oldest === undefined) break;
          sessions.delete(oldest);
        }

        const sid = crypto.randomBytes(32).toString('hex');
        sessions.set(sid, key);

        drainSmallRequest(req, res);
        res.statusCode = 204;
        res.setHeader('Set-Cookie', `${SESSION_COOKIE}=${sid}; Path=/; HttpOnly; SameSite=Strict${secureFlag}`);
        res.setHeader('Cache-Control', 'no-store');
        res.end();
        return;
      }

      if (req.method === 'DELETE') {
        for (const oldSid of getCookieValues(req.headers.cookie, SESSION_COOKIE)) {
          sessions.delete(oldSid);
        }
        drainSmallRequest(req, res);
        res.statusCode = 204;
        res.setHeader(
          'Set-Cookie',
          `${SESSION_COOKIE}=; Path=/; Max-Age=0; HttpOnly; SameSite=Strict${secureFlag}`
        );
        res.setHeader('Cache-Control', 'no-store');
        res.end();
        return;
      }

      return sendJson(req, res, 405, { detail: 'method not allowed' });
    }

    // 3. Camera stream/snapshot proxy gate
    if (rawPath.startsWith('/camera') || normPath.startsWith('/camera')) {
      const candidates = getCookieValues(req.headers.cookie, SESSION_COOKIE);
      let authorized = false;
      for (const sid of candidates) {
        if (!SESSION_ID_RE.test(sid)) continue;
        const key = sessions.get(sid);
        if (!key) continue;
        if (isValidTokenInFile(key, env.FLEET_API_TOKENS)) {
          authorized = true;
          break;
        }
        sessions.delete(sid);
      }

      if (!authorized) {
        return sendJson(req, res, 401, { detail: 'unauthorized' });
      }

      if (!(rawPath === '/camera' || rawPath.startsWith('/camera/'))) {
        return sendJson(req, res, 404, { detail: 'not found' });
      }

      return next();
    }

    return next();
  };
}
