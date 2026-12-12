// The page plugin UIs run in: /plugin-frame.html plus its runtime (src/plugin-runtime), loaded in
// an <iframe sandbox="allow-scripts"> by the command center. The runtime is bundled with esbuild
// (not as a Vite page) so it's the same in dev, tests and production: no dev client or inline
// script that the frame's Content-Security-Policy would have to allow.
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import { parseWebOrigins } from './auth.mjs';

const HERE = path.dirname(fileURLToPath(import.meta.url));
export const FRAME_PAGE = '/plugin-frame.html';
const FRAME_DIR = '/plugin-frame/';
const DIST_DIR = path.join(HERE, 'dist', 'plugin-frame');

function esbuildOptions() {
  return {
    entryPoints: { runtime: path.join(HERE, 'src', 'plugin-runtime', 'main.tsx') },
    bundle: true,
    format: 'esm',
    target: 'es2020',
    jsx: 'automatic',
    loader: { '.woff2': 'dataurl' },
    outdir: 'out',
    write: false,
    minify: true,
    sourcemap: false,
    legalComments: 'none',
    define: { 'process.env.NODE_ENV': '"production"' },
    logLevel: 'silent',
  };
}

function hashOf(buf) {
  let h = 0;
  for (const b of buf) h = (h * 31 + b) >>> 0;
  return h.toString(36);
}

function filesFrom(outputFiles) {
  const js = outputFiles.find((f) => f.path.endsWith('.js'));
  const css = outputFiles.find((f) => f.path.endsWith('.css'));
  const v = hashOf(js.contents) + (css ? hashOf(css.contents) : '');
  const html = '<!DOCTYPE html>\n<html><head><meta charset="utf-8">'
    + (css ? `<link rel="stylesheet" href="${FRAME_DIR}runtime.css?v=${v}">` : '')
    + `</head><body><div id="root"></div><script type="module" src="${FRAME_DIR}runtime.js?v=${v}"></script></body></html>\n`;
  return {
    'index.html': Buffer.from(html),
    'runtime.js': Buffer.from(js.contents),
    ...(css ? { 'runtime.css': Buffer.from(css.contents) } : {}),
  };
}

/** Bundle the frame: {'index.html', 'runtime.js', 'runtime.css'} -> contents. */
export async function buildPluginFrame() {
  const esbuild = await import('esbuild');
  const r = await esbuild.build(esbuildOptions());
  return filesFrom(r.outputFiles);
}

/** Vite plugin: writes the frame into dist/plugin-frame/ on `vite build`. */
export function pluginFrameBuild() {
  return {
    name: 'droneos-plugin-frame',
    apply: 'build',
    async closeBundle() {
      const files = await buildPluginFrame();
      fs.mkdirSync(DIST_DIR, { recursive: true });
      for (const [name, contents] of Object.entries(files)) fs.writeFileSync(path.join(DIST_DIR, name), contents);
    },
  };
}

/** The allowed origins (DRONEOS_WEB_ORIGINS) for the request's Host, which the guard already checked. */
function selfOrigins(req, env) {
  const host = String(req.headers.host || '').toLowerCase();
  const all = [...parseWebOrigins(env.DRONEOS_WEB_ORIGINS, () => {}).origins];
  const mine = all.filter((o) => new URL(o).host.toLowerCase() === host);
  return mine.length > 0 ? mine.join(' ') : "'none'";
}

/**
 * The frame page's policy: sandboxed even if opened on its own, scripts only from this server and
 * blob: (the plugin module), no network at all (every call goes through the host), and only the
 * command center may frame it.
 */
export function frameCsp(origin) {
  // origin: the command center's own origin(s), space-separated
  return [
    'sandbox allow-scripts',
    "default-src 'none'",
    `script-src ${origin} blob:`,
    `style-src ${origin} 'unsafe-inline'`,
    'img-src blob: data:',
    'font-src data:',
    "connect-src 'none'",
    "form-action 'none'",
    "base-uri 'none'",
    `frame-ancestors ${origin}`,
  ].join('; ');
}

/**
 * Serves /plugin-frame.html and /plugin-frame/runtime.{js,css}. In production from dist/plugin-frame
 * (built by `vite build`); with { dev: true } bundled on demand. Mount after the Host/Origin guard.
 */
export function createPluginFrameMiddleware({ dev = false, env = process.env } = {}) {
  let devBuild = null;
  let devBuiltAt = 0;
  async function files() {
    if (!dev) return null;
    if (!devBuild || Date.now() - devBuiltAt > 2000) {
      devBuiltAt = Date.now();
      devBuild = buildPluginFrame();
    }
    return devBuild;
  }
  async function read(name) {
    if (dev) return (await files())[name] || null;
    try {
      return fs.readFileSync(path.join(DIST_DIR, name));
    } catch {
      return null;
    }
  }

  return function pluginFrame(req, res, next) {
    const p = String(req.url || '').split('?')[0];
    let name = null;
    if (p === FRAME_PAGE) name = 'index.html';
    else if (p === `${FRAME_DIR}runtime.js`) name = 'runtime.js';
    else if (p === `${FRAME_DIR}runtime.css`) name = 'runtime.css';
    if (!name) return next();
    if (req.method !== 'GET' && req.method !== 'HEAD') {
      res.statusCode = 405;
      return res.end();
    }
    read(name).then((body) => {
      if (!body) {
        res.statusCode = 404;
        res.setHeader('Content-Type', 'text/plain; charset=utf-8');
        return res.end('plugin frame not built (npm run build)\n');
      }
      res.setHeader('X-Content-Type-Options', 'nosniff');
      res.setHeader('Cache-Control', name === 'index.html' ? 'no-cache' : 'public, max-age=31536000, immutable');
      if (name === 'index.html') {
        res.removeHeader('X-Frame-Options');
        res.setHeader('Content-Security-Policy', frameCsp(selfOrigins(req, env)));
        res.setHeader('Content-Type', 'text/html; charset=utf-8');
      } else {
        // The frame has an opaque origin, so its module script is a cross-origin (CORS) load.
        // These two files are public and never sent with credentials.
        res.setHeader('Access-Control-Allow-Origin', '*');
        res.setHeader('Content-Type', name.endsWith('.js') ? 'text/javascript; charset=utf-8' : 'text/css; charset=utf-8');
      }
      res.statusCode = 200;
      res.end(req.method === 'HEAD' ? undefined : body);
      return undefined;
    }).catch((e) => {
      console.warn(`[plugin-frame] build failed: ${e?.message || e}`);
      if (!res.headersSent) { res.statusCode = 500; res.end(); }
    });
    return undefined;
  };
}
