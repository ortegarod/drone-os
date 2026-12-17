import http from 'node:http';
import fs from 'node:fs';
import path from 'node:path';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const outDir = path.resolve(__dirname, '..', 'out');
const require = createRequire(import.meta.url);

function parseArgs(argv) {
  let screenshotDir = '/tmp/docs-verify';
  for (let i = 0; i < argv.length; i += 1) {
    const arg = argv[i];
    if (arg === '--out' && argv[i + 1]) {
      screenshotDir = path.resolve(argv[i + 1]);
      i += 1;
    } else if (arg.startsWith('--out=')) {
      screenshotDir = path.resolve(arg.slice('--out='.length));
    }
  }
  return { screenshotDir };
}

function loadPlaywright() {
  const candidates = [
    process.env.PLAYWRIGHT_PATH,
    '/tmp/shot/node_modules/playwright',
    path.resolve(__dirname, '../../web_interface/frontend/node_modules/playwright'),
    'playwright',
  ].filter(Boolean);

  const errors = [];
  for (const candidate of candidates) {
    try {
      return require(candidate);
    } catch (err) {
      errors.push(`${candidate}: ${err.message}`);
    }
  }
  throw new Error(`Unable to resolve playwright.\n${errors.join('\n')}`);
}

const MIME = {
  '.html': 'text/html; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.js': 'application/javascript; charset=utf-8',
  '.json': 'application/json; charset=utf-8',
  '.xml': 'application/xml; charset=utf-8',
  '.txt': 'text/plain; charset=utf-8',
  '.svg': 'image/svg+xml',
  '.png': 'image/png',
  '.webp': 'image/webp',
  '.jpg': 'image/jpeg',
  '.jpeg': 'image/jpeg',
  '.gif': 'image/gif',
  '.ico': 'image/x-icon',
  '.woff2': 'font/woff2',
  '.mp4': 'video/mp4',
};

function resolveFile(urlPath) {
  const safePath = path
    .normalize(decodeURIComponent(urlPath))
    .replace(/^([/\\]|\.\.(\/|\\|$))+/, '');
  const full = path.join(outDir, safePath);
  if (!full.startsWith(outDir)) return null;
  if (fs.existsSync(full) && fs.statSync(full).isFile()) return full;
  if (fs.existsSync(`${full}.html`) && fs.statSync(`${full}.html`).isFile()) {
    return `${full}.html`;
  }
  const indexHtml = path.join(full, 'index.html');
  if (fs.existsSync(indexHtml) && fs.statSync(indexHtml).isFile()) return indexHtml;
  return null;
}

function startStaticServer() {
  const server = http.createServer((req, res) => {
    const parsed = new URL(req.url || '/', 'http://127.0.0.1');
    const pathname = parsed.pathname;

    if (pathname === '/docs' || pathname === '/docs/') {
      res.writeHead(302, { Location: '/docs/getting-started/overview' });
      res.end();
      return;
    }

    const file = resolveFile(pathname);
    if (!file) {
      const notFound = resolveFile('/404.html');
      res.writeHead(404, { 'Content-Type': 'text/html; charset=utf-8' });
      res.end(notFound ? fs.readFileSync(notFound) : 'Not Found');
      return;
    }

    const ext = path.extname(file).toLowerCase();
    const contentType = MIME[ext] || 'application/octet-stream';
    const stat = fs.statSync(file);
    const range = req.headers.range;
    if (range) {
      const m = /^bytes=(\d*)-(\d*)$/.exec(range);
      if (m) {
        const start = m[1] ? parseInt(m[1], 10) : 0;
        const end = m[2] ? parseInt(m[2], 10) : stat.size - 1;
        res.writeHead(206, {
          'Content-Type': contentType,
          'Content-Range': `bytes ${start}-${end}/${stat.size}`,
          'Accept-Ranges': 'bytes',
          'Content-Length': end - start + 1,
        });
        fs.createReadStream(file, { start, end }).pipe(res);
        return;
      }
    }
    res.writeHead(200, {
      'Content-Type': contentType,
      'Content-Length': stat.size,
      'Accept-Ranges': 'bytes',
    });
    fs.createReadStream(file).pipe(res);
  });

  return new Promise((resolve, reject) => {
    server.once('error', reject);
    server.listen(0, '127.0.0.1', () => {
      const address = server.address();
      resolve({ server, port: address.port });
    });
  });
}

const ROUTES = [
  { route: '/', slug: 'home', expectedStatus: 200 },
  { route: '/docs/getting-started/overview', slug: 'docs-overview', expectedStatus: 200 },
  { route: '/docs/getting-started/quick-start', slug: 'docs-quick-start', expectedStatus: 200 },
  { route: '/docs/web-interface/command-center', slug: 'docs-command-center', expectedStatus: 200 },
  { route: '/docs/operations/bvlos-safety', slug: 'docs-bvlos-safety', expectedStatus: 200 },
  { route: '/docs/roadmap/overview', slug: 'docs-roadmap', expectedStatus: 200 },
  { route: '/docs/changelog/overview', slug: 'docs-changelog', expectedStatus: 200 },
  { route: '/does-not-exist-404', slug: 'not-found-404', expectedStatus: 404 },
];

const VIEWPORTS = [
  { name: 'desktop', width: 1440, height: 900 },
  { name: 'mobile', width: 390, height: 844 },
];

const THEME_ROUTES = [
  { route: '/', slug: 'home' },
  { route: '/docs/getting-started/overview', slug: 'docs-overview' },
];

const { screenshotDir } = parseArgs(process.argv.slice(2));

if (!fs.existsSync(path.join(outDir, 'index.html'))) {
  console.error(`Static export missing at ${outDir}. Run "npm run build" first.`);
  process.exit(1);
}

fs.mkdirSync(screenshotDir, { recursive: true });

const { chromium } = loadPlaywright();
const { server, port } = await startStaticServer();
const baseUrl = `http://127.0.0.1:${port}`;
const failures = [];
let checksPassed = 0;

function assert(condition, message) {
  if (!condition) {
    failures.push(message);
  } else {
    checksPassed += 1;
  }
}

async function ensureImagesLoaded(page) {
  await page.evaluate(async () => {
    const imgs = Array.from(document.images);
    for (const img of imgs) {
      if (img.loading === 'lazy') {
        img.loading = 'eager';
      }
    }
    await Promise.all(
      imgs.map((img) => {
        if (img.complete) return Promise.resolve();
        return new Promise((resolve) => {
          img.addEventListener('load', resolve, { once: true });
          img.addEventListener('error', resolve, { once: true });
          setTimeout(resolve, 5000);
        });
      }),
    );
  });

  return page.evaluate(() =>
    Array.from(document.images).map((img) => ({
      src: img.currentSrc || img.getAttribute('src') || '',
      complete: img.complete,
      naturalWidth: img.naturalWidth,
      naturalHeight: img.naturalHeight,
    })),
  );
}

async function verifyRoute(browser, { route, slug, expectedStatus }, viewport, theme = 'dark') {
  const label = `[${viewport.name} ${viewport.width}x${viewport.height}][${theme}] ${route}`;
  const context = await browser.newContext({
    viewport: { width: viewport.width, height: viewport.height },
    colorScheme: theme,
  });

  await context.addInitScript((desiredTheme) => {
    try {
      window.localStorage.setItem('theme', desiredTheme);
    } catch {
      // ignore storage errors on opaque frames
    }
  }, theme);

  const page = await context.newPage();
  const pageErrors = [];
  const consoleErrors = [];
  const targetUrl = `${baseUrl}${route}`;

  page.on('pageerror', (err) => {
    pageErrors.push(err.message || String(err));
  });

  page.on('console', (msg) => {
    if (msg.type() !== 'error') return;
    const text = msg.text();
    const locUrl = msg.location()?.url || '';
    if (
      expectedStatus === 404 &&
      locUrl === targetUrl &&
      text.includes('status of 404')
    ) {
      return;
    }
    consoleErrors.push(`${text}${locUrl ? ` (${locUrl})` : ''}`);
  });

  const response = await page.goto(targetUrl, { waitUntil: 'networkidle' });
  await page.waitForTimeout(150);

  assert(
    response && response.status() === expectedStatus,
    `${label}: expected HTTP ${expectedStatus}, got ${response ? response.status() : 'no response'}`,
  );

  assert(
    pageErrors.length === 0,
    `${label}: unexpected pageerror(s): ${pageErrors.join(' | ')}`,
  );

  assert(
    consoleErrors.length === 0,
    `${label}: unexpected console error(s): ${consoleErrors.join(' | ')}`,
  );

  const images = await ensureImagesLoaded(page);
  const brokenImages = images.filter((img) => !img.complete || img.naturalWidth <= 0);
  assert(
    brokenImages.length === 0,
    `${label}: broken image(s): ${brokenImages.map((i) => i.src).join(', ')}`,
  );

  const metrics = await page.evaluate(() => {
    const docEl = document.documentElement;
    const nav = document.querySelector('header nav');
    const footer = document.querySelector('footer');
    const sidebar = document.getElementById('nd-sidebar');
    return {
      scrollWidth: docEl.scrollWidth,
      innerWidth: window.innerWidth,
      isDarkClass: docEl.classList.contains('dark'),
      bodyBg: window.getComputedStyle(document.body).backgroundColor,
      navText: nav ? nav.textContent || '' : '',
      headerText: document.querySelector('header')?.textContent || '',
      footerText: footer ? footer.textContent || '' : '',
      footerHrefs: footer
        ? Array.from(footer.querySelectorAll('a')).map((a) => a.getAttribute('href') || '')
        : [],
      sidebarHeight: sidebar ? sidebar.getBoundingClientRect().height : null,
    };
  });

  assert(
    metrics.scrollWidth <= metrics.innerWidth + 2,
    `${label}: horizontal overflow detected (scrollWidth=${metrics.scrollWidth}, innerWidth=${metrics.innerWidth})`,
  );

  if (theme === 'dark') {
    assert(metrics.isDarkClass, `${label}: expected html.dark class in dark mode`);
  } else {
    assert(!metrics.isDarkClass, `${label}: expected html without .dark class in light mode`);
  }

  if (route === '/') {
    if (viewport.name === 'desktop') {
      assert(
        metrics.navText.includes('Docs') && metrics.navText.includes('GitHub'),
        `${label}: top <nav> must include "Docs" and "GitHub" (got "${metrics.navText.trim()}")`,
      );
      assert(
        !/roadmap/i.test(metrics.navText),
        `${label}: top <nav> must NOT contain "Roadmap" (got "${metrics.navText.trim()}")`,
      );
    } else {
      assert(
        !/roadmap/i.test(metrics.headerText),
        `${label}: mobile <header> must NOT contain "Roadmap"`,
      );
    }

    assert(
      metrics.footerText.includes('Roadmap') &&
        metrics.footerText.includes('Changelog') &&
        metrics.footerHrefs.includes('/docs/roadmap/overview') &&
        metrics.footerHrefs.includes('/docs/changelog/overview'),
      `${label}: Footer must contain Roadmap (/docs/roadmap/overview) and Changelog (/docs/changelog/overview)`,
    );
  }

  if (route.startsWith('/docs/') && viewport.name === 'desktop') {
    assert(
      metrics.sidebarHeight !== null && metrics.sidebarHeight >= 700,
      `${label}: expected #nd-sidebar height >= 700px on desktop, got ${metrics.sidebarHeight}`,
    );
  }

  const shotName = `${slug}-${viewport.name}-${theme}.png`;
  await page.screenshot({
    path: path.join(screenshotDir, shotName),
    fullPage: false,
  });

  await context.close();
  return metrics;
}

let browser;
try {
  browser = await chromium.launch({ headless: true });

  for (const viewport of VIEWPORTS) {
    for (const routeSpec of ROUTES) {
      await verifyRoute(browser, routeSpec, viewport, 'dark');
    }
  }

  const desktopViewport = VIEWPORTS[0];
  for (const themeRoute of THEME_ROUTES) {
    const darkMetrics = await verifyRoute(
      browser,
      { ...themeRoute, expectedStatus: 200 },
      desktopViewport,
      'dark',
    );
    const lightMetrics = await verifyRoute(
      browser,
      { ...themeRoute, expectedStatus: 200 },
      desktopViewport,
      'light',
    );
    assert(
      darkMetrics.bodyBg !== lightMetrics.bodyBg,
      `[theme-diff] ${themeRoute.route}: expected distinct body background between dark (${darkMetrics.bodyBg}) and light (${lightMetrics.bodyBg})`,
    );
  }
} finally {
  if (browser) await browser.close();
  await new Promise((resolve) => server.close(resolve));
}

if (failures.length > 0) {
  console.error(`\nSite verification FAILED (${failures.length} failure(s)):\n`);
  for (const f of failures) {
    console.error(`  - ${f}`);
  }
  process.exit(1);
}

console.log(
  `Verified ${ROUTES.length} routes across desktop (1440x900) & mobile (390x844) + dark/light themes (${checksPassed} assertions passed). Screenshots saved to ${screenshotDir}`,
);
