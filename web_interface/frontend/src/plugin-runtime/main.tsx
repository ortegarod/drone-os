// Runs inside a plugin UI frame (iframe sandbox="allow-scripts": opaque origin, no cookies, no
// storage, CSP connect-src 'none'). Gives the plugin's module the same window.DroneOS and ctx it
// had in the page, but every fleet API call, map action and toast is a message to the command
// center, which checks it against what this plugin may do and makes the call itself.
import React, { useEffect, useRef, useState } from 'react';
import { createRoot } from 'react-dom/client';
import { DroneOSUi } from '../components/ui';
import type { AppCtx, MapHandlers, Shape } from '../command/apps/registry';
import { FrameCtx, FrameMessage, FrameView, HostMessage, PROTOCOL_VERSION } from './protocol';
import '../styles/tokens.css';
import '../App.css';
import '../command/CommandCenter.css';
import './frame.css';

class PluginApiError extends Error {
  status: number;
  constructor(status: number, message: string) {
    super(message);
    this.status = status;
  }
}

let port: MessagePort | null = null;
const post = (m: FrameMessage) => port?.postMessage({ v: PROTOCOL_VERSION, ...m });
const fail = (message: string) => post({ type: 'error', message: String(message).slice(0, 300) });

// -- calls that wait for an answer from the host ----------------------------------
let nextId = 1;
const waiting = new Map<number, (m: HostMessage) => void>();
function request<T extends HostMessage>(m: FrameMessage & { id: number }): Promise<T> {
  return new Promise(resolve => {
    waiting.set(m.id, r => resolve(r as T));
    post(m);
  });
}

async function api<T = any>(method: string, path: string, body?: unknown): Promise<T> {
  const r = await request<Extract<HostMessage, { type: 'rpc-result' }>>({ type: 'rpc', id: nextId++, method, path, body });
  if (!r.ok) throw new PluginApiError(r.status, r.detail || `HTTP ${r.status}`);
  return r.body as T;
}

const blobs = new Map<string, Promise<string>>();
function blobUrl(path: string): Promise<string> {
  if (!blobs.has(path)) {
    blobs.set(path, request<Extract<HostMessage, { type: 'blob-result' }>>({ type: 'blob', id: nextId++, path })
      .then(r => {
        if (!r.ok || !(r.blob instanceof Blob)) throw new Error(r.detail || 'not found');
        return URL.createObjectURL(r.blob);
      })
      .catch(e => { blobs.delete(path); throw e; }));
  }
  return blobs.get(path)!;
}

(window as any).DroneOS = {
  React,
  h: React.createElement,
  api,
  blobUrl,
  command: () => Promise.reject(new Error('DroneOS.command is not available to plugin UIs; use ctx.returnHome')),
  ui: DroneOSUi,
  version: 2,
  sandboxed: true,
};

// -- ctx: the host's data plus functions that message the host ---------------------
let drawn: Shape[] = [];
let handlers: MapHandlers = {};

function buildCtx(data: FrameCtx): AppCtx {
  return {
    ...(data as Omit<AppCtx, 'run' | 'returnHome' | 'map' | 'api'>),
    api,
    run: async (label, fn) => {
      try {
        const r = await fn();
        post({ type: 'toast', label: String(label), ok: true, message: String(r?.message ?? '') });
        return true;
      } catch (e: any) {
        post({ type: 'toast', label: String(label), ok: false, message: String(e?.message ?? e) });
        return false;
      }
    },
    returnHome: () => post({ type: 'return-home' }),
    map: {
      pick: async prompt => (await request<Extract<HostMessage, { type: 'pick-result' }>>({ type: 'pick', id: nextId++, prompt: String(prompt) })).point,
      draw: (shapes, h) => {
        drawn = Array.isArray(shapes) ? shapes : [];
        handlers = h || {};
        post({
          type: 'draw',
          shapes: drawn,
          handlers: { onShape: !!handlers.onShape, onClick: !!handlers.onClick, clickHint: handlers.clickHint },
        });
      },
    },
  };
}

// -- the plugin's module and the view this frame shows ------------------------------
type PluginModule = {
  Planner?: React.FC<{ ctx: AppCtx }>;
  Live?: React.FC<{ ctx: AppCtx }>;
  overlay?: (ctx: AppCtx) => Shape[];
  status?: (ctx: AppCtx) => string | null;
};

class Boundary extends React.Component<{ children: React.ReactNode }, { failed: boolean }> {
  state = { failed: false };
  static getDerivedStateFromError() { return { failed: true }; }
  componentDidCatch(e: unknown) { fail(String((e as any)?.message || e)); }
  render() { return this.state.failed ? null : this.props.children; }
}

const Root: React.FC<{ ui: PluginModule; view: FrameView; first: FrameCtx; subscribe: (f: (c: FrameCtx) => void) => void }> = ({ ui, view, first, subscribe }) => {
  const [data, setData] = useState(first);
  useEffect(() => subscribe(setData), [subscribe]);
  const ctx = React.useMemo(() => buildCtx(data), [data]);

  // overlay(ctx) and status(ctx) feed the command center's maps and job status
  const last = useRef({ overlay: '', status: '' as string | null });
  useEffect(() => {
    if (view !== 'headless') return;
    let shapes: unknown = [];
    let text: string | null = null;
    try { shapes = typeof ui.overlay === 'function' ? ui.overlay(ctx) || [] : []; } catch { shapes = []; }
    try { text = typeof ui.status === 'function' ? ui.status(ctx) || null : null; } catch { text = null; }
    const key = JSON.stringify(shapes);
    if (key !== last.current.overlay) { last.current.overlay = key; post({ type: 'overlay', shapes }); }
    if (text !== last.current.status) { last.current.status = text; post({ type: 'status', text }); }
  }, [ctx, ui, view]);

  const View = view === 'planner' ? ui.Planner : view === 'live' ? ui.Live : undefined;
  return View ? <View ctx={ctx} /> : null;
};

let initialized = false;

async function start(init: Extract<HostMessage, { type: 'init' }>) {
  if (initialized) return;
  initialized = true;
  document.documentElement.dataset.theme = init.theme === 'light' ? 'light' : 'dark';
  let ui: PluginModule;
  try {
    const url = URL.createObjectURL(new Blob([init.module], { type: 'text/javascript' }));
    // The module runs here, with this frame's opaque origin.
    const mod = await import(/* @vite-ignore */ url);
    URL.revokeObjectURL(url);
    ui = (mod && mod.default) || {};
  } catch (e: any) {
    fail(`module failed to load: ${e?.message || e}`);
    return;
  }
  const listeners = new Set<(c: FrameCtx) => void>();
  onCtx = c => listeners.forEach(f => f(c));
  const subscribe = (f: (c: FrameCtx) => void) => { listeners.add(f); return () => { listeners.delete(f); }; };
  createRoot(document.getElementById('root')!).render(
    <Boundary><Root ui={ui} view={init.view} first={init.ctx} subscribe={subscribe} /></Boundary>
  );
  new ResizeObserver(() => post({ type: 'resize', height: Math.ceil(document.documentElement.scrollHeight) }))
    .observe(document.body);
  started = true;
  post({ type: 'ready' });
}

let onCtx: (c: FrameCtx) => void = () => {};

function onHostMessage(e: MessageEvent) {
  const m = e.data as HostMessage & { v?: number };
  if (!m || typeof m !== 'object' || m.v !== PROTOCOL_VERSION) return;
  switch (m.type) {
    case 'init': start(m); break;
    case 'ctx': onCtx(m.ctx); break;
    case 'rpc-result':
    case 'blob-result':
    case 'pick-result': {
      const done = waiting.get(m.id);
      waiting.delete(m.id);
      done?.(m);
      break;
    }
    case 'shape-event': {
      const shape = drawn[m.index];
      if (!shape || !handlers.onShape) break;
      handlers.onShape(shape, m.kind === 'edit' ? { kind: 'edit', points: m.points || [] } : { kind: 'click' });
      break;
    }
    case 'map-click': handlers.onClick?.({ north: m.north, east: m.east }); break;
  }
}

// The host sends one "hello" with the port; anything else, or a second hello, is ignored.
window.addEventListener('message', function hello(e: MessageEvent) {
  if (port || e.source !== window.parent || e.data?.type !== 'hello' || !(e.ports[0] instanceof MessagePort)) return;
  window.removeEventListener('message', hello);
  port = e.ports[0];
  port.onmessage = onHostMessage;
});
let started = false;
// Errors while loading fail the frame; later ones (a plugin's event handler) are only logged.
window.addEventListener('error', e => { if (!started) fail(e.message); else console.warn('plugin UI:', e.message); });
window.addEventListener('unhandledrejection', e => {
  // A plugin's own failed call it didn't catch: report it, but the frame keeps running
  console.warn('plugin UI:', e.reason);
});
