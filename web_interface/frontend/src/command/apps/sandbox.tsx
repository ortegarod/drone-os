// Plugin screens loaded from the plugin itself (manifest "ui": "<path on the plugin service>").
//
// A plugin's UI is one plain ES module (no build step needed) served by the plugin and reached
// through the fleet API proxy: /api/v1/plugins/<id>/<ui path>. It gets React and helpers from
// window.DroneOS and default-exports:
//
//   export default { Planner, Live, overlay, status }
//   components get { ctx }; overlay(ctx) -> shapes on the map while on the job; status(ctx) -> short text
//
// Every plugin UI runs in its own <iframe sandbox="allow-scripts"> (src/plugin-runtime): an opaque
// origin with no cookies, storage or network, and no access to this page. Its window.DroneOS.api,
// ctx.run, ctx.map and ctx.returnHome are messages to this file, which makes the calls the plugin
// is allowed (protocol.ts: its own /plugins/<id>/..., a few reads, starting its own jobs) and
// refuses the rest with 403. Built-in UIs ("ui": "builtin:<id>") stay in src/command/apps.
import React, { useEffect, useRef, useState } from 'react';
import { api, apiBlob, FleetError } from '../../api/fleet';
import { useTheme } from '../../theme';
import { FrameCtx, FrameView, HostMessage, pluginCallRefusal, PROTOCOL_VERSION, validShapes } from '../../plugin-runtime/protocol';
import type { AppCtx, JobType, MapHandlers, Shape } from './registry';

export interface PluginInfo { id: string; name: string; version?: string | null; description?: string; ui?: string | null; operator?: string; source?: 'bundled' | 'installed' }

const FRAME_SRC = '/plugin-frame.html';
const READY_TIMEOUT_MS = 5000;       // from the frame page loading to the plugin's module running
const LOAD_TIMEOUT_MS = 30_000;      // for the frame page itself (a slow link on first load)
const RETRY_HEADLESS_MS = 15_000;    // a hidden overlay frame that failed tries again after this
const CTX_INTERVAL_MS = 200;   // ctx updates to a frame at most 5 Hz (the telemetry rate)
const MAX_HEIGHT = 4000;

const frameCtx = (c: AppCtx): FrameCtx => ({
  drone: c.drone, d: c.d, home: c.home, operator: c.operator, busy: c.busy,
  mission: c.mission, job: c.job, geofenceRadius: c.geofenceRadius,
});

const short = (v: unknown, n = 200) => String(v ?? '').slice(0, n);
const warned = new Map<string, number>();
function warnOnce(key: string, msg: string) {
  const now = Date.now();
  if ((warned.get(key) || 0) > now - 60_000) return;
  warned.set(key, now);
  console.warn(msg);
}

interface FrameProps {
  plugin: PluginInfo;
  module: string;
  view: FrameView;
  ctx: AppCtx;
  onOverlay?: (shapes: Shape[]) => void;
  onStatus?: (text: string | null) => void;
}

/** One plugin view in a sandboxed frame; "Plugin UI failed to load" (with Retry) if it doesn't start or breaks. */
export const PluginFrame: React.FC<FrameProps> = props => {
  const [attempt, setAttempt] = useState(0);
  const [failed, setFailed] = useState<string | null>(null);
  useEffect(() => {
    if (!failed || props.view !== 'headless') return undefined;
    const t = setTimeout(() => { setFailed(null); setAttempt(a => a + 1); }, RETRY_HEADLESS_MS);
    return () => clearTimeout(t);
  }, [failed, props.view]);
  if (failed) {
    return props.view === 'headless' ? null : (
      <div className="plugin-frame-error" role="alert">
        Plugin UI failed to load: {failed}{' '}
        <button type="button" onClick={() => { setFailed(null); setAttempt(a => a + 1); }}>Retry</button>
      </div>
    );
  }
  return <FrameHost key={attempt} {...props} onFail={setFailed} />;
};

const FrameHost: React.FC<FrameProps & { onFail: (reason: string) => void }> = ({ plugin, module, view, ctx, onOverlay, onStatus, onFail }) => {
  const { theme } = useTheme();
  const ref = useRef<HTMLIFrameElement>(null);
  const port = useRef<MessagePort | null>(null);
  const ready = useRef(false);
  const latest = useRef({ ctx, onOverlay, onStatus, onFail });
  latest.current = { ctx, onOverlay, onStatus, onFail };
  const [height, setHeight] = useState(view === 'headless' ? 0 : 48);

  useEffect(() => {
    const frame = ref.current;
    if (!frame) return undefined;
    const id = plugin.id;
    const send = (m: HostMessage, transfer: Transferable[] = []) => port.current?.postMessage({ v: PROTOCOL_VERSION, ...m }, transfer);
    const fail = (reason: string) => {
      console.warn(`plugin ${id}: UI stopped: ${reason}`);
      port.current?.close();
      port.current = null;
      latest.current.onOverlay?.([]);
      latest.current.onFail(reason);
    };

    const handle = async (e: MessageEvent) => {
      const m = e.data;
      if (!m || typeof m !== 'object' || m.v !== PROTOCOL_VERSION || typeof m.type !== 'string') return;
      const c = latest.current.ctx;
      const rid = Number.isSafeInteger(m.id) ? m.id : -1;
      switch (m.type) {
        case 'ready':
          ready.current = true;
          clearTimeout(timer);
          // ctx changes while it was starting
          send({ type: 'ctx', ctx: frameCtx(latest.current.ctx) });
          return;
        case 'error':
          fail(short(m.message));
          return;
        case 'resize':
          if (typeof m.height === 'number' && Number.isFinite(m.height)) setHeight(Math.max(0, Math.min(MAX_HEIGHT, Math.ceil(m.height))));
          return;
        case 'rpc': {
          if (rid < 0) return;
          const refusal = pluginCallRefusal(id, m.method, m.path, m.body);
          if (refusal) {
            warnOnce(`${id}:${m.method}:${short(m.path, 80)}`, refusal);
            send({ type: 'rpc-result', id: rid, ok: false, status: 403, detail: refusal });
            return;
          }
          try {
            const body = await api(String(m.method).toUpperCase(), m.path, m.body, { plugin: id });
            send({ type: 'rpc-result', id: rid, ok: true, status: 200, body });
          } catch (err) {
            const status = err instanceof FleetError ? err.status : 0;
            send({ type: 'rpc-result', id: rid, ok: false, status, detail: short((err as Error)?.message || err, 500) });
          }
          return;
        }
        case 'blob': {
          if (rid < 0) return;
          const refusal = typeof m.path === 'string' && m.path.startsWith(`/plugins/${id}/`)
            ? pluginCallRefusal(id, 'GET', m.path) : `plugin ${id} may only load its own files`;
          if (refusal) {
            warnOnce(`${id}:blob`, refusal);
            send({ type: 'blob-result', id: rid, ok: false, detail: refusal });
            return;
          }
          try {
            send({ type: 'blob-result', id: rid, ok: true, blob: await apiBlob(m.path, { plugin: id }) });
          } catch (err) {
            send({ type: 'blob-result', id: rid, ok: false, detail: short((err as Error)?.message || err) });
          }
          return;
        }
        case 'toast': {
          const message = short(m.message, 500);
          c.run(short(m.label, 80), () => (m.ok === true ? Promise.resolve({ message }) : Promise.reject(new Error(message))));
          return;
        }
        case 'return-home':
          c.returnHome();
          return;
        case 'pick': {
          if (rid < 0) return;
          const p = await c.map.pick(short(m.prompt));
          send({ type: 'pick-result', id: rid, point: p ? { north: p.north, east: p.east } : null });
          return;
        }
        case 'draw': {
          const shapes = validShapes(m.shapes);
          if (!shapes) warnOnce(`${id}:shapes`, `plugin ${id}: shapes dropped (invalid or too many)`);
          const list = shapes || [];
          const want = m.handlers && typeof m.handlers === 'object' ? m.handlers : {};
          const handlers: MapHandlers = {};
          if (want.onShape === true) {
            handlers.onShape = (shape, ev) => {
              let index = list.indexOf(shape);
              if (index < 0 && shape.id) index = list.findIndex(s => s.id === shape.id);
              if (index < 0) return;
              send({ type: 'shape-event', index, kind: ev.kind, ...(ev.kind === 'edit' ? { points: ev.points } : {}) });
            };
          }
          if (want.onClick === true) {
            handlers.onClick = p => send({ type: 'map-click', north: p.north, east: p.east });
            if (typeof want.clickHint === 'string') handlers.clickHint = short(want.clickHint);
          }
          c.map.draw(list, handlers);
          return;
        }
        case 'overlay': {
          const shapes = validShapes(m.shapes);
          if (!shapes) warnOnce(`${id}:overlay`, `plugin ${id}: overlay dropped (invalid or too many shapes)`);
          latest.current.onOverlay?.(shapes || []);
          return;
        }
        case 'status':
          latest.current.onStatus?.(typeof m.text === 'string' ? short(m.text, 120) : null);
          return;
        default:
          warnOnce(`${id}:type`, `plugin ${id}: unknown message ${short(m.type, 40)}`);
      }
    };

    let loads = 0;
    let timer = setTimeout(() => fail(`the plugin frame didn't load within ${LOAD_TIMEOUT_MS / 1000} s`), LOAD_TIMEOUT_MS);
    const onLoad = () => {
      loads += 1;
      if (loads > 1) { fail('the plugin left its page'); return; }
      clearTimeout(timer);
      timer = setTimeout(() => { if (!ready.current) fail(`it didn't start within ${READY_TIMEOUT_MS / 1000} s`); }, READY_TIMEOUT_MS);
      const ch = new MessageChannel();
      port.current = ch.port1;
      ch.port1.onmessage = handle;
      // The frame's origin is opaque, so it can't be named here; only the port goes with this message.
      frame.contentWindow?.postMessage({ type: 'hello', v: PROTOCOL_VERSION }, '*', [ch.port2]);
      send({
        type: 'init',
        plugin: { id: plugin.id, name: plugin.name || plugin.id, version: plugin.version ?? null },
        view,
        module,
        ctx: frameCtx(latest.current.ctx),
        theme,
      });
    };
    frame.addEventListener('load', onLoad);
    return () => {
      clearTimeout(timer);
      frame.removeEventListener('load', onLoad);
      port.current?.close();
      port.current = null;
    };
    // One frame per mount: a different plugin, module or view is a new component (see key below).
  }, []); // eslint-disable-line react-hooks/exhaustive-deps

  // ctx changes go to the frame at most every CTX_INTERVAL_MS (the last one always arrives)
  const pending = useRef<ReturnType<typeof setTimeout> | null>(null);
  const lastSent = useRef(0);
  useEffect(() => {
    const flush = () => {
      pending.current = null;
      lastSent.current = Date.now();
      if (ready.current) port.current?.postMessage({ v: PROTOCOL_VERSION, type: 'ctx', ctx: frameCtx(latest.current.ctx) });
    };
    if (pending.current) return;
    const wait = lastSent.current + CTX_INTERVAL_MS - Date.now();
    if (wait <= 0) flush();
    else pending.current = setTimeout(flush, wait);
  }, [ctx]);
  useEffect(() => () => { if (pending.current) clearTimeout(pending.current); }, []);

  return (
    <iframe
      ref={ref}
      src={FRAME_SRC}
      sandbox="allow-scripts"
      title={`${plugin.name || plugin.id} plugin`}
      className="plugin-frame"
      data-plugin={plugin.id}
      data-view={view}
      style={view === 'headless' ? { display: 'none' } : { height }}
    />
  );
};

/** Load one plugin's UI module; null if it has none or its service is down (the error is logged). */
export async function loadPluginUi(p: PluginInfo): Promise<JobType | null> {
  if (!p.ui || p.ui.startsWith('builtin:')) return null;
  try {
    const path = p.ui.replace(/^\/+/, '');
    const res = await fetch(`/api/v1/plugins/${encodeURIComponent(p.id)}/${path}`, { credentials: 'same-origin' });
    if (res.status === 502 || res.status === 503) return null;
    if (!res.ok) throw new Error(`${res.status} ${res.statusText}`);
    const module = await res.text();
    const status = { text: null as string | null };
    const frame = (view: FrameView): React.FC<{ ctx: AppCtx }> => {
      const View: React.FC<{ ctx: AppCtx }> = ({ ctx }) => (
        <PluginFrame plugin={p} module={module} view={view} ctx={ctx} />
      );
      View.displayName = `PluginFrame(${p.id}:${view})`;
      return View;
    };
    const Background: NonNullable<JobType['Background']> = ({ ctx, onOverlay }) => (
      <PluginFrame
        plugin={p}
        module={module}
        view="headless"
        ctx={ctx}
        onOverlay={onOverlay}
        onStatus={t => { status.text = t; }}
      />
    );
    return {
      id: p.id,
      name: p.name || p.id,
      icon: '',
      // Not a hook: external jobs are "active" when the fleet API says the drone's job is theirs.
      useActive: ctx => (ctx.job?.plugin === p.id ? status.text || ctx.job.text || 'running' : null),
      Planner: frame('planner'),
      Live: frame('live'),
      Background,
    };
  } catch (e) {
    console.error(`plugin ${p.id}: UI failed to load`, e);
    return null;
  }
}
