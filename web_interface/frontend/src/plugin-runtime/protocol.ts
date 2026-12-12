// Messages between the command center and a plugin UI frame (sandboxed iframe, opaque origin).
// They travel over a MessageChannel the host hands to the frame once, in a "hello" message.
// Shared by the host (src/command/apps/sandbox.tsx) and the frame runtime (./main.tsx).
import type { Shape } from '../command/apps/registry';

export const PROTOCOL_VERSION = 1;

export type FrameView = 'planner' | 'live' | 'headless';

/** The part of AppCtx that can cross into the frame (no functions). */
export interface FrameCtx {
  drone: string;
  d?: unknown;
  home: unknown;
  operator: string;
  busy: boolean;
  mission: unknown;
  job: unknown;
  geofenceRadius: number | null;
}

export type HostMessage =
  | { type: 'init'; plugin: { id: string; name: string; version?: string | null }; view: FrameView; module: string; ctx: FrameCtx; theme: string }
  | { type: 'ctx'; ctx: FrameCtx }
  | { type: 'rpc-result'; id: number; ok: boolean; status: number; body?: unknown; detail?: string }
  | { type: 'blob-result'; id: number; ok: boolean; blob?: Blob; detail?: string }
  | { type: 'pick-result'; id: number; point: { north: number; east: number } | null }
  | { type: 'shape-event'; index: number; kind: 'click' | 'edit'; points?: Array<[number, number]> }
  | { type: 'map-click'; north: number; east: number };

export type FrameMessage =
  | { type: 'ready' }
  | { type: 'rpc'; id: number; method: string; path: string; body?: unknown }
  | { type: 'blob'; id: number; path: string }
  | { type: 'toast'; label: string; ok: boolean; message: string }
  | { type: 'return-home' }
  | { type: 'pick'; id: number; prompt: string }
  | { type: 'draw'; shapes: unknown; handlers: { onShape: boolean; onClick: boolean; clickHint?: string } }
  | { type: 'overlay'; shapes: unknown }
  | { type: 'status'; text: string | null }
  | { type: 'resize'; height: number }
  | { type: 'error'; message: string };

const MAX_SHAPES = 500;
const MAX_POINTS = 2000;
const MAX_TEXT = 200;

const num = (v: unknown) => typeof v === 'number' && Number.isFinite(v);
const optNum = (v: unknown) => v === undefined || num(v);
const optStr = (v: unknown) => v === undefined || (typeof v === 'string' && v.length <= MAX_TEXT);
const optBool = (v: unknown) => v === undefined || typeof v === 'boolean';
const isPoint = (p: unknown) => Array.isArray(p) && p.length === 2 && num(p[0]) && num(p[1]);

/**
 * Shapes a plugin asked to draw, checked field by field (known types, finite numbers, short strings,
 * at most 500 shapes and 2000 points). Returns null if anything is off: the whole set is dropped.
 */
export function validShapes(raw: unknown): Shape[] | null {
  if (!Array.isArray(raw) || raw.length > MAX_SHAPES) return null;
  let points = 0;
  const out: Shape[] = [];
  for (const s of raw) {
    if (!s || typeof s !== 'object') return null;
    const o = s as Record<string, unknown>;
    if (!optStr(o.id) || !optStr(o.color) || !optStr(o.label)) return null;
    const at = optNum(o.north) && optNum(o.east) && optNum(o.lat) && optNum(o.lon);
    switch (o.type) {
      case 'circle':
        if (!at || !num(o.radius)) return null;
        break;
      case 'marker':
        if (!at || !optBool(o.clickable)) return null;
        break;
      case 'photo':
        if (!at || !num(o.n)) return null;
        break;
      case 'line':
      case 'route': {
        if (!Array.isArray(o.points) || !o.points.every(isPoint)) return null;
        points += o.points.length;
        if (!optBool(o.closed) || !optBool(o.dashed) || !optBool(o.editable)) return null;
        if (o.kind !== undefined && o.kind !== 'draft' && o.kind !== 'active') return null;
        if (o.labels !== undefined && !(Array.isArray(o.labels) && o.labels.length <= MAX_POINTS && o.labels.every(l => optStr(l)))) return null;
        break;
      }
      default:
        return null;
    }
    if (points > MAX_POINTS) return null;
    out.push(JSON.parse(JSON.stringify(o)) as Shape);
  }
  return out;
}

/**
 * Whether plugin `id`'s UI may make this fleet API call (deny by default):
 * - anything under its own /plugins/<id>/... (the fleet API still decides what the operator may do);
 * - GET /geofence, /config, /me, /drones, /drones/<d>, /drones/<d>/job, /jobs?plugin=<id>;
 * - POST /drones/<d>/job to start a job of its own type.
 * Returns null if allowed, else the reason.
 */
export function pluginCallRefusal(id: string, method: string, path: string, body?: unknown): string | null {
  const m = String(method || '').toUpperCase();
  const refuse = `plugin ${id} may not call ${m} ${String(path).slice(0, MAX_TEXT)}`;
  if (typeof path !== 'string' || !path.startsWith('/') || path.length > 2000) return refuse;
  if (/\.\.|\/\/|\\|%2e|%2f|%5c|[\s#]/i.test(path)) return refuse;
  const q = path.indexOf('?');
  const p = q === -1 ? path : path.slice(0, q);
  const query = q === -1 ? '' : path.slice(q + 1);
  // Under its own path only: /plugins/<id> itself is the admin's install/remove endpoint
  const own = `/plugins/${id}/`;
  if (p.startsWith(own) && p.length > own.length) {
    return ['GET', 'POST', 'PUT', 'PATCH', 'DELETE'].includes(m) ? null : refuse;
  }
  if (m === 'GET') {
    if (query === '' && /^\/(geofence|config|me|drones|drones\/[A-Za-z0-9_-]+|drones\/[A-Za-z0-9_-]+\/job)$/.test(p)) return null;
    if (p === '/jobs' && new URLSearchParams(query).getAll('plugin').join() === id) return null;
    return refuse;
  }
  if (m === 'POST' && /^\/drones\/[A-Za-z0-9_-]+\/job$/.test(p) && query === '') {
    const plugin = body && typeof body === 'object' ? (body as Record<string, unknown>).plugin : undefined;
    return plugin === id ? null : `plugin ${id} may only start ${id} jobs`;
  }
  return refuse;
}
