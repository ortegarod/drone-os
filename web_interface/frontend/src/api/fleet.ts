// Fleet API client: the browser's only way to the drones.
// HTTP for commands, one shared WebSocket for live telemetry. No ROS in the browser.
import { useEffect, useState } from 'react';

/** What PX4 does on one failsafe trigger, worded by the fleet API from the drone's live parameters. */
export interface Px4Failsafe {
  trigger: string;                         // link_loss | rc_loss | low_battery | geofence | flight_time
  known: boolean;                          // false: a deciding parameter is not reported
  action: string | null;                   // None | Warning | Hold | Return | Land | Terminate | Disarm
  text: string;                            // shown verbatim
  params: Record<string, number | null>;
}

/** The onboard landing-spot check (drone_landing's LZ_CHECK mode), as /<drone>/lz_status reports it. */
export interface LandingCheck {
  state: string;                 // IDLE | STANDOFF | LOOK | RETURN | DIVERT | HOLDING | LANDING
  active: boolean;
  registered: boolean;
  pads_valid: boolean;
  pad_id: string | null;
  pad_name: string | null;
  outcome: string | null;        // clear | occupied | not_checked | forced | cancelled | stood_down
  message: string;               // latest event, plain English
  alert: boolean;                // the latest event needs the pilot
  occupants: string[];
  tried_pads: string[];
  look_height_m: number | null;  // above the pad's own ground
  occupied_pads: string[];
  occupied_text: string[];
  detector_ok: boolean;
  overrides: string[];           // land_now | divert_to | cancel_check while a check runs
  pads: Array<{ id: string; name: string }>;
}

export interface FleetDrone {
  name: string;
  online: boolean;
  // stale: the status is not current. Offline (no drone_state): every field is unknown, gps lat/lon only where it
  // was last seen. Online with PX4 data stale (drone_core gets nothing from PX4): PX4-derived fields are unknown,
  // can_arm false. stale_reason says which; missing from older fleet APIs.
  stale?: boolean;
  stale_reason?: string | null;
  last_seen_s?: number | null;     // seconds since the last drone_state
  px4_data_age_s?: number | null;  // seconds since drone_core's last PX4 vehicle_status (-1: none yet)
  armed: boolean;                  // the last known value while stale (a drone that was flying still counts as armed)
  mode: string | null;
  // LANDED (also armed after touchdown, until PX4 disarms) | ON_GROUND (armed, not taken off) | AIRBORNE | UNKNOWN
  landed_state: string | null;
  landed_state_valid?: boolean | null;
  disarmed_in_air?: boolean;               // PX4 disarmed while its land detector said "in air"; cleared on the next arm
  last_disarm_reason?: string | null;
  failsafe?: boolean;
  failsafe_reasons?: string[];
  traffic_state?: string | null;
  home_valid?: boolean | null;   // PX4's failsafe flag (no home_position_invalid)
  // PX4 Home (the arm/takeoff point); lat/lon/alt_amsl null and valid false while unknown
  home?: { lat: number | null; lon: number | null; alt_amsl: number | null; valid: boolean };
  // north/east: m from PX4 Home; altitude: m above it. All null while Home is unknown.
  position: { north: number | null; east: number | null; altitude: number | null; heading: number | null; valid: boolean };
  gps: { lat: number | null; lon: number | null; alt_msl: number | null; alt_hae?: number | null; valid: boolean; fix: string | null; satellites: number | null };
  velocity: { north: number | null; east: number | null; down: number | null };
  battery: {
    percent: number | null;
    voltage: number | null;
    warning: string | null;   // PX4 battery_status.warning: NONE | LOW | CRITICAL | EMERGENCY | UNHEALTHY | FAILED
    low_remaining_time?: boolean;
    // live BAT_LOW_THR / BAT_CRIT_THR / BAT_EMERGEN_THR as fractions 0..1; null = not reported
    thresholds?: { low: number | null; crit: number | null; emergency: number | null };
  };
  // live PX4 limits; null = not reported, <= 0 for GF_* = PX4 limit disabled
  limits?: { gf_max_hor_dist: number | null; gf_max_ver_dist: number | null; mpc_xy_cruise: number | null };
  // link_loss, rc_loss, low_battery, geofence, flight_time (in that order); missing from older fleet APIs
  px4_failsafes?: Px4Failsafe[];
  health: { score: number | null; warnings: string[]; failures: string[]; can_arm: boolean | null };
  controller: string | null;
  // Where PX4 itself is flying to (null in OFFBOARD/patrol, or on the ground)
  target?: { lat: number; lon: number; alt_msl: number | null; type: string; loiter_radius: number | null } | null;
  next?: { lat: number; lon: number } | null;
  attitude?: { roll: number | null; pitch: number | null };                  // degrees
  position_health?: { trusted: boolean | null; warnings: string[] };          // PX4 estimator
  // Onboard job modes the drone has (drone_core /<drone>/capabilities, 1e42acf+); null if it doesn't say
  capabilities?: { modes: Array<{ name: string; nav_state: number; registered: boolean; heartbeat_fresh: boolean; version: string | null }>; drone_core_build: string | null } | null;
  job?: string | null;   // plugin id of the drone's current job
  landing_check?: LandingCheck | null;   // null: the drone doesn't report an onboard landing check
  // Object detector on the drone (/<drone>/detections), latest if < 3 s old; boxes are [x1,y1,x2,y2] in 0..1
  detections?: {
    // every object in the latest frame; confirmed = seen in several frames at the same spot (not a flicker)
    objects: Array<{ label: string; score: number; box: number[]; ground?: { north: number; east: number } | null; track?: number; confirmed?: boolean }>;
    // confirmed objects still in view (smoothed ground spot); what the map shows
    tracks?: Array<{ id: number; label: string; score: number; seen: number; ground: { north: number; east: number } | null; since: number; last_seen: number }>;
    model?: string | null; fps?: number | null; age?: number;
    camera?: { pitch_deg: number; hfov_deg: number; width: number; height: number } | null;
  } | null;
  raw?: Record<string, any>;
}

export interface FleetSnapshot {
  socket: boolean;      // WebSocket to the fleet API is open
  connected: boolean;   // fleet API is connected to the drones
  names: string[];
  drones: Record<string, FleetDrone>;
}

export class FleetError extends Error {
  status: number;
  constructor(status: number, message: string) {
    super(message);
    this.status = status;
  }
}

// -- login --------------------------------------------------------------------
// The key never stays in the browser: it's posted once to the web server, which keeps it and
// gives the page an HttpOnly session cookie. Every /api/v1 call (and the telemetry socket) is
// authenticated by that cookie; the web server adds the key when it forwards the call.

export interface Session { operator: string; role: string; expires_at?: string }

// Where older versions kept the key; read once to move it into a session, then deleted.
const LEGACY_KEY_STORAGE = 'droneos_operator_key';
const authListeners = new Set<(ok: boolean) => void>();
let loggedIn = false;

export const onAuthChange = (fn: (ok: boolean) => void) => {
  authListeners.add(fn);
  return () => { authListeners.delete(fn); };
};

const authFailed = () => {
  const was = loggedIn;
  loggedIn = false;
  stopTelemetry();
  if (was) authListeners.forEach(fn => fn(false));
};

// A 401 from a call doesn't always mean the session is gone (a plugin's own service can answer
// 401): ask the web server, and log out only if it says nobody is logged in. One check at a time.
let sessionCheck: Promise<void> | null = null;
function checkSessionAfter401() {
  if (!sessionCheck) {
    sessionCheck = fetch('/api/session', { credentials: 'same-origin' })
      .then(r => (r.ok ? r.json() : {}) as Promise<{ operator?: string | null }>)
      .then(s => { if (s && s.operator === null) authFailed(); })
      .catch(() => {})
      .finally(() => { sessionCheck = null; });
  }
}

const loggedInAs = (s: Session): Session => {
  loggedIn = true;
  authListeners.forEach(fn => fn(true));
  return s;
};

async function detailOf(res: Response): Promise<string> {
  try {
    const body = await res.json();
    if (typeof body?.detail === 'string') return body.detail;
  } catch { /* not JSON */ }
  return res.statusText || `HTTP ${res.status}`;
}

/** Log in with a key: the web server checks it with the fleet API and starts a session. */
export async function login(key: string): Promise<Session> {
  const res = await fetch('/api/session', {
    method: 'POST',
    headers: { Authorization: 'Bearer ' + key },
    credentials: 'same-origin',
  });
  if (!res.ok) {
    throw new FleetError(res.status, res.status === 401 ? 'Invalid key'
      : res.status === 503 ? 'Fleet API unreachable' : await detailOf(res));
  }
  return loggedInAs(await res.json());
}

/** The current session (page load), or null if there is none. */
export async function currentSession(): Promise<Session | null> {
  const res = await fetch('/api/session', { credentials: 'same-origin' });
  if (!res.ok) return null;
  const s = await res.json();
  return s?.operator ? loggedInAs(s) : null;
}

/** Auto-login, if the web server offers it to this browser: the session, or null with the reason. */
export async function autoLogin(): Promise<{ session: Session | null; reason: string }> {
  const res = await fetch('/api/auto-login', { method: 'POST', credentials: 'same-origin' });
  if (!res.ok) return { session: null, reason: res.status === 404 ? '' : await detailOf(res) };
  return { session: loggedInAs(await res.json()), reason: '' };
}

/** A key left in localStorage by an older version: moved into a session once, then deleted. */
export async function migrateLegacyKey(): Promise<Session | null> {
  let key: string | null = null;
  try {
    key = localStorage.getItem(LEGACY_KEY_STORAGE);
    localStorage.removeItem(LEGACY_KEY_STORAGE);
  } catch { /* storage blocked */ }
  if (!key) return null;
  try {
    return await login(key);
  } catch {
    return null;
  }
}

export async function logout() {
  const done = fetch('/api/session', { method: 'DELETE', credentials: 'same-origin' }).catch(() => {});
  loggedIn = false;
  stopTelemetry();
  authListeners.forEach(fn => fn(false));
  await done;
}

// -- HTTP ---------------------------------------------------------------------

/** Options for calls made on behalf of a plugin UI (recorded in the command log as via.plugin). */
export interface CallOptions { plugin?: string }

const callHeaders = (opts?: CallOptions): Record<string, string> =>
  opts?.plugin ? { 'X-DroneOS-UI-Plugin': opts.plugin } : {};

export async function api<T = any>(method: string, path: string, body?: unknown, opts?: CallOptions): Promise<T> {
  const res = await fetch('/api/v1' + path, {
    method,
    headers: { 'Content-Type': 'application/json', ...callHeaders(opts) },
    credentials: 'same-origin',
    body: body === undefined ? undefined : JSON.stringify(body),
  });
  if (res.status === 401) checkSessionAfter401();
  if (!res.ok) {
    let detail: unknown = res.statusText || `HTTP ${res.status}`;
    try {
      const errBody = await res.json();
      if (errBody && errBody.detail !== undefined) detail = errBody.detail;
      else if (errBody && typeof errBody.message === 'string' && errBody.message) detail = errBody.message;
    } catch { /* not JSON */ }
    const msg = typeof detail === 'string' ? detail : JSON.stringify(detail);
    throw new FleetError(res.status, msg || `HTTP ${res.status}`);
  }
  return res.json();
}

/** GET a fleet API path as raw bytes (photos, downloads), authenticated by the session cookie. */
export async function apiBlob(path: string, opts?: CallOptions): Promise<Blob> {
  const res = await fetch('/api/v1' + path, { credentials: 'same-origin', headers: callHeaders(opts) });
  if (res.status === 401) checkSessionAfter401();
  if (!res.ok) throw new FleetError(res.status, await detailOf(res));
  return res.blob();
}

export const command = (drone: string, cmd: string, args: Record<string, unknown> = {}) =>
  api<{ drone: string; command: string; ok: boolean; message: string }>('POST', `/drones/${drone}/${cmd}`, args);

/** Pilot override of the running onboard landing check: sent to the drone, which refuses it when no check runs. */
export const landingCheck = (drone: string, cmd: 'land_now' | 'divert_to' | 'cancel_check', padId = '') =>
  api<{ drone: string; command: string; ok: boolean; message: string }>(
    'POST', `/drones/${drone}/landing_check`, cmd === 'divert_to' ? { command: cmd, pad_id: padId } : { command: cmd });

// -- live telemetry (one socket shared by every component) ---------------------

let snapshot: FleetSnapshot = { socket: false, connected: false, names: [], drones: {} };
const listeners = new Set<(s: FleetSnapshot) => void>();
let ws: WebSocket | null = null;
let retryTimer: ReturnType<typeof setTimeout> | null = null;
let running = false;

const emit = () => listeners.forEach(fn => fn(snapshot));

function connect() {
  if (!running) return;
  const proto = window.location.protocol === 'https:' ? 'wss' : 'ws';
  // The session cookie authenticates the handshake; the key is added by the web server.
  const sock = new WebSocket(`${proto}://${window.location.host}/api/v1/telemetry?hz=5&raw=1`);
  let opened = false;
  ws = sock;
  sock.onopen = () => { opened = true; };
  sock.onmessage = (e) => {
    const m = JSON.parse(e.data);
    if (m.type !== 'fleet') return;
    const drones: Record<string, FleetDrone> = {};
    m.drones.forEach((d: FleetDrone) => { drones[d.name] = d; });
    snapshot = { socket: true, connected: !!m.connected, names: m.drones.map((d: FleetDrone) => d.name), drones };
    emit();
  };
  sock.onclose = (e) => {
    if (ws === sock) ws = null;
    snapshot = { ...snapshot, socket: false };
    emit();
    if (e.code === 4401) { authFailed(); return; }
    if (!running) return;
    // Refused before it opened (or cut by the server): is the session still there?
    const retry = () => { if (running) retryTimer = setTimeout(connect, 2000); };
    if (opened && e.code !== 1006) { retry(); return; }
    checkSessionAfter401();
    retry();
  };
}

export function startTelemetry() {
  if (running) return;
  running = true;
  connect();
}

export function stopTelemetry() {
  running = false;
  if (retryTimer) clearTimeout(retryTimer);
  if (ws) ws.close();
  ws = null;
}

export const getFleet = () => snapshot;

export function subscribeFleet(fn: (s: FleetSnapshot) => void) {
  listeners.add(fn);
  fn(snapshot);
  return () => { listeners.delete(fn); };
}

/** React hook: live fleet snapshot (re-renders on every telemetry message, ~5 Hz). */
export function useFleet(): FleetSnapshot {
  const [s, setS] = useState(snapshot);
  useEffect(() => subscribeFleet(setS), []);
  return s;
}
