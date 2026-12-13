import zlib from 'node:zlib';
import type { Page, Route, WebSocketRoute } from '@playwright/test';
import type { FleetDrone } from '../src/api/fleet';
import type { FenceInfo } from '../src/command/GeofenceAdmin';
import type { FlightReport } from '../src/command/FlightReports';
import type { PatrolStatus, PreflightData } from '../src/command/status';
import type { Job } from '../src/command/apps/registry';
import type { PluginInfo } from '../src/command/apps/sandbox';
import type { LogEntry } from '../src/command/ActivityLog';
import type { TrafficSnap } from '../src/command/traffic';

const M_PER_DEG = 111320;

// Valid 1x1 transparent PNG so Leaflet map tiles and CameraView load offline with zero console errors.
const TINY_PNG = Buffer.from(
  'iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAYAAAAfFcSJAAAADUlEQVR42mNk+M9QDwADhgGAWjR9awAAAABJRU5ErkJggg==',
  'base64'
);

/** Build a valid single-entry ZIP archive buffer in memory (for /flights/{id}/bundle.zip). */
function buildSingleFileZip(filename: string, content: string): Buffer {
  const nameBuf = Buffer.from(filename, 'utf8');
  const dataBuf = Buffer.from(content, 'utf8');
  const crc = zlib.crc32(dataBuf) >>> 0;

  const localHeader = Buffer.alloc(30 + nameBuf.length);
  localHeader.writeUInt32LE(0x04034b50, 0);
  localHeader.writeUInt16LE(20, 4);
  localHeader.writeUInt16LE(0, 6);
  localHeader.writeUInt16LE(0, 8);
  localHeader.writeUInt16LE(0, 10);
  localHeader.writeUInt16LE(0, 12);
  localHeader.writeUInt32LE(crc, 14);
  localHeader.writeUInt32LE(dataBuf.length, 18);
  localHeader.writeUInt32LE(dataBuf.length, 22);
  localHeader.writeUInt16LE(nameBuf.length, 26);
  localHeader.writeUInt16LE(0, 28);
  nameBuf.copy(localHeader, 30);

  const centralOffset = localHeader.length + dataBuf.length;
  const centralHeader = Buffer.alloc(46 + nameBuf.length);
  centralHeader.writeUInt32LE(0x02014b50, 0);
  centralHeader.writeUInt16LE(20, 4);
  centralHeader.writeUInt16LE(20, 6);
  centralHeader.writeUInt16LE(0, 8);
  centralHeader.writeUInt16LE(0, 10);
  centralHeader.writeUInt16LE(0, 12);
  centralHeader.writeUInt16LE(0, 14);
  centralHeader.writeUInt32LE(crc, 16);
  centralHeader.writeUInt32LE(dataBuf.length, 20);
  centralHeader.writeUInt32LE(dataBuf.length, 24);
  centralHeader.writeUInt16LE(nameBuf.length, 28);
  centralHeader.writeUInt16LE(0, 30);
  centralHeader.writeUInt16LE(0, 32);
  centralHeader.writeUInt16LE(0, 34);
  centralHeader.writeUInt16LE(0, 36);
  centralHeader.writeUInt32LE(0, 38);
  centralHeader.writeUInt32LE(0, 42);
  nameBuf.copy(centralHeader, 46);

  const eocd = Buffer.alloc(22);
  eocd.writeUInt32LE(0x06054b50, 0);
  eocd.writeUInt16LE(0, 4);
  eocd.writeUInt16LE(0, 6);
  eocd.writeUInt16LE(1, 8);
  eocd.writeUInt16LE(1, 10);
  eocd.writeUInt32LE(centralHeader.length, 12);
  eocd.writeUInt32LE(centralOffset, 16);
  eocd.writeUInt16LE(0, 20);

  return Buffer.concat([localHeader, dataBuf, centralHeader, eocd]);
}

export interface RecordedRequest {
  method: string;
  path: string;
  query: string;
  body: any;
  timestamp: number;
  /** Authorization header the page sent (the page must never send one: the web server adds the key). */
  authorization: string;
  /** X-DroneOS-UI-Plugin: the plugin UI the command center made this call for ('' = the page itself). */
  uiPlugin: string;
}

export interface RecordedCommand {
  drone: string;
  command: string;
  args: any;
  method: string;
  path: string;
}

export interface MockFleetOptions {
  operator?: string;
  role?: 'admin' | 'pilot' | 'viewer';
  /** Whether POST /api/auto-login succeeds (default true). Set false to test manual login screen. */
  autoLogin?: boolean;
  /** When the web-server session ends (ms from now; default 12 h). */
  sessionExpiresInMs?: number;
  /** Return 503 on POST /drones/{name}/job for patrol to exercise low-level patrol fallback. */
  patrolJobServiceDown?: boolean;
  /** Include an external plugin whose UI endpoint returns 503 to test offline plugin handling. */
  includeOfflineExternalPlugin?: boolean;
  /** Plugin UI modules (id -> ES module source) served at /plugins/<id>/ui/job.js; unknown ids are added as installed plugins. */
  pluginUis?: Record<string, string>;
  /** Saved patrol routes (GET /plugins/patrol/routes). */
  patrolRoutes?: Record<string, { points: Array<[number, number]> }>;
  /** Jobs already running when the page loads: drone -> job fields. */
  activeJobs?: Record<string, Partial<Job> & { plugin: string }>;
  /** Dispatch incidents (GET /plugins/dispatch/api/incidents); unset = dispatch service offline. */
  incidents?: unknown[];
  /** Start without a property fence (the map then falls back to the PX4 radius circle). */
  noFence?: boolean;
  /** GET /config geofence pins; null = not pinned in the release manifest. */
  geofenceRadiusM?: number | null;
  maxAltitudeM?: number | null;
  /** GET /config max_speed_mps (the release's speed cap). */
  maxSpeedMps?: number;
}

// PX4 Home of each drone (where it armed). The API reports position.north/east from it.
export const DRONE_HOMES: Record<string, { lat: number; lon: number }> = {
  drone1: { lat: 37.4122, lon: -121.9989 },
  drone2: { lat: 37.4125, lon: -121.9985 },
  drone3: { lat: 37.4119, lon: -121.9993 },
};
const HOME_ALT_AMSL = 12.0;
// PX4 Home in the local NED frame: the EKF origin (local 0,0) is 25 m south / 18 m east of Home,
// so local_x/local_y in raw never equal the API's north/east.
const HOME_LOCAL = { x: 25, y: -18, z: -0.4 };

// Live PX4 parameters each mock drone reports (drone_core capabilities.px4_params); SITL-like values.
const DEFAULT_PX4_PARAMS: Record<string, number> = {
  NAV_DLL_ACT: 2,
  COM_DL_LOSS_T: 10,
  COM_FAIL_ACT_T: 5,
  COM_RC_IN_MODE: 4,
  NAV_RCL_ACT: 2,
  COM_RCL_EXCEPT: 0,
  COM_LOW_BAT_ACT: 3,
  BAT_LOW_THR: 0.15,
  BAT_CRIT_THR: 0.07,
  BAT_EMERGEN_THR: 0.05,
  GF_ACTION: 3,
  GF_MAX_HOR_DIST: 150,
  GF_MAX_VER_DIST: 120,
  COM_FLT_TIME_MAX: -1,
  COM_DLL_EXCEPT: 0,
  COM_DISARM_LAND: 2,
  MPC_XY_CRUISE: 5,
  NAV_TRAFF_AVOID: 1,
  NAV_TRAFF_A_HOR: 610,
  NAV_TRAFF_A_VER: 76,
  NAV_TRAFF_COLL_T: 45,
  SENS_BARO_QNH: 1013.25,
};

type Px4Params = Record<string, number | null | undefined>;
type Px4Failsafe = NonNullable<FleetDrone['px4_failsafes']>[number];

// Same wording and rules as the fleet API's px4_failsafe_summary (fleet_api/fleet.py).
const NAV_LOSS_ACTIONS: Record<number, string> = { 0: 'None', 1: 'Hold', 2: 'Return', 3: 'Land', 5: 'Terminate', 6: 'Disarm' };
const GF_ACTIONS: Record<number, string> = { 0: 'None', 1: 'Warning', 2: 'Hold', 3: 'Return', 4: 'Terminate', 5: 'Land' };
const LOW_BAT_ACTIONS: Record<number, [string, string]> = {
  0: ['Warning', 'Warning only'],
  1: ['Return', 'Return at critical'],
  2: ['Land', 'Land at critical'],
  3: ['Return', 'Return at critical, land at emergency'],
  5: ['Return', 'Return at critical, land at emergency'],
};
// COM_LOW_BAT_ACT values that return on a low remaining flight time (PX4 v1.18; others only warn)
const LOW_BAT_REMAINING_TIME: Record<number, string> = { 3: 'Return' };
// COM_RCL_EXCEPT / COM_DLL_EXCEPT bits (PX4 v1.18)
const LINK_EXCEPT_BITS = [[1, 'Mission'], [2, 'Auto modes'], [4, 'Offboard'], [8, 'External modes'], [16, 'Altitude Cruise']] as const;
const exceptModes = (mask: number | null) =>
  LINK_EXCEPT_BITS.filter(([bit]) => mask != null && (mask & bit) !== 0).map(([, m]) => m);
const FAILSAFE_PARAMS: Record<string, string[]> = {
  link_loss: ['NAV_DLL_ACT', 'COM_DL_LOSS_T', 'COM_FAIL_ACT_T', 'COM_DLL_EXCEPT'],
  rc_loss: ['COM_RC_IN_MODE', 'NAV_RCL_ACT', 'COM_RCL_EXCEPT', 'COM_FAIL_ACT_T'],
  low_battery: ['COM_LOW_BAT_ACT', 'BAT_LOW_THR', 'BAT_CRIT_THR', 'BAT_EMERGEN_THR'],
  geofence: ['GF_ACTION', 'GF_MAX_HOR_DIST', 'GF_MAX_VER_DIST', 'COM_FAIL_ACT_T'],
  flight_time: ['COM_FLT_TIME_MAX', 'COM_LOW_BAT_ACT'],
};

const g = (v: number) => String(Number(v.toPrecision(6)));
const pctText = (v: number) => `${g(Math.round(v * 1000) / 10)}%`;

/** '→ Hold 5 s (COM_FAIL_ACT_T) → Return (NAV_DLL_ACT=2)'; no hold for Hold itself, Terminate and Disarm. */
function actionSteps(action: string, valueLabel: string, failActT: number): string {
  const what = action === 'Terminate' ? 'Terminate: motors off, vehicle falls' : action;
  const hold = !['Hold', 'Terminate', 'Disarm'].includes(action) && failActT > 0.1 ? ` → Hold ${g(failActT)} s (COM_FAIL_ACT_T)` : '';
  return `${hold} → ${what} (${valueLabel})`;
}

/** The five PX4 failsafe sentences the fleet API words from the live parameters. */
export function px4FailsafesFor(p: Px4Params): Px4Failsafe[] {
  const val = (n: string): number | null => (p[n] == null || !Number.isFinite(p[n]) ? null : (p[n] as number));
  const out: Px4Failsafe[] = [];
  const add = (trigger: string, action: string | null, text: string, needed: string[]) => {
    const missing = needed.filter(n => val(n) == null);
    out.push({
      trigger,
      known: missing.length === 0,
      action,
      text: missing.length ? `PX4 parameter not reported: ${missing.join(', ')}` : text,
      params: Object.fromEntries(FAILSAFE_PARAMS[trigger].map(n => [n, val(n)])),
    });
  };

  // Link loss
  let act = val('NAV_DLL_ACT');
  if (act == null) add('link_loss', null, '', ['NAV_DLL_ACT']);
  else if (act === 0 || !(act in NAV_LOSS_ACTIONS)) {
    add('link_loss', 'None', `Disabled: PX4 does nothing on link loss (NAV_DLL_ACT=${g(act)})`, []);
  } else {
    const a = NAV_LOSS_ACTIONS[act];
    const lossT = val('COM_DL_LOSS_T');
    const failT = val('COM_FAIL_ACT_T');
    let text =
      lossT != null && failT != null
        ? `No GCS heartbeat for ${g(lossT)} s (COM_DL_LOSS_T)${actionSteps(a, `NAV_DLL_ACT=${g(act)}`, failT)}; not while landing`
        : '';
    const dllModes = exceptModes(val('COM_DLL_EXCEPT'));
    if (text && dllModes.length) text += `; not in ${dllModes.join(', ')} (COM_DLL_EXCEPT=${g(val('COM_DLL_EXCEPT')!)})`;
    add('link_loss', a, text, ['COM_DL_LOSS_T', ...(['Hold', 'Terminate', 'Disarm'].includes(a) ? [] : ['COM_FAIL_ACT_T'])]);
  }

  // RC loss
  const mode = val('COM_RC_IN_MODE');
  act = val('NAV_RCL_ACT');
  if (mode == null) add('rc_loss', null, '', ['COM_RC_IN_MODE', ...(act == null ? ['NAV_RCL_ACT'] : [])]);
  else if (mode === 4) add('rc_loss', 'None', 'No RC configured (COM_RC_IN_MODE=4)', []);
  else if (act == null) add('rc_loss', null, '', ['NAV_RCL_ACT']);
  else if (act === 7) {
    add('rc_loss', 'Hold', `RC signal lost in a manual mode (COM_RC_IN_MODE=${g(mode)}) → switch to Hold, no failsafe (NAV_RCL_ACT=7)`, []);
  } else if (act === 0 || !(act in NAV_LOSS_ACTIONS)) {
    add('rc_loss', 'None', `Disabled: PX4 does nothing on RC loss (NAV_RCL_ACT=${g(act)})`, []);
  } else {
    const a = NAV_LOSS_ACTIONS[act];
    const failT = val('COM_FAIL_ACT_T');
    let text = '';
    if (failT != null) {
      text = `RC signal lost (COM_RC_IN_MODE=${g(mode)})${actionSteps(a, `NAV_RCL_ACT=${g(act)}`, failT)}`;
      const exc = val('COM_RCL_EXCEPT');
      const modes = exceptModes(exc);
      if (modes.length) text += `; not in ${modes.join(', ')} (COM_RCL_EXCEPT=${g(exc!)})`;
    }
    add('rc_loss', a, text, ['Hold', 'Terminate', 'Disarm'].includes(a) ? [] : ['COM_FAIL_ACT_T']);
  }

  // Low battery
  act = val('COM_LOW_BAT_ACT');
  const [batAction, batWhat] =
    act == null ? [null, ''] : LOW_BAT_ACTIONS[act] ?? ['Warning', `Warning only (COM_LOW_BAT_ACT=${g(act)} is not a PX4 action)`];
  const lo = val('BAT_LOW_THR');
  const cr = val('BAT_CRIT_THR');
  const em = val('BAT_EMERGEN_THR');
  add(
    'low_battery',
    batAction,
    act != null && lo != null && cr != null && em != null
      ? `${batWhat} (COM_LOW_BAT_ACT=${g(act)}); PX4 low ${pctText(lo)} / critical ${pctText(cr)} / emergency ${pctText(em)} ` +
          '(BAT_LOW_THR/BAT_CRIT_THR/BAT_EMERGEN_THR)'
      : '',
    ['COM_LOW_BAT_ACT', 'BAT_LOW_THR', 'BAT_CRIT_THR', 'BAT_EMERGEN_THR']
  );

  // Geofence breach
  act = val('GF_ACTION');
  if (act == null) add('geofence', null, '', ['GF_ACTION']);
  else {
    const a = GF_ACTIONS[act] ?? 'Warning';
    const what = a === 'None' ? 'no action' : a === 'Warning' ? 'warning only' : null;
    const failT = val('COM_FAIL_ACT_T');
    let text = what
      ? `Fence breach → ${what} (GF_ACTION=${g(act)})`
      : `Fence breach${actionSteps(a, `GF_ACTION=${g(act)}`, failT ?? 0)}`;
    const hor = val('GF_MAX_HOR_DIST');
    const ver = val('GF_MAX_VER_DIST');
    const lims = [
      ...(hor != null && hor > 0 ? [`${g(hor)} m from Home (GF_MAX_HOR_DIST)`] : []),
      ...(ver != null && ver > 0 ? [`${g(ver)} m above Home (GF_MAX_VER_DIST)`] : []),
    ];
    if (lims.length) text += `; PX4 limits ${lims.join(', ')}`;
    add('geofence', a, text, a === 'Return' || a === 'Land' ? ['COM_FAIL_ACT_T'] : []);
  }

  // Flight time
  const tmax = val('COM_FLT_TIME_MAX');
  const low = val('COM_LOW_BAT_ACT');
  if (tmax == null || low == null)
    add('flight_time', null, '', ['COM_FLT_TIME_MAX', 'COM_LOW_BAT_ACT'].filter(n => val(n) == null));
  else {
    const head =
      tmax > 0
        ? `Return after ${g(Math.round((tmax / 60) * 10) / 10)} min of flight (COM_FLT_TIME_MAX)`
        : `No PX4 flight-time limit (COM_FLT_TIME_MAX=${g(tmax)})`;
    add(
      'flight_time',
      tmax > 0 ? 'Return' : 'None',
      `${head}; remaining flight time low → ${LOW_BAT_REMAINING_TIME[low] ?? 'Warning'} (COM_LOW_BAT_ACT=${g(low)})`,
      []
    );
  }
  return out;
}

/** Fleet API fields derived from the live PX4 parameters (failsafe sentences, limits, battery thresholds). */
function px4Derived(params: Px4Params | null | undefined) {
  const p = params || {};
  return {
    px4_failsafes: px4FailsafesFor(p),
    limits: {
      gf_max_hor_dist: p.GF_MAX_HOR_DIST ?? null,
      gf_max_ver_dist: p.GF_MAX_VER_DIST ?? null,
      mpc_xy_cruise: p.MPC_XY_CRUISE ?? null,
    },
    thresholds: { low: p.BAT_LOW_THR ?? null, crit: p.BAT_CRIT_THR ?? null, emergency: p.BAT_EMERGEN_THR ?? null },
  };
}

function makeCannedDrone(
  name: string,
  home: { lat: number; lon: number },
  batteryPct: number,
  sats: number,
  heading: number,
  stampSec: number,
  px4Params: Record<string, number>
): FleetDrone {
  const derived = px4Derived(px4Params);
  return {
    name,
    online: true,
    armed: false,
    mode: 'AUTO_LOITER',
    // drone_core reports LANDED whenever PX4 is disarmed
    landed_state: 'LANDED',
    landed_state_valid: true,
    disarmed_in_air: false,
    last_disarm_reason: null,
    failsafe: false,
    failsafe_reasons: [],
    home_valid: true,
    home: { lat: home.lat, lon: home.lon, alt_amsl: HOME_ALT_AMSL, valid: true },
    position: { north: 0, east: 0, altitude: 0.1, heading, valid: true },
    gps: {
      lat: home.lat,
      lon: home.lon,
      alt_msl: 12.0,
      valid: true,
      fix: '3D',
      satellites: sats,
    },
    velocity: { north: 0, east: 0, down: 0 },
    battery: {
      percent: batteryPct,
      voltage: Number((14.0 + (batteryPct / 100) * 2.6).toFixed(2)),
      warning: 'NONE',
      low_remaining_time: false,
      thresholds: derived.thresholds,
    },
    limits: derived.limits,
    px4_failsafes: derived.px4_failsafes,
    health: {
      score: 100,
      warnings: [],
      failures: [],
      can_arm: true,
    },
    controller: null,
    target: null,
    next: null,
    attitude: { roll: 0.2, pitch: -0.1 },
    position_health: { trusted: true, warnings: [] },
    capabilities: {
      modes: [
        { name: 'patrol', nav_state: 23, registered: true, heartbeat_fresh: true, version: '1.0.0' },
      ],
      drone_core_build: 'mock-sha-1e42acf',
      ...({
        drone_core_git_sha: '1e42acf12345',
        px4_firmware_version: '1.18.0',
        onboard_logger_ok: true,
        remote_id: { status_ok: true, com_arm_odid: 1 },
        px4_params: { ...px4Params },
      } as any),
    },
    job: null,
    detections: null,
    raw: {
      header: { stamp: { sec: stampSec, nanosec: 0 } },
      arming_state: 'DISARMED',
      nav_state: 'AUTO_LOITER',
      local_x: HOME_LOCAL.x,
      local_y: HOME_LOCAL.y,
      home_x: HOME_LOCAL.x,
      home_y: HOME_LOCAL.y,
      home_z: HOME_LOCAL.z,
    },
  };
}

function makeDefaultPreflight(drone: FleetDrone): PreflightData {
  const pct = Math.round(drone.battery.percent ?? 0);
  const sats = drone.gps.satellites ?? 0;
  return {
    drone: drone.name,
    ready: true,
    bvlos_mode: false,
    failing: [],
    manifest: { release: '2026.12.03-v1', hash: '9ae484d1' },
    time: Math.round(Date.now() / 10) / 100,
    checks: [
      { id: 'software', ok: true, detail: 'Matches frozen release 2026.12.03-v1' },
      { id: 'px4_params', ok: true, detail: '14/14 safety parameters match baseline' },
      { id: 'can_arm', ok: true, detail: 'PX4 pre-flight checks pass (can_arm=true)' },
      { id: 'failsafe', ok: true, detail: 'no active PX4 failsafe' },
      { id: 'geofence', ok: true, detail: '4 corners synced onboard (hash a1b2c3d4)' },
      { id: 'gps', ok: true, detail: `3D fix, ${sats} satellites, EKF2 trusted` },
      { id: 'battery', ok: true, detail: `${pct}% (${drone.battery.voltage?.toFixed(1)} V, min 50%)` },
      { id: 'airspace', ok: true, detail: 'ADS-B feed live (0.4 s age, 0 conflicts)' },
      { id: 'logger', ok: true, detail: 'PX4 ULog active on SD card' },
      { id: 'remote_id', ok: true, detail: 'Attested FAA DoC module RID-01' },
    ],
  };
}

function makeDefaultFence(): FenceInfo {
  const c = DRONE_HOMES.drone1;
  const dLat = 200 / M_PER_DEG;
  const dLon = 200 / (M_PER_DEG * Math.cos((c.lat * Math.PI) / 180));
  return {
    fence: {
      inclusion: [
        [Number((c.lat + dLat).toFixed(6)), Number((c.lon - dLon).toFixed(6))],
        [Number((c.lat + dLat).toFixed(6)), Number((c.lon + dLon).toFixed(6))],
        [Number((c.lat - dLat).toFixed(6)), Number((c.lon + dLon).toFixed(6))],
        [Number((c.lat - dLat).toFixed(6)), Number((c.lon - dLon).toFixed(6))],
      ],
      exclusions: [],
      max_altitude_m: 90,
      min_cruise_altitude_m: 10,
      rtl_return_alt_m: 35,
      rally_points: [{ name: 'R1', lat: c.lat + 0.0002, lon: c.lon + 0.0002, alt_m: 0 }],
      updated: '2026-12-03T12:00:00Z',
      by: 'admin',
    },
    drones: {
      drone1: { applies: true, onboard: true, hash: 'a1b2c3d4', configured_hash: 'a1b2c3d4', points: 4, rally_points: 1, rtl_return_alt_m: 35 },
      drone2: { applies: true, onboard: true, hash: 'a1b2c3d4', configured_hash: 'a1b2c3d4', points: 4, rally_points: 1, rtl_return_alt_m: 35 },
      drone3: { applies: true, onboard: true, hash: 'a1b2c3d4', configured_hash: 'a1b2c3d4', points: 4, rally_points: 1, rtl_return_alt_m: 35 },
    },
  };
}

function makeDefaultFlights(): FlightReport[] {
  const startMs = Date.now() - 15 * 60 * 1000;
  const endMs = startMs + 185 * 1000;
  const startIso = new Date(startMs).toISOString();
  const endIso = new Date(endMs).toISOString();
  return [
    {
      id: 'flight-20261203-drone1',
      drone: 'drone1',
      operator: 'admin',
      version: {
        stamp_status: 'flight_time',
        git_sha: '9ae484d',
        drone_core_git_sha: '1e42acf',
        geofence_onboard_hash: 'a1b2c3d4',
        px4_params_sha256: 'f00dbabe',
        px4_ulog_file: 'log_001.ulg',
        px4_ulog_sha256: 'deadbeef1234',
        px4_ulog_status: 'ok',
        px4_log_id: 1,
        px4_log_mtime_utc: endIso,
      },
      recording: {
        source: 'cloud_live',
        onboard_backfilled: false,
        backfilled_samples: 0,
        samples_missing: false,
        home_unknown: false,
        px4_ulog_file: 'log_001.ulg',
        px4_ulog_sha256: 'deadbeef1234',
        px4_ulog_size: 245760,
        px4_ulog_status: 'ok',
        px4_log_id: 1,
        px4_log_mtime_utc: endIso,
      },
      start_iso: startIso,
      end_iso: endIso,
      duration_s: 185,
      airborne_s: 172,
      samples_count: 925,
      verdict: 'NOMINAL',
      headline: 'North Yard Inspection · 45 m peak above Home',
      altitude: {
        commanded_agl_m: 45,
        reported_max_agl_m: 45.2,
        effective_peak_agl_m: 45.2,
        overshoot_m: 0.2,
        start_amsl_m: 12.0,
        peak_amsl_m: 57.2,
        end_amsl_m: 12.0,
        amsl_drift_m: 0.0,
      },
      dynamics: {
        max_horizontal_speed_mps: 7.8,
        max_climb_rate_mps: 3.1,
        max_descent_rate_mps: 2.0,
        max_roll_deg: 11.4,
        max_pitch_deg: 12.1,
      },
      navigation: {
        gps_fix: '3D',
        satellites_min: 13,
        satellites_max: 15,
        hdop_max: 0.7,
        vdop_max: 0.9,
        h_acc_max_m: 0.5,
        v_acc_max_m: 0.8,
        untrusted_samples: 0,
        position_invalid_samples: 0,
        estimator_warnings: [],
      },
      power: {
        start_v: 16.5,
        min_v: 15.6,
        end_v: 15.8,
        voltage_sag_v: 0.9,
        start_percent: 98,
        end_percent: 84,
      },
      failsafes: {
        triggered: false,
        reasons: [],
      },
      findings: [
        {
          code: 'ALT_OK',
          severity: 'OK',
          subsystem: 'Altitude',
          title: 'Stayed within 90 m ceiling',
          detail: 'Peak 45.2 m above Home vs 90 m site ceiling.',
          recommendation: 'None',
        },
      ],
      events: [
        {
          time: new Date(startMs + 5_000).toISOString(),
          operator: 'admin',
          drone: 'drone1',
          command: 'takeoff',
          args: { altitude: 45 },
          ok: true,
          message: 'Climbing to 45 m',
        },
        {
          time: new Date(startMs + 170_000).toISOString(),
          operator: 'admin',
          drone: 'drone1',
          command: 'land',
          args: {},
          ok: true,
          message: 'Landing at home',
        },
      ],
      series: [
        { t: 0, agl: 0.1, amsl: 12.1, mode: 'AUTO_TAKEOFF', vz: -2.5, roll: 0, pitch: 0, bat_v: 16.5 },
        { t: 30, agl: 45.0, amsl: 57.0, mode: 'OFFBOARD', vz: 0, roll: 2, pitch: -4, bat_v: 16.1 },
        { t: 140, agl: 45.2, amsl: 57.2, mode: 'AUTO_RTL', vz: 0, roll: -1, pitch: 2, bat_v: 15.7 },
        { t: 185, agl: 0.1, amsl: 12.1, mode: 'AUTO_LAND', vz: 0, roll: 0, pitch: 0, bat_v: 15.8 },
      ],
    },
  ];
}

function makeRawFlightJsonl(): string {
  const base = DRONE_HOMES.drone1;
  const samples = [
    { t: 0, latitude: base.lat, longitude: base.lon, agl: 0.1, nav_state: 'AUTO_TAKEOFF', failsafe_reasons: [] },
    { t: 30, latitude: base.lat + 0.00025, longitude: base.lon + 0.00015, agl: 45.0, nav_state: 'OFFBOARD', failsafe_reasons: [] },
    { t: 95, latitude: base.lat + 0.00035, longitude: base.lon - 0.00015, agl: 45.2, nav_state: 'OFFBOARD', failsafe_reasons: [] },
    { t: 150, latitude: base.lat + 0.00005, longitude: base.lon, agl: 22.0, nav_state: 'AUTO_RTL', failsafe_reasons: [] },
    { t: 185, latitude: base.lat, longitude: base.lon, agl: 0.1, nav_state: 'AUTO_LAND', failsafe_reasons: [] },
  ];
  return samples.map(s => JSON.stringify(s)).join('\n') + '\n';
}

export type DronePatch = Omit<Partial<FleetDrone>, 'position' | 'battery' | 'gps' | 'velocity'> & {
  position?: Partial<FleetDrone['position']>;
  battery?: Partial<FleetDrone['battery']>;
  gps?: Partial<FleetDrone['gps']>;
  velocity?: Partial<FleetDrone['velocity']>;
};

export interface RecordedSessionCall {
  method: string;
  authorization: string;
}

export interface CommandResponseOverride {
  status: number;
  body: unknown;
  delayMs?: number;
}

export interface MockFleetController {
  requests: RecordedRequest[];
  commands: RecordedCommand[];
  sessionCalls: RecordedSessionCall[];
  /** URLs the page opened the telemetry WebSocket with. */
  socketUrls: string[];
  drones: Record<string, FleetDrone>;
  preflights: Record<string, PreflightData>;
  fenceInfo: FenceInfo;
  flights: FlightReport[];
  pushTelemetry: () => void;
  updateDrone: (name: string, patch: DronePatch) => void;
  /** Move PX4 Home (it re-sets at arming) or make it unknown (null): north/east/altitude go null like the API. */
  setHome: (name: string, home: { lat: number; lon: number } | null) => void;
  setTelemetryFrozen: (name: string, frozen: boolean) => void;
  /** Change live PX4 parameters (null = no longer reported); failsafe texts, limits and thresholds follow. */
  setPx4Params: (name: string, params: Record<string, number | null>) => void;
  setCommandResponse: (cmd: string, response: CommandResponseOverride | null) => void;
  queuePreflightOnce: (name: string, response: PreflightData | 'error') => void;
  pushAlert: (opts?: { drone?: string; kind?: 'geofence' | 'battery' | 'link_lost'; message?: string }) => void;
  /** Replace aircraft/conflicts/feed on GET /traffic. */
  setTraffic: (patch: Partial<TrafficSnap>) => void;
  /** Add an entry to GET /log (newest first), stamped now unless time is given. */
  pushLog: (entry: Omit<LogEntry, 'time'> & { time?: string }) => void;
  clearRequests: () => void;
  dispose: () => void;
}

export async function installMockFleet(
  page: Page,
  options: MockFleetOptions = {}
): Promise<MockFleetController> {
  const operator = options.operator ?? 'admin';
  const role = options.role ?? 'admin';

  let stampSec = Math.floor(Date.now() / 1000);
  // The fence pins in GET /config match the live PX4 values; "not pinned" here means PX4's limit is off (0).
  const px4Params: Record<string, number> = {
    ...DEFAULT_PX4_PARAMS,
    GF_MAX_HOR_DIST: options.geofenceRadiusM === undefined ? 150 : options.geofenceRadiusM ?? 0,
    GF_MAX_VER_DIST: options.maxAltitudeM === undefined ? 120 : options.maxAltitudeM ?? 0,
  };
  const drones: Record<string, FleetDrone> = {
    drone1: makeCannedDrone('drone1', DRONE_HOMES.drone1, 94, 14, 0, stampSec, px4Params),
    drone2: makeCannedDrone('drone2', DRONE_HOMES.drone2, 82, 12, 90, stampSec, px4Params),
    drone3: makeCannedDrone('drone3', DRONE_HOMES.drone3, 88, 15, 180, stampSec, px4Params),
  };

  const preflights: Record<string, PreflightData> = {
    drone1: makeDefaultPreflight(drones.drone1),
    drone2: makeDefaultPreflight(drones.drone2),
    drone3: makeDefaultPreflight(drones.drone3),
  };

  const patrols: Record<string, PatrolStatus> = {
    drone1: { loaded: false, running: false, finished: false, item: 0, items: 0, progress: 0, paused: false },
    drone2: { loaded: false, running: false, finished: false, item: 0, items: 0, progress: 0, paused: false },
    drone3: { loaded: false, running: false, finished: false, item: 0, items: 0, progress: 0, paused: false },
  };

  const fenceInfo: FenceInfo = makeDefaultFence();
  if (options.noFence) fenceInfo.fence = null;
  const flights: FlightReport[] = makeDefaultFlights();
  const activeJobs: Record<string, Job> = {};
  const jobsHistory: Job[] = [];
  const log: LogEntry[] = [];
  const trafficSnap: TrafficSnap = {
    feed: { source: 'mock-adsb', ok: true, age_s: 0.4, polling: true, error: null },
    aircraft: [],
    conflicts: {},
  };

  const plugins: PluginInfo[] = [
    { id: 'inspect', name: 'Inspect', version: '1.0.0', ui: 'builtin:inspect', source: 'bundled', operator: 'plugin:inspect' },
    { id: 'patrol', name: 'Patrol', version: '1.0.0', ui: 'builtin:patrol', source: 'bundled', operator: 'plugin:patrol' },
    { id: 'search', name: 'Search', version: '1.0.0', ui: 'builtin:search', source: 'bundled', operator: 'plugin:search' },
    { id: 'follow', name: 'Follow', version: '1.0.0', ui: 'builtin:follow', source: 'bundled', operator: 'plugin:follow' },
    {
      id: 'dispatch',
      name: 'Dispatch',
      version: '1.0.0',
      ui: options.includeOfflineExternalPlugin ? '/ui/job.js' : 'builtin:dispatch',
      source: 'installed',
      operator: 'plugin:dispatch',
    },
  ];

  for (const id of Object.keys(options.pluginUis || {})) {
    const known = plugins.find(p => p.id === id);
    if (known) known.ui = '/ui/job.js';
    else plugins.push({ id, name: id[0].toUpperCase() + id.slice(1), version: '1.0.0', ui: '/ui/job.js', source: 'installed', operator: `plugin:${id}` });
  }
  for (const [droneName, j] of Object.entries(options.activeJobs || {})) {
    activeJobs[droneName] = {
      id: `job-seed-${droneName}`, drone: droneName, operator: 'pilot1', args: {}, status: 'running', result: null,
      reason: '', text: `Executing ${j.plugin} mission`, started: new Date().toISOString(), ended: null, links: {}, ...j,
    };
  }

  const requests: RecordedRequest[] = [];
  const commands: RecordedCommand[] = [];
  const sessionCalls: RecordedSessionCall[] = [];
  const socketUrls: string[] = [];
  const wsClients = new Set<WebSocketRoute>();
  const frozenTelemetry = new Set<string>();
  const preflightQueue: Record<string, Array<PreflightData | 'error'>> = {};
  const commandResponses: Record<string, CommandResponseOverride> = {};

  const bumpStamps = () => {
    stampSec += 1;
    for (const d of Object.values(drones)) {
      if (d.online && !frozenTelemetry.has(d.name)) {
        d.raw = {
          ...(d.raw || {}),
          header: { stamp: { sec: stampSec, nanosec: 0 } },
        };
      }
    }
  };

  const buildFleetMessage = () =>
    JSON.stringify({
      type: 'fleet',
      connected: true,
      drones: Object.values(drones),
    });

  const pushTelemetry = () => {
    bumpStamps();
    const payload = buildFleetMessage();
    wsClients.forEach(ws => {
      try {
        ws.send(payload);
      } catch {
        wsClients.delete(ws);
      }
    });
  };

  const updateDrone: MockFleetController['updateDrone'] = (name, patch) => {
    const cur = drones[name];
    if (!cur) throw new Error(`Unknown mock drone: ${name}`);
    const nextPos = patch.position ? { ...cur.position, ...patch.position } : cur.position;
    const home = patch.home ?? cur.home;
    // GPS follows the position from Home; without Home (or north/east) the drone stays where it is.
    const placed =
      home?.valid && home.lat != null && home.lon != null && nextPos.north != null && nextPos.east != null
        ? {
            lat: home.lat + nextPos.north / M_PER_DEG,
            lon: home.lon + nextPos.east / (M_PER_DEG * Math.cos((home.lat * Math.PI) / 180)),
          }
        : {};
    const nextGps = {
      ...cur.gps,
      ...placed,
      ...(patch.gps || {}),
    };
    const nextBat = patch.battery ? { ...cur.battery, ...patch.battery } : cur.battery;
    const nextVel = patch.velocity ? { ...cur.velocity, ...patch.velocity } : cur.velocity;
    const merged: FleetDrone = {
      ...cur,
      ...patch,
      position: nextPos,
      gps: nextGps,
      battery: nextBat,
      velocity: nextVel,
    };
    // Like drone_core: disarmed is always LANDED; arming without a landed state given means it took off.
    if (patch.landed_state === undefined && patch.armed !== undefined && patch.armed !== cur.armed) {
      merged.landed_state = patch.armed ? 'AIRBORNE' : 'LANDED';
    }
    if (patch.armed === true && !cur.armed && patch.disarmed_in_air === undefined) merged.disarmed_in_air = false;
    // Failsafe sentences, limits and battery thresholds follow the live PX4 parameters unless the patch sets them.
    const derived = px4Derived((merged.capabilities as any)?.px4_params);
    if (patch.px4_failsafes === undefined) merged.px4_failsafes = derived.px4_failsafes;
    if (patch.limits === undefined) merged.limits = derived.limits;
    if (patch.battery?.thresholds === undefined) merged.battery = { ...merged.battery, thresholds: derived.thresholds };
    merged.raw = {
      ...(merged.raw || {}),
      arming_state: merged.armed ? 'ARMED' : 'DISARMED',
      nav_state: merged.mode || 'AUTO_LOITER',
    };
    if (nextPos.north != null && nextPos.east != null) {
      merged.raw.local_x = Number(merged.raw.home_x ?? HOME_LOCAL.x) + nextPos.north;
      merged.raw.local_y = Number(merged.raw.home_y ?? HOME_LOCAL.y) + nextPos.east;
    }
    drones[name] = merged;
    pushTelemetry();
  };

  const setPx4Params: MockFleetController['setPx4Params'] = (name, params) => {
    const cur = drones[name];
    if (!cur) throw new Error(`Unknown mock drone: ${name}`);
    const next: Record<string, number> = { ...((cur.capabilities as any)?.px4_params || {}) };
    for (const [k, v] of Object.entries(params)) {
      if (v == null) delete next[k];
      else next[k] = v;
    }
    updateDrone(name, { capabilities: { ...(cur.capabilities as any), px4_params: next } });
  };

  const setHome: MockFleetController['setHome'] = (name, home) => {
    const cur = drones[name];
    if (!cur) throw new Error(`Unknown mock drone: ${name}`);
    if (!home) {
      updateDrone(name, {
        home_valid: false,
        home: { lat: null, lon: null, alt_amsl: null, valid: false },
        position: { north: null, east: null, altitude: null },
      });
      return;
    }
    // Keep the drone where it is; its north/east are now measured from the new Home.
    const lat = cur.gps.lat ?? home.lat;
    const lon = cur.gps.lon ?? home.lon;
    const north = (lat - home.lat) * M_PER_DEG;
    const east = (lon - home.lon) * M_PER_DEG * Math.cos((home.lat * Math.PI) / 180);
    updateDrone(name, {
      home_valid: true,
      home: { lat: home.lat, lon: home.lon, alt_amsl: HOME_ALT_AMSL, valid: true },
      position: { north, east, altitude: cur.position.altitude ?? 0.1 },
      gps: { lat, lon },
    });
  };

  const pushAlert: MockFleetController['pushAlert'] = (opts = {}) => {
    const target = opts.drone ?? 'drone1';
    const kind = opts.kind ?? 'geofence';
    if (kind === 'geofence') {
      updateDrone(target, {
        armed: true,
        failsafe: true,
        failsafe_reasons: ['geofence_breached'],
      });
    } else if (kind === 'link_lost') {
      updateDrone(target, {
        armed: true,
        failsafe: true,
        failsafe_reasons: ['gcs_connection_lost'],
      });
    } else if (kind === 'battery') {
      updateDrone(target, {
        armed: true,
        battery: {
          percent: 14,
          voltage: 13.7,
          warning: 'CRITICAL',
          low_remaining_time: true,
        },
      });
    }
  };

  // Keep telemetry timestamps fresh every 500 ms so the 3 s STALE rule does not fire unintentionally.
  const heartbeat = setInterval(pushTelemetry, 500);
  const dispose = () => clearInterval(heartbeat);
  page.on('close', dispose);

  // Intercept external Leaflet map tiles & camera MJPEG stream so tests never touch external servers or :8080.
  await page.route('**/*arcgisonline.com/**', route =>
    route.fulfill({ status: 200, contentType: 'image/png', body: TINY_PNG })
  );
  await page.route('**/*openstreetmap.org/**', route =>
    route.fulfill({ status: 200, contentType: 'image/png', body: TINY_PNG })
  );
  await page.route('**/camera/**', route =>
    route.fulfill({ status: 200, contentType: 'image/png', body: TINY_PNG })
  );

  // The web server's login endpoints: a session cookie stands for the key, which the page never keeps.
  let sessionActive = false;
  const sessionInfo = () => ({
    operator,
    role,
    expires_at: new Date(Date.now() + (options.sessionExpiresInMs ?? 12 * 3600 * 1000)).toISOString(),
  });

  // Auto-login (POST only) signs the page in immediately unless disabled for manual login tests.
  await page.route('**/api/auto-login', route => {
    if (route.request().method().toUpperCase() !== 'POST') {
      return route.fulfill({ status: 405, contentType: 'application/json', body: JSON.stringify({ detail: 'method not allowed' }) });
    }
    if (options.autoLogin === false) {
      return route.fulfill({
        status: 404,
        contentType: 'application/json',
        body: JSON.stringify({ detail: 'auto-login off' }),
      });
    }
    sessionActive = true;
    return route.fulfill({ status: 200, contentType: 'application/json', body: JSON.stringify(sessionInfo()) });
  });

  // /api/session: POST logs in with a key, GET is the current session, DELETE logs out.
  await page.route('**/api/session', route => {
    const req = route.request();
    const method = req.method().toUpperCase();
    const authorization = req.headers()['authorization'] || '';
    sessionCalls.push({ method, authorization });
    const json = (status: number, data: unknown) =>
      route.fulfill({ status, contentType: 'application/json', body: JSON.stringify(data) });
    if (method === 'POST') {
      if (!authorization.startsWith('Bearer ') || authorization.slice('Bearer '.length).trim() === '') {
        return json(401, { detail: 'invalid key' });
      }
      sessionActive = true;
      return json(200, sessionInfo());
    }
    if (method === 'GET') {
      return json(200, sessionActive ? sessionInfo() : { operator: null, role: null });
    }
    if (method === 'DELETE') {
      sessionActive = false;
      return route.fulfill({ status: 204, body: '' });
    }
    return route.fulfill({ status: 405, body: '' });
  });

  // Intercept WebSocket /api/v1/telemetry (5 Hz live fleet telemetry stream).
  await page.routeWebSocket(/\/api\/v1\/telemetry/, ws => {
    socketUrls.push(ws.url());
    wsClients.add(ws);
    ws.onClose(() => {
      wsClients.delete(ws);
    });
    bumpStamps();
    ws.send(buildFleetMessage());
  });

  // Intercept all /api/v1/... HTTP endpoints.
  await page.route('**/api/v1/**', async (route: Route) => {
    const req = route.request();
    const method = req.method().toUpperCase();
    const url = new URL(req.url());
    const apiPath = url.pathname.replace(/^\/api\/v1/, '') || '/';
    let body: any = undefined;
    const rawPost = req.postData();
    if (rawPost) {
      try {
        body = JSON.parse(rawPost);
      } catch {
        body = rawPost;
      }
    }

    requests.push({
      method,
      path: apiPath,
      query: url.search,
      body,
      timestamp: Date.now(),
      authorization: req.headers()['authorization'] || '',
      uiPlugin: req.headers()['x-droneos-ui-plugin'] || '',
    });

    const json = (status: number, data: unknown) =>
      route.fulfill({
        status,
        contentType: 'application/json',
        body: JSON.stringify(data),
      });

    if (method === 'GET' && apiPath === '/health') {
      return json(200, { ok: true, connected: true, drones: Object.keys(drones).length });
    }
    if (method === 'GET' && apiPath === '/me') {
      return json(200, { operator, role });
    }
    if (method === 'GET' && apiPath === '/config') {
      const pinned = {
        radius_m: options.geofenceRadiusM === undefined ? 150 : options.geofenceRadiusM,
        max_altitude_m: options.maxAltitudeM === undefined ? 120 : options.maxAltitudeM,
      };
      return json(200, {
        geofence: pinned,
        pinned,
        live: Object.fromEntries(Object.values(drones).map(d => [d.name, d.limits ?? null])),
        max_speed_mps: options.maxSpeedMps ?? 12,
      });
    }
    if (method === 'GET' && apiPath === '/traffic') {
      return json(200, trafficSnap);
    }
    if (method === 'GET' && apiPath === '/log') {
      return json(200, log);
    }
    if (method === 'GET' && apiPath === '/operators') {
      return json(200, [
        { name: 'admin', role: 'admin', source: 'file' },
        { name: 'pilot1', role: 'pilot', source: 'account', by: 'admin' },
      ]);
    }
    if (method === 'GET' && apiPath === '/bvlos') {
      return json(200, {
        enabled: false,
        frozen: true,
        manifest: { release: '2026.12.03-v1', hash: '9ae484d1' },
      });
    }

    // Geofence CRUD
    if (apiPath === '/geofence') {
      if (method === 'GET') {
        return json(200, fenceInfo);
      }
      if (method === 'PUT') {
        fenceInfo.fence = {
          inclusion: body.inclusion,
          exclusions: body.exclusions || [],
          max_altitude_m: body.max_altitude_m,
          min_cruise_altitude_m: body.min_cruise_altitude_m ?? 0,
          rtl_return_alt_m: body.rtl_return_alt_m ?? 30,
          rally_points: body.rally_points || [],
          updated: new Date().toISOString(),
          by: operator,
        };
        for (const n of Object.keys(drones)) {
          fenceInfo.drones[n] = {
            applies: true,
            onboard: true,
            hash: 'updatedhash',
            configured_hash: 'updatedhash',
            points: body.inclusion.length,
            rally_points: (body.rally_points || []).length,
            rtl_return_alt_m: body.rtl_return_alt_m ?? 30,
          };
        }
        return json(200, fenceInfo);
      }
      if (method === 'DELETE') {
        fenceInfo.fence = null;
        return json(200, fenceInfo);
      }
    }
    if (method === 'POST' && apiPath === '/geofence/sync') {
      return json(200, { ok: true });
    }

    // Plugins & Jobs
    if (method === 'GET' && apiPath === '/plugins') {
      return json(200, plugins);
    }
    const uiMatch = apiPath.match(/^\/plugins\/([^/]+)\/ui\/job\.js$/);
    if (method === 'GET' && uiMatch && options.pluginUis?.[uiMatch[1]] !== undefined) {
      return route.fulfill({ status: 200, contentType: 'text/javascript', body: options.pluginUis[uiMatch[1]] });
    }
    if (method === 'GET' && apiPath === '/plugins/patrol/routes') {
      return json(200, options.patrolRoutes || {});
    }
    if (method === 'PUT' && apiPath.startsWith('/plugins/patrol/drones/')) {
      return json(200, { ok: true });
    }
    if (method === 'GET' && apiPath === '/plugins/inspect/reports') {
      return json(200, []);
    }
    if (apiPath.startsWith('/plugins/dispatch/') && options.incidents) {
      if (method === 'GET' && apiPath === '/plugins/dispatch/api/incidents') return json(200, options.incidents);
      if (method === 'POST' && apiPath.startsWith('/plugins/dispatch/api/dispatch/resolve/')) return json(200, { ok: true });
    }
    if (apiPath.startsWith('/plugins/dispatch/')) {
      return json(503, { detail: 'Plugin service offline' });
    }
    const ownMatch = apiPath.match(/^\/plugins\/([^/]+)\//);
    if (ownMatch && options.pluginUis?.[ownMatch[1]] !== undefined) {
      // A plugin service of its own can answer 401 (it isn't the operator's session that failed)
      if (apiPath.endsWith('/unauthorized')) return json(401, { detail: 'plugin says no' });
      return json(200, { ok: true, path: apiPath });
    }
    if (method === 'GET' && apiPath === '/jobs/active') {
      return json(200, activeJobs);
    }
    if (method === 'GET' && apiPath === '/jobs') {
      return json(200, jobsHistory);
    }

    // Flights & FAA exports
    if (method === 'GET' && apiPath === '/flights') {
      return json(200, flights);
    }
    const flightExportMatch = apiPath.match(/^\/flights\/([^/]+)\/(raw|csv|bundle\.zip)$/);
    if (method === 'GET' && flightExportMatch) {
      const [, fid, kind] = flightExportMatch;
      if (kind === 'raw') {
        return route.fulfill({
          status: 200,
          contentType: 'application/x-ndjson',
          body: makeRawFlightJsonl(),
        });
      }
      if (kind === 'csv') {
        return route.fulfill({
          status: 200,
          contentType: 'text/csv',
          body: `flight_id,t,lat,lon,agl_m,mode\n${fid},0,37.4122,-121.9989,0.1,AUTO_TAKEOFF\n${fid},30,37.41245,-121.99875,45.0,OFFBOARD\n`,
        });
      }
      if (kind === 'bundle.zip') {
        const zipBuf = buildSingleFileZip(
          'SUMMARY.md',
          `# FAA Flight Bundle: ${fid}\nVerdict: NOMINAL\n`
        );
        return route.fulfill({
          status: 200,
          contentType: 'application/zip',
          body: zipBuf,
        });
      }
    }
    const flightDetailMatch = apiPath.match(/^\/flights\/([^/]+)$/);
    if (method === 'GET' && flightDetailMatch) {
      const fid = decodeURIComponent(flightDetailMatch[1]);
      const hit = flights.find(f => f.id === fid);
      return hit ? json(200, hit) : json(404, { detail: 'Not found' });
    }

    // Drones list & per-drone endpoints
    if (method === 'GET' && apiPath === '/drones') {
      return json(200, Object.values(drones));
    }

    const droneSubMatch = apiPath.match(/^\/drones\/([^/]+)(?:\/(.+))?$/);
    if (droneSubMatch) {
      const droneName = decodeURIComponent(droneSubMatch[1]);
      const sub = droneSubMatch[2] || '';
      const dr = drones[droneName];
      if (!dr) return json(404, { detail: `Unknown drone ${droneName}` });

      if (!sub && method === 'GET') {
        return json(200, dr);
      }
      if (sub === 'patrol' && method === 'GET') {
        return json(200, patrols[droneName]);
      }
      if (sub === 'preflight' && method === 'GET') {
        const queued = preflightQueue[droneName];
        if (queued && queued.length > 0) {
          const next = queued.shift()!;
          if (next === 'error') {
            return json(500, { detail: 'Transient preflight check error' });
          }
          return json(200, next);
        }
        return json(200, preflights[droneName]);
      }

      if (sub === 'control') {
        if (method === 'POST') {
          commands.push({ drone: droneName, command: 'control', args: body, method, path: apiPath });
          log.unshift({
            time: new Date().toISOString(),
            operator,
            drone: droneName,
            command: 'take_control',
            args: body,
            ok: true,
            message: `${operator} took control`,
          });
          updateDrone(droneName, { controller: operator });
          return json(200, { drone: droneName, controller: operator, ok: true, message: 'In control' });
        }
        if (method === 'DELETE') {
          commands.push({ drone: droneName, command: 'release_control', args: undefined, method, path: apiPath });
          updateDrone(droneName, { controller: null });
          return json(200, { drone: droneName, controller: null, ok: true, message: 'Released' });
        }
      }

      if (sub === 'job') {
        if (method === 'POST') {
          commands.push({ drone: droneName, command: 'job', args: body, method, path: apiPath });
          if (options.patrolJobServiceDown && body?.plugin === 'patrol') {
            return json(503, { detail: 'Patrol plugin service unreachable' });
          }
          const job: Job = {
            id: `job-${Date.now()}`,
            drone: droneName,
            plugin: body.plugin,
            operator,
            args: body.args || {},
            status: 'running',
            result: null,
            reason: '',
            text: `Executing ${body.plugin} mission`,
            started: new Date().toISOString(),
            ended: null,
            links: {},
          };
          activeJobs[droneName] = job;
          updateDrone(droneName, {
            armed: true,
            mode: 'OFFBOARD',
            landed_state: 'AIRBORNE',
            controller: `plugin:${body.plugin}`,
            job: body.plugin,
            position: { altitude: Number(body.args?.altitude) || 45 },
          });
          return json(200, job);
        }
        if (method === 'DELETE') {
          commands.push({ drone: droneName, command: 'abort_job', args: body, method, path: apiPath });
          delete activeJobs[droneName];
          updateDrone(droneName, { job: null, mode: 'AUTO_LOITER' });
          return json(200, { ok: true });
        }
      }

      // Direct flight command: POST /drones/{name}/{cmd}
      if (method === 'POST' && sub) {
        commands.push({ drone: droneName, command: sub, args: body, method, path: apiPath });
        const override = commandResponses[sub];
        if (override) {
          if (override.delayMs && override.delayMs > 0) {
            await new Promise(resolve => setTimeout(resolve, override.delayMs));
          }
          if (override.status >= 200 && override.status < 300) {
            const resBody = override.body as Record<string, any> | null | undefined;
            log.unshift({
              time: new Date().toISOString(),
              operator,
              drone: droneName,
              command: sub,
              args: body,
              ok: Boolean(resBody?.ok),
              message: typeof resBody?.message === 'string' ? resBody.message : `${sub} accepted`,
            });
          }
          return json(override.status, override.body);
        }
        log.unshift({
          time: new Date().toISOString(),
          operator,
          drone: droneName,
          command: sub,
          args: body,
          ok: true,
          message: `${sub} accepted`,
        });
        if (sub === 'patrol') {
          patrols[droneName] = {
            loaded: true,
            running: true,
            finished: false,
            item: 1,
            items: (body?.route?.length || 2) + 1,
            progress: 0.25,
            paused: false,
          };
          updateDrone(droneName, {
            armed: true,
            mode: 'AUTO_MISSION',
            landed_state: 'AIRBORNE',
            position: { altitude: Number(body?.altitude) || 30 },
          });
        }
        return json(200, {
          drone: droneName,
          command: sub,
          ok: true,
          message: `${sub} accepted`,
        });
      }
    }

    return json(200, {});
  });

  return {
    requests,
    commands,
    sessionCalls,
    socketUrls,
    drones,
    preflights,
    fenceInfo,
    flights,
    pushTelemetry,
    updateDrone,
    setHome,
    setPx4Params,
    setTelemetryFrozen: (name: string, frozen: boolean) => {
      if (frozen) frozenTelemetry.add(name);
      else frozenTelemetry.delete(name);
    },
    setCommandResponse: (cmd: string, response: CommandResponseOverride | null) => {
      if (response == null) delete commandResponses[cmd];
      else commandResponses[cmd] = response;
    },
    queuePreflightOnce: (name: string, response: PreflightData | 'error') => {
      if (!preflightQueue[name]) preflightQueue[name] = [];
      preflightQueue[name].push(response);
    },
    pushAlert,
    setTraffic: patch => {
      if (patch.feed) Object.assign(trafficSnap.feed, patch.feed);
      if (patch.aircraft !== undefined) trafficSnap.aircraft = patch.aircraft;
      if (patch.conflicts !== undefined) trafficSnap.conflicts = patch.conflicts;
    },
    pushLog: entry => {
      log.unshift({ time: new Date().toISOString(), ...entry });
    },
    clearRequests: () => {
      requests.length = 0;
      commands.length = 0;
      sessionCalls.length = 0;
    },
    dispose,
  };
}
