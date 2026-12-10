import zlib from 'node:zlib';
import type { Page, Route, WebSocketRoute } from '@playwright/test';
import type { FleetDrone } from '../src/api/fleet';
import type { FenceInfo } from '../src/command/GeofenceAdmin';
import type { FlightReport } from '../src/command/FlightReports';
import type { PatrolStatus, PreflightData } from '../src/command/status';
import type { Job } from '../src/command/apps/registry';
import type { PluginInfo } from '../src/command/apps/external';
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
  /** Whether GET /api/auto-login succeeds (default true). Set false to test manual login screen. */
  autoLogin?: boolean;
  /** Return 503 on POST /drones/{name}/job for patrol to exercise low-level patrol fallback. */
  patrolJobServiceDown?: boolean;
  /** Include an external plugin whose UI endpoint returns 503 to test offline plugin handling. */
  includeOfflineExternalPlugin?: boolean;
}

const DRONE_HOMES: Record<string, { lat: number; lon: number }> = {
  drone1: { lat: 37.4122, lon: -121.9989 },
  drone2: { lat: 37.4125, lon: -121.9985 },
  drone3: { lat: 37.4119, lon: -121.9993 },
};

function makeCannedDrone(
  name: string,
  home: { lat: number; lon: number },
  batteryPct: number,
  sats: number,
  heading: number,
  stampSec: number
): FleetDrone {
  return {
    name,
    online: true,
    armed: false,
    mode: 'AUTO_LOITER',
    landed_state: 'ON_GROUND',
    failsafe: false,
    failsafe_reasons: [],
    home_valid: true,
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
    },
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
        px4_firmware_version: 'v1.15.4',
        onboard_logger_ok: true,
        remote_id: { status_ok: true, com_arm_odid: 1 },
        px4_params: { NAV_DLL_ACT: 2, COM_DL_LOSS_T: 10, NAV_TRAFF_A_HOR: 500 },
      } as any),
    },
    job: null,
    detections: null,
    raw: {
      header: { stamp: { sec: stampSec, nanosec: 0 } },
      arming_state: 'DISARMED',
      nav_state: 'AUTO_LOITER',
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
      headline: 'North Yard Inspection · 45 m peak AGL',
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
          detail: 'Peak 45.2 m AGL vs 90 m site ceiling.',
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
  drones: Record<string, FleetDrone>;
  preflights: Record<string, PreflightData>;
  fenceInfo: FenceInfo;
  flights: FlightReport[];
  pushTelemetry: () => void;
  updateDrone: (name: string, patch: DronePatch) => void;
  setTelemetryFrozen: (name: string, frozen: boolean) => void;
  setCommandResponse: (cmd: string, response: CommandResponseOverride | null) => void;
  queuePreflightOnce: (name: string, response: PreflightData | 'error') => void;
  pushAlert: (opts?: { drone?: string; kind?: 'geofence' | 'battery' | 'link_lost'; message?: string }) => void;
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
  const drones: Record<string, FleetDrone> = {
    drone1: makeCannedDrone('drone1', DRONE_HOMES.drone1, 94, 14, 0, stampSec),
    drone2: makeCannedDrone('drone2', DRONE_HOMES.drone2, 82, 12, 90, stampSec),
    drone3: makeCannedDrone('drone3', DRONE_HOMES.drone3, 88, 15, 180, stampSec),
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

  const requests: RecordedRequest[] = [];
  const commands: RecordedCommand[] = [];
  const sessionCalls: RecordedSessionCall[] = [];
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
    const home = DRONE_HOMES[name] || { lat: cur.gps.lat ?? 37.4122, lon: cur.gps.lon ?? -121.9989 };
    const computedLat = home.lat + nextPos.north / M_PER_DEG;
    const computedLon = home.lon + nextPos.east / (M_PER_DEG * Math.cos((home.lat * Math.PI) / 180));
    const nextGps = {
      ...cur.gps,
      lat: computedLat,
      lon: computedLon,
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
    merged.raw = {
      ...(merged.raw || {}),
      arming_state: merged.armed ? 'ARMED' : 'DISARMED',
      nav_state: merged.mode || 'AUTO_LOITER',
    };
    drones[name] = merged;
    pushTelemetry();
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

  // Intercept auto-login so LoginGate signs in immediately unless disabled for manual login tests.
  await page.route('**/api/auto-login', route => {
    if (options.autoLogin === false) {
      return route.fulfill({
        status: 404,
        contentType: 'application/json',
        body: JSON.stringify({ detail: 'auto-login off' }),
      });
    }
    return route.fulfill({
      status: 200,
      contentType: 'application/json',
      body: JSON.stringify({ key: 'mock-test-token' }),
    });
  });

  // Intercept camera session cookie endpoint (/api/session).
  await page.route('**/api/session', route => {
    const req = route.request();
    const method = req.method().toUpperCase();
    const authorization = req.headers()['authorization'] || '';
    sessionCalls.push({ method, authorization });
    if (method === 'POST') {
      if (!authorization.startsWith('Bearer ') || authorization.slice('Bearer '.length).trim() === '') {
        return route.fulfill({
          status: 401,
          contentType: 'application/json',
          body: JSON.stringify({ detail: 'unauthorized' }),
        });
      }
      return route.fulfill({ status: 204, body: '' });
    }
    if (method === 'DELETE') {
      return route.fulfill({ status: 204, body: '' });
    }
    return route.fulfill({ status: 405, body: '' });
  });

  // Intercept WebSocket /api/v1/telemetry (5 Hz live fleet telemetry stream).
  await page.routeWebSocket(/\/api\/v1\/telemetry/, ws => {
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
      return json(200, { geofence: { radius_m: 150, max_altitude_m: 120 }, max_speed_mps: 12 });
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
    if (method === 'GET' && apiPath === '/plugins/patrol/routes') {
      return json(200, {});
    }
    if (method === 'PUT' && apiPath.startsWith('/plugins/patrol/drones/')) {
      return json(200, { ok: true });
    }
    if (method === 'GET' && apiPath === '/plugins/inspect/reports') {
      return json(200, []);
    }
    if (apiPath.startsWith('/plugins/dispatch/')) {
      return json(503, { detail: 'Plugin service offline' });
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
    drones,
    preflights,
    fenceInfo,
    flights,
    pushTelemetry,
    updateDrone,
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
