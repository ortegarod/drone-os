// Unified drone status, 3-second telemetry staleness rule, sort priority, and control badge helpers.
import { useEffect, useRef, useState } from 'react';
import { FleetDrone, FleetSnapshot, Px4Failsafe } from '../api/fleet';
import { SemanticState } from '../components/ui';
import type { Job } from './apps/registry';
import type { PluginInfo } from './apps/sandbox';

export interface PatrolStatus {
  loaded: boolean;
  running: boolean;
  finished: boolean;
  item: number;
  items: number;
  progress: number;
  failed?: boolean;
  failure_reason?: string;
  paused?: boolean;
}

export interface PreflightCheck {
  id: string;
  ok: boolean;
  detail: string;
  // ok, but degraded: shown as a warning, never blocks (e.g. landing_check without the object detector)
  warn?: boolean;
}

export interface PreflightData {
  drone: string;
  ready: boolean;
  bvlos_mode: boolean;
  failing: string[];
  checks: PreflightCheck[];
  manifest: { release: string | null; hash: string | null };
  time?: number;
}

// The onboard mission is the patrol points (x loops) plus a final return-home item.
export const patrolTotal = (p: PatrolStatus) => Math.max(1, (p.items || 1) - 1);
export const patrolAt = (p: PatrolStatus) => Math.min((p.item || 0) + 1, patrolTotal(p));
export const patrolText = (p: PatrolStatus) => `${patrolAt(p)}/${patrolTotal(p)}`;

export type Tone = 'ok' | 'busy' | 'warn' | 'bad' | 'off';

// PX4 failsafe flag names → words an operator understands.
const REASONS: Record<string, string> = {
  angular_velocity_invalid: 'angular velocity invalid',
  attitude_invalid: 'attitude invalid',
  geofence_breached: 'left the geofence',
  local_position_invalid: 'no position',
  local_position_invalid_relaxed: 'degraded local position',
  local_velocity_invalid: 'no velocity estimate',
  global_position_invalid: 'no GPS position',
  global_position_invalid_relaxed: 'degraded GPS position',
  position_accuracy_low: 'position inaccurate',
  local_altitude_invalid: 'no altitude',
  home_position_invalid: 'no home position',
  offboard_control_signal_lost: 'lost its command stream',
  manual_control_signal_lost: 'RC link lost',
  battery_warning: 'battery low',
  battery_low_remaining_time: 'battery: not enough flight time left',
  battery_unhealthy: 'battery fault',
  wind_limit_exceeded: 'too windy',
  flight_time_limit_exceeded: 'flight time limit',
  fd_critical_failure: 'critical failure (tilt/crash)',
  fd_esc_arming_failure: 'ESC failure',
  fd_imbalanced_prop: 'imbalanced prop',
  fd_motor_failure: 'motor failure',
  fd_alt_loss: 'uncommanded altitude loss',
  gcs_connection_lost: 'ground station link lost',
  mission_failure: 'mission failed',
  vtol_fixed_wing_system_failure: 'VTOL failure',
  navigator_failure: 'navigation failure',
  parachute_unhealthy: 'parachute fault',
  remote_id_unhealthy: 'Remote ID unhealthy',
  gnss_lost: 'GNSS lost',
  gnss_fault: 'GNSS measurements faulty',
  gnss_hgt_fault: 'GNSS altitude faulty',
  gnss_yaw_fault: 'GNSS heading faulty',
  baro_fault: 'barometer faulty',
  heading_unobservable: 'heading unobservable',
  primary_geofence_breached: 'left the geofence',
};
export const reasonText = (r: string) => REASONS[r] || r.replace(/_/g, ' ');

export const KNOWN_PREFLIGHT_IDS = new Set([
  'software',
  'px4_params',
  'can_arm',
  'failsafe',
  'geofence',
  'gps',
  'battery',
  'airspace',
  'logger',
  'remote_id',
]);

const HARD_PREFLIGHT_IDS = new Set(['battery', 'gps', 'logger', 'can_arm', 'failsafe']);

export function isHardPreflightCheckId(id: string): boolean {
  return HARD_PREFLIGHT_IDS.has(id) || !KNOWN_PREFLIGHT_IDS.has(id);
}

export function formatCanArmFailure(detail: string): string {
  const trimmed = (detail || '').trim();
  if (!trimmed) return 'PX4 refuses arming';
  const cleaned = trimmed
    .replace(/\s*\(can_arm=false\)/gi, '')
    .replace(/\s*\(can_arm missing\)/gi, '');
  return cleaned.replace(/;\s*(failures|warnings):\s*(.+)$/i, (_m, _kind, rawList: string) => {
    const words = rawList
      .split(',')
      .map(s => s.trim())
      .filter(Boolean)
      .map(reasonText)
      .join(', ');
    return words ? `: ${words}` : '';
  });
}

export function formatFailsafeFailure(detail: string, fallbackReasons?: string[]): string {
  const trimmed = (detail || '').trim();
  const m = trimmed.match(/^PX4 failsafe active:\s*(.+)$/i);
  const rawNames = m
    ? m[1].trim()
    : trimmed || (fallbackReasons && fallbackReasons.length ? fallbackReasons.join(', ') : 'PX4 failsafe flag set');
  const names = rawNames
    .split(',')
    .map(s => s.trim())
    .filter(Boolean)
    .map(tok => (/^PX4 failsafe flag set$/i.test(tok) ? tok : reasonText(tok)))
    .join(', ');
  return `PX4 failsafe active: ${names || 'PX4 failsafe flag set'}`;
}

export function plainPreflightReason(c: PreflightCheck | undefined): string {
  if (!c) return 'Preflight checks failing';
  if (c.id === 'can_arm') return formatCanArmFailure(c.detail);
  if (c.id === 'failsafe') return formatFailsafeFailure(c.detail);
  return c.detail || `${c.id.replace(/_/g, ' ')} check failing`;
}

// ---- What PX4 does on a failsafe: the fleet API's sentence from the drone's live parameters ----

export type Px4FailsafeTrigger = 'link_loss' | 'rc_loss' | 'low_battery' | 'geofence' | 'flight_time';

export const PX4_PARAM_NOT_REPORTED = 'PX4 parameter not reported';

/** The fleet API's entry for one trigger; "not reported" when the API or the drone does not give it. */
export function px4Failsafe(d: FleetDrone | undefined, trigger: Px4FailsafeTrigger): Px4Failsafe {
  const hit = (d?.px4_failsafes || []).find(f => f.trigger === trigger);
  if (hit && hit.known && hit.text) return hit;
  return {
    trigger,
    known: false,
    action: hit?.action ?? null,
    text: hit?.text || PX4_PARAM_NOT_REPORTED,
    params: hit?.params || {},
  };
}

// ---- Battery: severity only from PX4's own warning, never from the percentage alone ----

// UNHEALTHY: drone_core's name for PX4's battery fault (battery_status faults or STATE_UNHEALTHY,
// failsafe_flags.battery_unhealthy), which PX4 treats as a failed battery.
const BATTERY_CRIT_WARNINGS = new Set(['CRITICAL', 'EMERGENCY', 'FAILED', 'UNHEALTHY']);

/** crit: PX4 warning CRITICAL / EMERGENCY / FAILED / UNHEALTHY or not enough flight time left; warn: PX4 warning LOW. */
export function batteryLevel(d: FleetDrone | undefined): 'crit' | 'warn' | 'ok' {
  const w = (d?.battery.warning || '').toUpperCase();
  if (d?.battery.low_remaining_time || BATTERY_CRIT_WARNINGS.has(w)) return 'crit';
  if (w === 'LOW') return 'warn';
  return 'ok';
}

/** Why PX4 says the battery is low, in words. */
export function batteryWhy(d: FleetDrone): string {
  const w = (d.battery.warning || '').toUpperCase();
  if (w && w !== 'NONE') return `PX4 battery warning ${w}`;
  if (d.battery.low_remaining_time) return 'PX4: not enough flight time left';
  return 'PX4 battery OK';
}

/** "PX4 low 15% / critical 7% / emergency 5%" from the live BAT_* parameters. */
export function batteryThresholdsText(d: FleetDrone | undefined): string {
  const t = d?.battery.thresholds;
  const pct = (v: number | null | undefined) => (v == null ? 'not reported' : `${Math.round(v * 100)}%`);
  if (!t || (t.low == null && t.crit == null && t.emergency == null)) return 'PX4 battery thresholds not reported';
  return `PX4 low ${pct(t.low)} / critical ${pct(t.crit)} / emergency ${pct(t.emergency)}`;
}

// ---- Limits: PX4's live parameters first, the release pins when the drone does not report them ----

/** Altitude bound DroneOS applies when neither PX4 nor a site fence sets a ceiling. */
export const DRONEOS_MAX_ALT_M = 120;

const liveOrPinned = (live: number | null | undefined, pinned: number | null | undefined): number | null => {
  if (live != null) return live > 0 ? live : null;   // 0 or less: PX4's limit is off
  return pinned != null && pinned > 0 ? pinned : null;
};

/** PX4 fence radius around Home (GF_MAX_HOR_DIST); null when PX4 has no horizontal limit. */
export function fenceRadiusOf(d: FleetDrone | undefined, pinnedM: number | null | undefined): number | null {
  return liveOrPinned(d?.limits?.gf_max_hor_dist, pinnedM);
}

/** PX4 ceiling above Home (GF_MAX_VER_DIST); null when PX4 has no vertical limit. */
export function ceilingOf(d: FleetDrone | undefined, pinnedM: number | null | undefined): number | null {
  return liveOrPinned(d?.limits?.gf_max_ver_dist, pinnedM);
}

/** Highest mission cruise speed: PX4's MPC_XY_CRUISE and the release's speed cap, whichever is known and lower. */
export function cruiseCapOf(d: FleetDrone | undefined, maxSpeedMps: number | null | undefined): number | null {
  const caps = [d?.limits?.mpc_xy_cruise, maxSpeedMps].filter((v): v is number => v != null && v > 0);
  return caps.length ? Math.min(...caps) : null;
}

export const COMPASS = ['N', 'NE', 'E', 'SE', 'S', 'SW', 'W', 'NW'];
export const compass = (deg: number) => COMPASS[Math.round((((deg % 360) + 360) % 360) / 45) % 8];
export const fmt = (v: number | null | undefined, d = 0) => (v == null || isNaN(v) ? '—' : v.toFixed(d));
/** Height above PX4 Home as text, or "—" while Home (and so the height) is unknown. */
export const aboveHome = (v: number | null | undefined) => (v == null || isNaN(v) ? '—' : `${v.toFixed(0)} m above Home`);

export function motion(d?: FleetDrone) {
  const vn = d?.velocity.north || 0;
  const ve = d?.velocity.east || 0;
  const vd = d?.velocity.down || 0;
  const speed = Math.hypot(vn, ve);
  const course = speed > 0.5 ? (Math.atan2(ve, vn) * 180) / Math.PI : null;
  return { speed, course, climb: -vd };
}

export function formatMode(mode: string | null | undefined): string {
  if (!mode) return '—';
  return mode
    .replace(/^AUTO_/, '')
    .replace(/^POSCTL$/, 'POS HOLD')
    .replace(/^ALTCTL$/, 'ALT HOLD')
    .replace(/_/g, ' ');
}

const LANDED_ARMED = 'Landed, waiting for PX4 to disarm';

/** PX4 disarmed while its land detector said "in air" (drone_core latches it until the next arm). */
export function disarmedInAirText(d: FleetDrone): string {
  return `Disarmed in air${d.last_disarm_reason ? ` (${d.last_disarm_reason})` : ''}`;
}

export function statusOf(d: FleetDrone | undefined, patrol?: PatrolStatus | null): { label: string; tone: Tone } {
  if (!d || !d.online) return { label: 'Offline', tone: 'off' };
  const mode = (d.mode || '').toUpperCase();
  if (mode.includes('TERMINAT')) {
    return { label: 'Emergency stop (terminated)', tone: 'bad' };
  }
  if (d.disarmed_in_air) return { label: disarmedInAirText(d), tone: 'bad' };
  if (d.failsafe) {
    const why = (d.failsafe_reasons || []).map(reasonText)[0];
    return { label: why ? `Failsafe: ${why}` : 'Failsafe', tone: 'bad' };
  }
  if (!d.armed) return { label: 'Landed', tone: 'ok' };
  if (d.landed_state === 'LANDED') return { label: LANDED_ARMED, tone: 'warn' };
  if (d.landed_state === 'UNKNOWN') return { label: 'Landed state unknown', tone: 'warn' };
  if (mode.includes('RTL') || mode.includes('RETURN')) return { label: 'Returning home', tone: 'warn' };
  if (mode.includes('LAND')) return { label: 'Landing', tone: 'warn' };
  if (mode.includes('TAKEOFF') || d.landed_state === 'ON_GROUND') return { label: 'Taking off', tone: 'busy' };
  if (mode.includes('ORBIT')) return { label: 'Orbiting', tone: 'busy' };
  if (patrol?.running) return { label: `Patrol ${patrolText(patrol)}`, tone: 'busy' };
  if (patrol?.paused) return { label: `Patrol paused ${patrolText(patrol)}`, tone: 'warn' };
  if (mode.includes('LOITER') || mode.includes('HOLD')) return { label: 'Holding', tone: 'busy' };
  return { label: 'Flying', tone: 'busy' };
}

// ---- ST1 Stale Rule: >= 3 s without telemetry update turns grey "STALE Ns" ----

export const STALE_TELEMETRY_MS = 3000;
export const VIDEO_LOST_MS = 2000;

export type FreshnessLevel = 'fresh' | 'stale' | 'offline';

export interface DroneFreshness {
  level: FreshnessLevel;
  isStale: boolean;
  ageSec: number | null;
  staleText: string;   // e.g. "— STALE 4 s"
  label: string;       // e.g. "STALE 4 s" or "OK"
  tone: Tone;
  state: SemanticState;
}

function stampOf(d: FleetDrone): string | null {
  const st = d.raw?.header?.stamp;
  if (st && (st.sec != null || st.nanosec != null)) {
    return `${st.sec ?? 0}:${st.nanosec ?? 0}`;
  }
  return null;
}

export function computeFreshness(
  d: FleetDrone | undefined,
  lastSeenMs: number | undefined,
  nowMs: number,
  socketOpen = true
): DroneFreshness {
  if (lastSeenMs == null) {
    if (!d) {
      return {
        level: 'offline',
        isStale: true,
        ageSec: null,
        staleText: '— STALE',
        label: 'OFFLINE',
        tone: 'off',
        state: 'stale',
      };
    }
    if (!socketOpen) {
      return {
        level: 'stale',
        isStale: true,
        ageSec: null,
        staleText: '— STALE',
        label: 'STALE',
        tone: 'off',
        state: 'stale',
      };
    }
    if (!d.online) {
      return {
        level: 'offline',
        isStale: true,
        ageSec: null,
        staleText: '— OFFLINE',
        label: 'OFFLINE',
        tone: 'off',
        state: 'stale',
      };
    }
    return {
      level: 'fresh',
      isStale: false,
      ageSec: 0,
      staleText: '',
      label: 'OK',
      tone: 'ok',
      state: 'ok',
    };
  }

  const ageMs = Math.max(0, nowMs - lastSeenMs);
  const ageSec = ageMs / 1000;
  // Hysteresis: once seen online, only mark stale/offline after a sustained >= 3 s gap.
  if (ageMs >= STALE_TELEMETRY_MS) {
    const secs = Math.max(3, Math.floor(ageSec));
    const offline = Boolean(socketOpen && (!d || !d.online));
    return {
      level: offline ? 'offline' : 'stale',
      isStale: true,
      ageSec,
      staleText: `— STALE ${secs} s`,
      label: `STALE ${secs} s`,
      tone: 'off',
      state: 'stale',
    };
  }
  return {
    level: 'fresh',
    isStale: false,
    ageSec,
    staleText: '',
    label: 'OK',
    tone: 'ok',
    state: 'ok',
  };
}

/**
 * Tracks per-drone telemetry freshness using each drone's ROS header stamp (or message arrival).
 * Enforces the 3-second STALE rule (ST1) with hysteresis against single-frame gaps,
 * and clears staleness immediately as soon as fresh frames arrive.
 */
export function useDroneFreshness(fleet: FleetSnapshot): Record<string, DroneFreshness> {
  const lastStampRef = useRef<Record<string, string>>({});
  const lastSeenRef = useRef<Record<string, number>>({});
  const lastFleetRef = useRef<FleetSnapshot | null>(null);
  const [tick, setTick] = useState(() => Date.now());

  const now = Date.now();
  if (lastFleetRef.current !== fleet) {
    lastFleetRef.current = fleet;
    if (fleet.socket) {
      fleet.names.forEach(name => {
        const d = fleet.drones[name];
        if (!d || !d.online) return;
        const st = stampOf(d);
        if (st != null) {
          if (lastStampRef.current[name] !== st) {
            lastStampRef.current[name] = st;
            lastSeenRef.current[name] = now;
          }
        } else {
          lastSeenRef.current[name] = now;
        }
      });
    }
  }

  useEffect(() => {
    const timer = setInterval(() => setTick(Date.now()), 500);
    return () => clearInterval(timer);
  }, []);

  const effectiveNow = Math.max(now, tick);
  const out: Record<string, DroneFreshness> = {};
  fleet.names.forEach(name => {
    out[name] = computeFreshness(fleet.drones[name], lastSeenRef.current[name], effectiveNow, fleet.socket);
  });
  return out;
}

export function isHardPreflightFail(pf: PreflightData | null | undefined): boolean {
  if (!pf) return false;
  const failingIds = new Set<string>([
    ...(pf.failing || []),
    ...(pf.checks || []).filter(c => !c.ok).map(c => c.id),
  ]);
  if (pf.bvlos_mode) {
    return !pf.ready || failingIds.size > 0;
  }
  if (!pf.ready && failingIds.size === 0) {
    return true;
  }
  for (const id of failingIds) {
    if (isHardPreflightCheckId(id)) return true;
  }
  return false;
}

// ---- Fleet Card Readiness & Fixed Name Order (F1, F2, F3) ----

export type ReadinessKind = 'blocked' | 'degraded' | 'flying' | 'ready' | 'offline';

export interface DroneReadiness {
  kind: ReadinessKind;
  sortRank: number;         // 0 = blocked/crit, 1 = degraded/warn, 2 = flying, 3 = ready, 4 = offline
  badgeState: SemanticState;
  badgeText: string;        // e.g. "BLOCKED · PREFLIGHT", "FLYING · INSPECT", "READY", "OFFLINE"
  railWord: string;         // e.g. "BLK", "FLY", "RDY", "OFF", "WRN"
  borderColor: string;
  summary: string;
}

export function evaluateDroneReadiness(
  d: FleetDrone | undefined,
  fr: DroneFreshness | undefined,
  patrol: PatrolStatus | null | undefined,
  job: Job | null | undefined,
  pf: PreflightData | null | undefined
): DroneReadiness {
  if (!d || !d.online) {
    const seen = fr?.ageSec != null ? `Last seen ${Math.round(fr.ageSec)} s ago` : 'No telemetry link';
    return {
      kind: 'offline',
      sortRank: 4,
      badgeState: 'stale',
      badgeText: 'OFFLINE',
      railWord: 'OFF',
      borderColor: 'var(--status-offline)',
      summary: seen,
    };
  }

  // drone_core runs but gets nothing from PX4: everything PX4-derived is unknown, never shown as current
  if (d.stale) {
    return {
      kind: 'blocked',
      sortRank: 0,
      badgeState: 'crit',
      badgeText: 'CRIT · NO PX4 DATA',
      railWord: 'CRT',
      borderColor: 'var(--status-danger-solid)',
      summary: d.stale_reason || 'PX4 data stale',
    };
  }

  // Critical / Blocked conditions
  if ((d.mode || '').toUpperCase().includes('TERMINAT')) {
    return {
      kind: 'blocked',
      sortRank: 0,
      badgeState: 'crit',
      badgeText: 'CRIT · TERMINATED',
      railWord: 'CRT',
      borderColor: 'var(--status-danger-solid)',
      summary: 'Motors cut by emergency stop',
    };
  }
  if (d.failsafe || (d.failsafe_reasons && d.failsafe_reasons.length > 0)) {
    const why = (d.failsafe_reasons || []).map(reasonText)[0] || 'active';
    return {
      kind: 'blocked',
      sortRank: 0,
      badgeState: 'crit',
      badgeText: 'CRIT · FAILSAFE',
      railWord: 'CRT',
      borderColor: 'var(--status-danger-solid)',
      summary: `PX4 failsafe: ${why}`,
    };
  }
  const pfFailsafe = pf?.checks?.find(
    c => c.id === 'failsafe' && (!c.ok || (pf.failing || []).includes('failsafe'))
  );
  if (d.armed && (pfFailsafe || (pf?.failing || []).includes('failsafe'))) {
    return {
      kind: 'blocked',
      sortRank: 0,
      badgeState: 'crit',
      badgeText: 'CRIT · FAILSAFE',
      railWord: 'CRT',
      borderColor: 'var(--status-danger-solid)',
      summary: formatFailsafeFailure(pfFailsafe?.detail || '', d.failsafe_reasons),
    };
  }

  if (d.disarmed_in_air) {
    return {
      kind: 'blocked',
      sortRank: 0,
      badgeState: 'crit',
      badgeText: 'CRIT · DISARMED IN AIR',
      railWord: 'CRT',
      borderColor: 'var(--status-danger-solid)',
      summary: d.position.altitude != null ? `${disarmedInAirText(d)} · ${aboveHome(d.position.altitude)}` : disarmedInAirText(d),
    };
  }

  const battery = batteryLevel(d);
  if (battery === 'crit') {
    return {
      kind: 'blocked',
      sortRank: 0,
      badgeState: 'crit',
      badgeText: 'CRIT · BATTERY',
      railWord: 'CRT',
      borderColor: 'var(--status-danger-solid)',
      summary: `Battery critical: ${batteryWhy(d)} (${fmt(d.battery.percent, 0)}%)`,
    };
  }

  // On-ground preflight or arming blockers
  if (!d.armed) {
    if (isHardPreflightFail(pf)) {
      const failingSet = new Set<string>([
        ...(pf!.failing || []),
        ...(pf!.checks || []).filter(c => !c.ok).map(c => c.id),
      ]);
      const firstFail =
        pf!.checks.find(c => failingSet.has(c.id) && (pf!.bvlos_mode || isHardPreflightCheckId(c.id))) ||
        pf!.checks.find(c => failingSet.has(c.id)) ||
        (pf!.failing?.[0] ? { id: pf!.failing[0], ok: false, detail: '' } : undefined);
      return {
        kind: 'blocked',
        sortRank: 0,
        badgeState: 'crit',
        badgeText: 'BLOCKED · PREFLIGHT',
        railWord: 'BLK',
        borderColor: 'var(--status-danger-solid)',
        summary: plainPreflightReason(firstFail),
      };
    }
    // can_arm=false from PX4 always shows immediately, with PX4's reason when it gives one.
    if (d.health.can_arm === false) {
      const why =
        (d.failsafe_reasons || []).map(reasonText)[0] ||
        (d.health.failures[0] ? reasonText(d.health.failures[0]) : '') ||
        (d.health.warnings[0] ? reasonText(d.health.warnings[0]) : '') ||
        (d.position_health?.warnings || [])[0] ||
        'PX4 pre-arm check failing';
      return {
        kind: 'blocked',
        sortRank: 0,
        badgeState: 'crit',
        badgeText: 'BLOCKED · ARM CHECK',
        railWord: 'BLK',
        borderColor: 'var(--status-danger-solid)',
        summary: `Cannot launch: ${why}`,
      };
    }
  }

  // Degraded / Warning conditions
  if (fr?.isStale) {
    return {
      kind: 'degraded',
      sortRank: 1,
      badgeState: 'warn',
      badgeText: 'DEGRADED · STALE',
      railWord: 'STL',
      borderColor: 'var(--status-warn-solid)',
      summary: `Telemetry stale (${fr.label})`,
    };
  }

  if (!d.gps.valid || (d.gps.satellites != null && d.gps.satellites < 6)) {
    return {
      kind: 'degraded',
      sortRank: 1,
      badgeState: 'warn',
      badgeText: 'DEGRADED · GPS',
      railWord: 'WRN',
      borderColor: 'var(--status-warn-solid)',
      summary: !d.gps.valid ? 'No valid GPS fix' : `Low GPS satellite count (${d.gps.satellites} sats)`,
    };
  }

  if (battery === 'warn') {
    return {
      kind: 'degraded',
      sortRank: 1,
      badgeState: 'warn',
      badgeText: 'WARN · BATTERY',
      railWord: 'WRN',
      borderColor: 'var(--status-warn-solid)',
      summary: `Battery low: ${batteryWhy(d)} (${fmt(d.battery.percent, 0)}%)`,
    };
  }

  if (d.armed && d.landed_state === 'UNKNOWN') {
    return {
      kind: 'degraded',
      sortRank: 1,
      badgeState: 'warn',
      badgeText: 'WARN · LANDED STATE',
      railWord: 'WRN',
      borderColor: 'var(--status-warn-solid)',
      summary: 'Landed state unknown: PX4 land detector not reporting',
    };
  }

  // Flying / Airborne / Active Job
  if (d.armed || job) {
    const modeUpper = (d.mode || '').toUpperCase();
    const jobLabel = job ? job.plugin.toUpperCase() : patrol?.running ? 'PATROL' : formatMode(d.mode);
    const isRtlOrLand = modeUpper.includes('RTL') || modeUpper.includes('RETURN') || modeUpper.includes('LAND');
    let summary = `${formatMode(d.mode)} · ${aboveHome(d.position.altitude)}`;
    if (d.armed && d.landed_state === 'LANDED') summary = LANDED_ARMED;
    else if (job?.text) summary = job.text;
    else if (patrol?.running) summary = `Patrol point ${patrolAt(patrol)} of ${patrolTotal(patrol)}`;
    else if (patrol?.paused) summary = `Patrol paused at point ${patrolAt(patrol)} of ${patrolTotal(patrol)}`;
    return {
      kind: 'flying',
      sortRank: 2,
      badgeState: isRtlOrLand ? 'warn' : 'info',
      badgeText: isRtlOrLand ? formatMode(d.mode) : `FLYING · ${jobLabel}`,
      railWord: 'FLY',
      borderColor: isRtlOrLand ? 'var(--status-warn-solid)' : 'var(--accent)',
      summary,
    };
  }

  // Ready on the ground
  return {
    kind: 'ready',
    sortRank: 3,
    badgeState: 'ok',
    badgeText: 'READY',
    railWord: 'RDY',
    borderColor: 'var(--status-ok-solid)',
    summary: 'Landed, ready to fly',
  };
}

/** Per-drone readiness straight from the latest telemetry. No hold-off: every PX4 state shows as it arrives. */
export function useReadiness(
  fleet: FleetSnapshot,
  freshness: Record<string, DroneFreshness>,
  patrols: Record<string, PatrolStatus>,
  jobs: Record<string, Job>,
  preflightByDrone: Record<string, PreflightData>
): Record<string, DroneReadiness> {
  const out: Record<string, DroneReadiness> = {};
  fleet.names.forEach(name => {
    out[name] = evaluateDroneReadiness(fleet.drones[name], freshness[name], patrols[name], jobs[name], preflightByDrone[name]);
  });
  return out;
}

export function sortDroneNames(
  names: string[],
  _readinessMap?: Record<string, DroneReadiness>
): string[] {
  return [...names].sort((a, b) => a.localeCompare(b, undefined, { numeric: true }));
}

export interface ControlBadgeDescriptor {
  state: SemanticState;
  text: string;
  isMine: boolean;
  isPlugin: boolean;
}

export function getControlBadge(
  controller: string | null | undefined,
  me: string,
  plugins: PluginInfo[]
): ControlBadgeDescriptor {
  if (!controller) {
    return { state: 'stale', text: 'NO PILOT', isMine: false, isPlugin: false };
  }
  if (controller === me) {
    return { state: 'info', text: `CONTROL: ${controller.toUpperCase()} (YOU)`, isMine: true, isPlugin: false };
  }
  const matchedPlugin = plugins.find(p => p.operator === controller || p.id === controller);
  if (matchedPlugin) {
    return {
      state: 'ai',
      text: `PLUGIN: ${(matchedPlugin.name || controller).toUpperCase()}`,
      isMine: false,
      isPlugin: true,
    };
  }
  return {
    state: 'info',
    text: `CONTROL: ${controller.toUpperCase()}`,
    isMine: false,
    isPlugin: false,
  };
}
