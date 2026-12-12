// Unified Alerts Engine + AlertCard (AL1) + AlertDrawer (S2).
// Wires real ADS-B traffic alerts + client-side derived alerts (telemetry/link stale,
// GPS degraded, battery low/reserve, geofence breach/sync, video lost, Remote ID, rejected commands).
import React, { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { command, FleetSnapshot, LandingCheck, landingCheck } from '../api/fleet';
import { Button, EmptyState, Glass, Icons, Section, SemanticState, StatusBadge } from '../components/ui';
import {
  batteryLevel,
  batteryThresholdsText,
  batteryWhy,
  DroneFreshness,
  DroneReadiness,
  fmt,
  PreflightData,
  px4Failsafe,
  reasonText,
} from './status';
import { TrafficSnap, LogEvent } from './traffic';
import { FenceInfo } from './GeofenceAdmin';
import { insidePolygon } from './geo';
import { VideoStatus } from './CameraView';
import { LogEntry } from './ActivityLog';

export interface AlertItem {
  id: string;
  severity: 'crit' | 'warn';
  drone: string;
  timeIso: string;
  createdAtMs: number;
  headline: string;
  cause: string;
  /** What the drone will do if nobody acts ("—" when the API does not provide it). */
  whatNext: string;
  rawDetails?: string;
  actions: Array<'return_home' | 'hold' | 'descend_floor' | 'lz_land_now' | 'lz_divert' | 'lz_cancel_check'>;
  /** Pads the pilot can divert the onboard landing check to (lz_divert). */
  divertPads?: Array<{ id: string; name: string }>;
}

export interface AlertAck {
  by: string;
  atIso: string;
}

function chime(severity: 'crit' | 'warn') {
  try {
    const Ctx = (window as any).AudioContext || (window as any).webkitAudioContext;
    if (!Ctx) return;
    const ctx = new Ctx();
    const beeps = severity === 'crit' ? [0, 0.25, 0.5] : [0];
    beeps.forEach(t0 => {
      const o = ctx.createOscillator();
      const g = ctx.createGain();
      o.frequency.value = severity === 'crit' ? 1040 : 760;
      o.type = 'square';
      g.gain.setValueAtTime(0.11, ctx.currentTime + t0);
      g.gain.exponentialRampToValueAtTime(0.001, ctx.currentTime + t0 + 0.2);
      o.connect(g).connect(ctx.destination);
      o.start(ctx.currentTime + t0);
      o.stop(ctx.currentTime + t0 + 0.22);
    });
  } catch {
    /* ignore audio restrictions */
  }
}

// Entries the Fleet API / PX4 / onboard drone_core / traffic monitor log on their own are events, not refused pilot commands.
function isSystemOperator(op?: string): boolean {
  return op === 'px4' || op === 'fleet-api' || op === 'traffic' || op === 'drone_core' || op === 'onboard' ||
    op === 'landing-check';
}

const LZ_STATE_TEXT: Record<string, string> = {
  STANDOFF: 'flying to the look point',
  LOOK: 'looking for people and vehicles',
  RETURN: 'returning over the spot to land',
  DIVERT: 'diverting',
  HOLDING: 'holding: no clear landing spot',
  LANDING: 'landing',
};

/** Headline of the running onboard landing check, e.g. "Landing check · Home: looking for people and vehicles". */
export function landingCheckHeadline(lz: LandingCheck): string {
  const what = LZ_STATE_TEXT[lz.state] || lz.state.toLowerCase();
  return `Landing check${lz.pad_name ? ` · ${lz.pad_name}` : ''}: ${what}`;
}

/** What the drone does by itself next (it never needs the ground link for it). */
export function landingCheckNext(lz: LandingCheck): string {
  switch (lz.state) {
    case 'HOLDING':
      return 'keeps holding above the spot until the pilot acts or a PX4 battery failsafe ends it';
    case 'DIVERT':
      return 'checks the next spot from its look point, then lands there if clear';
    case 'LANDING':
      return 'lands';
    default:
      return 'lands if the spot is clear, diverts to the next clear spot if not';
  }
}

type SystemAlert = { severity: 'crit' | 'warn'; headline: string; whatNext?: string; actions?: AlertItem['actions'] };

/** Alert for a failed (ok=false) system log entry; null = already shown by another alert source. */
export function systemEventAlert(entry: LogEntry): SystemAlert | null {
  const a = entry.args || {};
  switch (entry.command) {
    case 'gps_alert':
      return {
        severity: 'crit',
        headline: 'GPS degraded in flight',
        whatNext: 'PX4 falls back to its GPS-loss failsafe if the position estimate is lost.',
        actions: ['return_home', 'hold'],
      };
    case 'onboard_check_lost':
      // PX4 dropped the onboard DAA arming check / PATROL / LZ_CHECK; the drone registers them again once disarmed
      return {
        severity: 'crit',
        headline: 'Onboard safety check dropped by PX4',
        whatNext: entry.message?.trim() || undefined,
        actions: ['return_home', 'hold'],
      };
    case 'traffic_alert':
      return null; // live conflict from GET /traffic already raises the alert
    case 'traffic_avoidance_triggered': {
      if (!entry.ok) return null; // paired traffic_avoidance_failed entry raises the alert
      const act = typeof a.action === 'string' && a.action ? ` · ${a.action}` : '';
      return {
        severity: 'crit',
        headline: `Autonomous traffic avoidance triggered${act}`,
        actions: ['hold', 'return_home'],
      };
    }
    case 'traffic_avoidance_escalating':
      return {
        severity: 'warn',
        headline: `Traffic avoidance escalating${a.action ? ` (${a.action} refused)` : ''}`,
        whatNext: entry.message?.trim() || undefined,
        actions: ['hold', 'return_home'],
      };
    case 'traffic_avoidance_alert':
      return {
        severity: 'crit',
        headline: 'Traffic surveillance degraded',
        whatNext: entry.message?.trim() || undefined,
        actions: ['return_home', 'hold'],
      };
    case 'traffic_avoidance_failed':
      return {
        severity: 'crit',
        headline: 'Traffic avoidance failed: pilot action required',
        whatNext: entry.message?.trim() || undefined,
        actions: ['return_home', 'hold'],
      };
    case 'landing_zone_occupied': {
      const fromAction = typeof a.action === 'string' && a.action.trim() ? a.action.trim() : '';
      const fromMessage =
        !fromAction && entry.message?.includes(';')
          ? entry.message.split(';').slice(1).join(';').trim()
          : entry.message?.trim() || '';
      return {
        severity: 'crit',
        headline: 'Landing spot occupied',
        whatNext: fromAction || fromMessage || undefined,
        actions: ['hold', 'return_home'],
      };
    }
    case 'landing_zone_check':
      if (a.landing_zone === 'not_checked' && entry.operator === 'landing-check') {
        // the onboard check could not look (no detector output, pad never in view, no look point): it lands anyway
        return { severity: 'warn', headline: 'Landing without a landing-spot check', whatNext: 'lands anyway' };
      }
      if (a.landing_zone === 'not_checked') {
        const reasons = Array.isArray(a.reasons)
          ? a.reasons.filter(Boolean).map((r: unknown) => reasonText(String(r)))
          : typeof a.reasons === 'string' && a.reasons.trim()
          ? [reasonText(a.reasons.trim())]
          : [];
        return {
          severity: 'warn',
          headline: reasons.length
            ? `Landing zone not checked: PX4 failsafe landing (${reasons.join(', ')})`
            : 'Landing zone not checked: PX4 failsafe landing',
        };
      }
      return { severity: 'warn', headline: `${entry.command.replace(/_/g, ' ')} (${entry.operator})` };
    case 'land':
      if (a.landing_zone === 'not_checked') {
        if (a.reason === 'no_vantage_point') {
          return {
            severity: 'warn',
            headline: 'Landing without a landing-zone check: no safe vantage point inside the fence',
          };
        }
        return { severity: 'warn', headline: 'Landing without a landing-zone check (no camera detections)' };
      }
      return { severity: 'crit', headline: 'Automatic landing failed' };
    case 'return_home':
      return { severity: 'crit', headline: 'Could not send the drone home', actions: ['return_home', 'hold'] };
    case 'mode_completed':
      return { severity: 'warn', headline: `PX4 ${a.mode ? String(a.mode) + ' ' : ''}did not complete` };
    case 'plugin_lost':
      return { severity: 'warn', headline: `${a.plugin || 'Plugin'} plugin not answering` };
    case 'job_end':
      return { severity: 'warn', headline: `${a.plugin || 'Plugin'} job failed` };
    default:
      return { severity: 'warn', headline: `${entry.command.replace(/_/g, ' ')} (${entry.operator})` };
  }
}

export interface UseAlertsInput {
  fleet: FleetSnapshot;
  freshness: Record<string, DroneFreshness>;
  readinessMap?: Record<string, DroneReadiness>;
  trafficSnap: TrafficSnap | null;
  trafficEvents: LogEvent[];
  fenceInfo: FenceInfo | null;
  preflightByDrone: Record<string, PreflightData>;
  videoByDrone: Record<string, VideoStatus>;
  log: LogEntry[];
  operator: string;
}

export function useAlerts({
  fleet,
  freshness,
  readinessMap,
  trafficSnap,
  trafficEvents,
  fenceInfo,
  preflightByDrone,
  videoByDrone,
  log,
  operator,
}: UseAlertsInput) {
  const [acks, setAcks] = useState<Record<string, AlertAck>>({});
  const firstSeenRef = useRef<Record<string, { ms: number; iso: string }>>({});
  const heardRef = useRef<Record<string, boolean>>({});

  const stampFor = (id: string, fallbackIso?: string) => {
    if (!firstSeenRef.current[id]) {
      const ms = fallbackIso ? (Date.parse(fallbackIso) || Date.now()) : Date.now();
      firstSeenRef.current[id] = { ms, iso: fallbackIso || new Date(ms).toISOString() };
    }
    return firstSeenRef.current[id];
  };

  const allAlerts = useMemo<AlertItem[]>(() => {
    const out: AlertItem[] = [];
    const now = Date.now();

    // 1. ADS-B Traffic conflicts (GET /api/v1/traffic)
    Object.entries(trafficSnap?.conflicts || {}).forEach(([drone, cs]) => {
      cs.forEach(c => {
        if (c.tier === 'caution' || c.tier === 'warning') {
          const id = `traffic:${drone}:${c.icao}:${c.tier}`;
          const st = stampFor(id);
          const sev: 'crit' | 'warn' = c.tier === 'warning' ? 'crit' : 'warn';
          const datumLabel = c.alt_datum === 'pressure' ? 'pressure' : c.alt_datum === 'hae' ? 'HAE' : 'datum unknown';
          const relAltPart =
            c.rel_alt_m != null && Number.isFinite(c.rel_alt_m) && c.alt_datum && c.alt_datum !== 'unknown'
              ? `${c.rel_alt_m >= 0 ? '+' : ''}${Math.round(c.rel_alt_m)} m rel alt (${datumLabel})`
              : c.rel_alt_m != null && Number.isFinite(c.rel_alt_m) && !c.alt_datum
              ? `${c.rel_alt_m >= 0 ? '+' : ''}${Math.round(c.rel_alt_m)} m rel alt`
              : 'co-altitude (datum unknown)';
          const lowc = c.time_to_loss_of_wc_s ?? c.ttc_s;
          const lowcPart =
            lowc != null && Number.isFinite(lowc) ? ` · ${Math.round(lowc)} s to well-clear loss` : '';
          const cpaPart =
            c.t_cpa_s != null && Number.isFinite(c.t_cpa_s) && c.t_cpa_s > 0
              ? ` · ${Math.round(c.t_cpa_s)} s to CPA`
              : '';
          out.push({
            id,
            severity: sev,
            drone,
            timeIso: st.iso,
            createdAtMs: st.ms,
            headline: `${c.tier === 'warning' ? 'Traffic warning' : 'Traffic advisory'} · ${c.callsign || c.icao}`,
            cause: `${Math.round(c.range_m)} m away · ${relAltPart}${lowcPart}${cpaPart}`,
            whatNext: '—',
            rawDetails: JSON.stringify(c, null, 2),
            actions: ['hold', 'descend_floor', 'return_home'],
          });
        }
      });
    });

    const seenSystemIds = new Set<string>();

    // 2. Successful autonomous traffic avoidance & landing-zone guard events
    trafficEvents.forEach(e => {
      const t = Date.parse(e.time);
      if (!e.drone || !isFinite(t) || now - t > 120000) return;
      const rawOk = (e as Partial<LogEntry>).ok;
      if (e.command === 'landing_zone_occupied') {
        const asEntry: LogEntry = {
          time: e.time,
          operator: (e as Partial<LogEntry>).operator || 'fleet-api',
          drone: e.drone,
          command: e.command,
          args: e.args,
          ok: rawOk ?? false,
          message: e.message,
        };
        const sys = systemEventAlert(asEntry);
        if (!sys) return;
        const id = `sys:${e.time}:${e.drone || 'sys'}:${e.command}`;
        seenSystemIds.add(id);
        const st = stampFor(id, e.time);
        out.push({
          id,
          severity: sys.severity,
          drone: e.drone,
          timeIso: st.iso,
          createdAtMs: st.ms,
          headline: sys.headline,
          cause: e.message || sys.whatNext || e.command.replace(/_/g, ' '),
          whatNext: sys.whatNext || '—',
          rawDetails: JSON.stringify(e, null, 2),
          actions: sys.actions || [],
        });
        return;
      }
      if (
        e.command === 'traffic_avoidance_triggered' &&
        rawOk !== false &&
        e.args?.result !== 'failed' &&
        e.args?.result !== 'rejected' &&
        e.args?.result !== 'no_ack' &&
        e.args?.result !== 'not_sent' &&
        e.args?.action !== 'NONE'
      ) {
        const id = `event:${e.drone}:${e.command}:${e.time}`;
        const st = stampFor(id, e.time);
        const actName = typeof e.args?.action === 'string' && e.args.action ? ` · ${e.args.action}` : '';
        const datumRaw = typeof e.args?.alt_datum === 'string' ? e.args.alt_datum : '';
        const datumPart =
          datumRaw && datumRaw !== 'unknown' ? ` · ${datumRaw === 'hae' ? 'HAE' : datumRaw}` : '';
        out.push({
          id,
          severity: 'crit',
          drone: e.drone,
          timeIso: st.iso,
          createdAtMs: st.ms,
          headline: `Autonomous traffic avoidance triggered${actName}${datumPart}`,
          cause: e.message || e.command,
          whatNext: '—',
          rawDetails: JSON.stringify(e, null, 2),
          actions: ['hold', 'return_home'],
        });
      }
    });

    // 3. Per-drone telemetry / battery / GPS / geofence / video / Remote ID alerts
    fleet.names.forEach(name => {
      const d = fleet.drones[name];
      if (!d) return;
      const fr = freshness[name];

      const lz = d.landing_check;
      if (lz?.active) {
        const id = `lz:${name}`;
        const st = stampFor(id);
        out.push({
          id,
          severity: lz.alert ? 'crit' : 'warn',
          drone: name,
          timeIso: st.iso,
          createdAtMs: st.ms,
          headline: landingCheckHeadline(lz),
          cause: lz.message || 'Onboard landing-spot check running',
          whatNext: landingCheckNext(lz),
          rawDetails: JSON.stringify(lz, null, 2),
          actions: ['lz_land_now', 'lz_divert', 'lz_cancel_check'],
          divertPads: (lz.pads || []).filter(p => p.id !== lz.pad_id),
        });
      }

      if (d.failsafe && (d.failsafe_reasons || []).includes('gcs_connection_lost')) {
        const id = `link-fs:${name}`;
        const st = stampFor(id);
        out.push({
          id,
          severity: 'crit',
          drone: name,
          timeIso: st.iso,
          createdAtMs: st.ms,
          headline: 'Ground control link lost (PX4 failsafe)',
          cause: 'PX4 asserted gcs_connection_lost failsafe.',
          whatNext: px4Failsafe(d, 'link_loss').text,
          rawDetails: JSON.stringify({ failsafe_reasons: d.failsafe_reasons }, null, 2),
          actions: ['return_home', 'hold'],
        });
      } else if (fr?.isStale) {
        const id = `stale:${name}`;
        const st = stampFor(id);
        out.push({
          id,
          severity: d.armed ? 'crit' : 'warn',
          drone: name,
          timeIso: st.iso,
          createdAtMs: st.ms,
          headline: !d.online ? 'Drone telemetry offline' : 'Telemetry stopped updating',
          cause: !d.online
            ? `${name} is offline (no recent state messages on Fleet API).`
            : `No telemetry update for ${Math.max(3, Math.floor(fr.ageSec || 3))} s (>3 s threshold).`,
          whatNext: '—',
          actions: d.armed ? ['return_home', 'hold'] : [],
        });
      }

      if (d.online) {
        const pct = d.battery.percent;
        const batLevel = batteryLevel(d);
        const batCrit = batLevel === 'crit';
        const batWarn = batLevel === 'warn';
        if (batCrit || batWarn) {
          const id = `battery:${name}:${batCrit ? 'crit' : 'warn'}`;
          const st = stampFor(id);
          out.push({
            id,
            severity: batCrit ? 'crit' : 'warn',
            drone: name,
            timeIso: st.iso,
            createdAtMs: st.ms,
            headline: batCrit ? `Battery critical (${fmt(pct, 0)}%)` : `Battery low (${fmt(pct, 0)}%)`,
            cause: `Battery ${fmt(pct, 0)}%${d.battery.voltage != null ? ` (${d.battery.voltage.toFixed(1)} V)` : ''} · ${batteryWhy(d)} · ${batteryThresholdsText(d)}`,
            whatNext: px4Failsafe(d, 'low_battery').text,
            rawDetails: JSON.stringify(d.battery, null, 2),
            actions: d.armed ? ['return_home', 'hold'] : [],
          });
        }

        if (!d.gps.valid || (d.gps.satellites != null && d.gps.satellites < 6) || d.position_health?.trusted === false) {
          const id = `gps:${name}`;
          const st = stampFor(id);
          out.push({
            id,
            severity: !d.gps.valid && d.armed ? 'crit' : 'warn',
            drone: name,
            timeIso: st.iso,
            createdAtMs: st.ms,
            headline: !d.gps.valid ? 'GPS position lost' : 'GPS / position estimate degraded',
            cause: !d.gps.valid
              ? `Fix: ${d.gps.fix || 'NONE'}, satellites: ${d.gps.satellites ?? '—'}`
              : d.position_health?.trusted === false
              ? `PX4 position estimator untrusted (${(d.position_health.warnings || []).join(', ') || 'check EKF2'})`
              : `Only ${d.gps.satellites} satellites locked`,
            whatNext: '—',
            rawDetails: JSON.stringify({ gps: d.gps, position_health: d.position_health }, null, 2),
            actions: d.armed ? ['hold', 'return_home'] : [],
          });
        }

        const fenceBreached = (d.failsafe_reasons || []).some(r => r.includes('geofence'));
        const fencePoly = fenceInfo?.fence && fenceInfo.drones[name]?.applies ? fenceInfo.fence : null;
        const outsidePoly =
          !fenceBreached &&
          d.armed &&
          fencePoly &&
          d.gps.valid &&
          d.gps.lat != null &&
          d.gps.lon != null &&
          (!insidePolygon({ lat: d.gps.lat, lon: d.gps.lon }, fencePoly.inclusion) ||
            fencePoly.exclusions.some(ex => insidePolygon({ lat: d.gps.lat!, lon: d.gps.lon! }, ex)));

        if (fenceBreached || outsidePoly) {
          const id = `geofence:${name}`;
          const st = stampFor(id);
          out.push({
            id,
            severity: 'crit',
            drone: name,
            timeIso: st.iso,
            createdAtMs: st.ms,
            headline: 'Geofence breached',
            cause: fenceBreached
              ? `PX4 reported ${(d.failsafe_reasons || []).filter(r => r.includes('geofence')).map(reasonText).join(', ')}`
              : 'GPS position is outside the configured geofence boundary.',
            whatNext: px4Failsafe(d, 'geofence').text,
            actions: ['return_home', 'hold'],
          });
        }

        const pf = preflightByDrone[name];
        const ridCheck = pf?.checks.find(c => c.id === 'remote_id');
        if (ridCheck && !ridCheck.ok && (pf?.bvlos_mode || d.armed)) {
          const id = `rid:${name}`;
          const st = stampFor(id);
          out.push({
            id,
            severity: d.armed ? 'crit' : 'warn',
            drone: name,
            timeIso: st.iso,
            createdAtMs: st.ms,
            headline: 'Remote ID not broadcasting',
            cause: ridCheck.detail,
            whatNext: '—',
            actions: d.armed ? ['return_home', 'hold'] : [],
          });
        }
      }

      const vid = videoByDrone[name];
      if (vid?.lost && d.online) {
        const id = `video:${name}`;
        const st = stampFor(id);
        out.push({
          id,
          severity: 'warn',
          drone: name,
          timeIso: st.iso,
          createdAtMs: st.ms,
          headline: 'Video feed lost',
          cause: vid.lostSec != null
            ? `No camera frame for ${vid.lostSec} s (>2 s threshold). Control and telemetry remain independent.`
            : 'Camera MJPEG stream is not delivering frames (>2 s).',
          whatNext: '—',
          actions: [],
        });
      }
    });

    // 4. Recent system events, rejected commands & control takeovers from command log (last 90 s)
    log.slice(0, 40).forEach(entry => {
      const t = Date.parse(entry.time);
      if (!isFinite(t) || now - t > 90000) return;
      const sys = !entry.ok && isSystemOperator(entry.operator) ? systemEventAlert(entry) : undefined;
      if (sys !== undefined) {
        if (sys === null) return; // shown elsewhere (live traffic conflicts / paired _failed entry)
        const id = `sys:${entry.time}:${entry.drone || 'sys'}:${entry.command}`;
        if (seenSystemIds.has(id)) return;
        seenSystemIds.add(id);
        const st = stampFor(id, entry.time);
        out.push({
          id,
          severity: sys.severity,
          drone: entry.drone || 'fleet',
          timeIso: st.iso,
          createdAtMs: st.ms,
          headline: sys.headline,
          cause: entry.message || sys.whatNext || entry.command.replace(/_/g, ' '),
          whatNext: sys.whatNext || '—',
          rawDetails: JSON.stringify(entry, null, 2),
          actions: sys.actions || [],
        });
      } else if (!entry.ok) {
        const id = `cmd-fail:${entry.time}:${entry.drone || 'sys'}:${entry.command}`;
        const st = stampFor(id, entry.time);
        out.push({
          id,
          severity: 'warn',
          drone: entry.drone || 'fleet',
          timeIso: st.iso,
          createdAtMs: st.ms,
          headline: `Command rejected: ${entry.command.replace(/_/g, ' ')}`,
          cause: entry.message || 'Refused by Fleet API / PX4.',
          whatNext: '—',
          rawDetails: JSON.stringify(entry, null, 2),
          actions: [],
        });
      } else if (entry.command === 'take_control' && entry.message?.includes('took over') && entry.operator !== operator) {
        const id = `takeover:${entry.time}:${entry.drone}`;
        const st = stampFor(id, entry.time);
        out.push({
          id,
          severity: 'warn',
          drone: entry.drone || 'fleet',
          timeIso: st.iso,
          createdAtMs: st.ms,
          headline: `Control taken over by ${entry.operator}`,
          cause: entry.message,
          whatNext: '—',
          actions: [],
        });
      }
    });

    return out.sort((a, b) => {
      if (a.severity !== b.severity) return a.severity === 'crit' ? -1 : 1;
      return b.createdAtMs - a.createdAtMs;
    });
  }, [fleet, freshness, readinessMap, trafficSnap, trafficEvents, fenceInfo, preflightByDrone, videoByDrone, log, operator]);

  const unacknowledged = useMemo(
    () => allAlerts.filter(a => !acks[a.id]),
    [allAlerts, acks]
  );

  useEffect(() => {
    const fresh = unacknowledged.filter(a => !heardRef.current[a.id]);
    if (fresh.length > 0) {
      chime(fresh.some(a => a.severity === 'crit') ? 'crit' : 'warn');
      fresh.forEach(a => {
        heardRef.current[a.id] = true;
      });
    }
  }, [unacknowledged]);

  const acknowledge = useCallback(
    (id: string) => {
      setAcks(prev => ({
        ...prev,
        [id]: { by: operator, atIso: new Date().toISOString() },
      }));
    },
    [operator]
  );

  const acknowledgeAll = useCallback(() => {
    const atIso = new Date().toISOString();
    setAcks(prev => {
      const next = { ...prev };
      unacknowledged.forEach(a => {
        next[a.id] = { by: operator, atIso };
      });
      return next;
    });
  }, [unacknowledged, operator]);

  return {
    allAlerts,
    unacknowledged,
    acks,
    acknowledge,
    acknowledgeAll,
  };
}

const clockTime = (iso: string) => {
  const d = new Date(iso);
  return isNaN(d.getTime()) ? iso : d.toLocaleTimeString([], { hour12: false });
};

export interface AlertCardProps {
  alert: AlertItem;
  ack?: AlertAck;
  onAcknowledge: (id: string) => void;
  canAct: boolean;
  floorM?: number;
  dronePos?: { north: number | null; east: number | null };
  onNotify?: (msg: string, ok: boolean) => void;
  compact?: boolean;
}

export const AlertCard: React.FC<AlertCardProps> = ({
  alert,
  ack,
  onAcknowledge,
  canAct,
  floorM = 0,
  dronePos,
  onNotify,
  compact = false,
}) => {
  const [showDetails, setShowDetails] = useState(false);
  const badgeState: SemanticState = alert.severity === 'crit' ? 'crit' : 'warn';
  const { Plane, OctagonAlert, TriangleAlert, Check } = Icons;
  const isTraffic = alert.id.startsWith('traffic:') || alert.id.startsWith('event:');

  const execAction = async (label: string, fn: () => Promise<any>) => {
    try {
      const r = await fn();
      onNotify?.(`${label}: ${r?.message || 'ok'}`, true);
    } catch (e: any) {
      onNotify?.(`${label} failed: ${e?.message || e}`, false);
    }
  };

  const lzActions = canAct && alert.actions.includes('lz_land_now');
  const hasQuickActions =
    canAct &&
    (lzActions ||
      alert.actions.includes('return_home') ||
      alert.actions.includes('hold') ||
      (alert.actions.includes('descend_floor') && floorM > 0 && dronePos?.north != null && dronePos?.east != null));

  return (
    <Glass
      role="alert"
      data-testid="pilot-alert"
      data-level={alert.severity === 'crit' ? 'warning' : 'caution'}
      className={`v1-alert-card v1-alert-card--${alert.severity}${compact ? ' is-compact' : ''}`}
    >
      <div className="v1-alert-row">
        <div className={`v1-alert-icon v1-alert-icon--${alert.severity}`} aria-hidden>
          {isTraffic ? (
            <Plane className="ui-icon" />
          ) : alert.severity === 'crit' ? (
            <OctagonAlert className="ui-icon" />
          ) : (
            <TriangleAlert className="ui-icon" />
          )}
        </div>

        <div className="v1-alert-body">
          <div className="v1-alert-headline" data-testid="pilot-alert-text">
            {alert.headline}
            <span className="v1-muted mono"> · {alert.drone}</span>
          </div>
          <div className="v1-alert-cause">
            {alert.cause}
            {(!compact || (alert.whatNext && alert.whatNext !== '—' && !alert.cause.includes(alert.whatNext))) && (
              <span className="v1-muted"> · If unacted: {alert.whatNext}</span>
            )}
          </div>
        </div>

        <div className="v1-alert-side">
          <StatusBadge
            state={ack ? 'ok' : badgeState}
            label={ack ? `ACK · ${ack.by}` : alert.severity === 'crit' ? 'CRITICAL' : 'ADVISORY'}
          />
          {!ack && (
            <Button
              size="sm"
              variant="ghost"
              onClick={() => onAcknowledge(alert.id)}
              title="Acknowledge alert"
              aria-label="Acknowledge alert"
            >
              <Check className="ui-icon--sm" />
              {!compact && 'Dismiss'}
            </Button>
          )}
        </div>
      </div>

      {(hasQuickActions || (!compact && alert.rawDetails)) && (
        <div className="v1-alert-actions">
          {lzActions && (
            <Button
              size="sm"
              variant="accent"
              data-testid="lz-land-now"
              title="Land where the drone is now, without the landing-spot check"
              onClick={() => execAction('Land now', () => landingCheck(alert.drone, 'land_now'))}
            >
              Land now
            </Button>
          )}
          {lzActions && alert.actions.includes('lz_divert') &&
            (alert.divertPads || []).map(p => (
              <Button
                key={p.id}
                size="sm"
                data-testid={`lz-divert-${p.id}`}
                onClick={() => execAction(`Divert to ${p.name}`, () => landingCheck(alert.drone, 'divert_to', p.id))}
              >
                Divert to {p.name}
              </Button>
            ))}
          {lzActions && alert.actions.includes('lz_cancel_check') && (
            <Button
              size="sm"
              data-testid="lz-cancel"
              title="Stop the landing-spot check and hold where the drone is"
              onClick={() => execAction('Cancel check', () => landingCheck(alert.drone, 'cancel_check'))}
            >
              Cancel check (Hold)
            </Button>
          )}
          {canAct && alert.actions.includes('return_home') && (
            <Button
              size="sm"
              variant="accent"
              onClick={() => execAction('Return home', () => command(alert.drone, 'return_home'))}
            >
              Return home
            </Button>
          )}
          {canAct && alert.actions.includes('hold') && (
            <Button
              size="sm"
              onClick={() => execAction('Hold', () => command(alert.drone, 'hold'))}
            >
              Hold
            </Button>
          )}
          {canAct && alert.actions.includes('descend_floor') && floorM > 0 && dronePos?.north != null && dronePos?.east != null && (
            <Button
              size="sm"
              onClick={() =>
                execAction('Descend to floor', () =>
                  command(alert.drone, 'goto', { north: dronePos.north, east: dronePos.east, altitude: floorM })
                )
              }
            >
              Descend (<span className="mono">{floorM} m</span>)
            </Button>
          )}
          {alert.rawDetails && (
            <Button size="sm" variant="ghost" onClick={() => setShowDetails(s => !s)}>
              {showDetails ? 'Hide details' : 'Details'}
            </Button>
          )}
          <span className="v1-spacer" />
          <span className="v1-muted mono">{clockTime(alert.timeIso)}</span>
        </div>
      )}

      {showDetails && alert.rawDetails && (
        <pre className="v1-alert-raw mono">{alert.rawDetails}</pre>
      )}
    </Glass>
  );
};

export interface AlertDrawerProps {
  open: boolean;
  onClose: () => void;
  alerts: AlertItem[];
  acks: Record<string, AlertAck>;
  onAcknowledge: (id: string) => void;
  onAcknowledgeAll: () => void;
  canAct: boolean;
  floorM?: number;
  positions: Record<string, { north: number | null; east: number | null }>;
  onNotify?: (msg: string, ok: boolean) => void;
}

export const AlertDrawer: React.FC<AlertDrawerProps> = ({
  open,
  onClose,
  alerts,
  acks,
  onAcknowledge,
  onAcknowledgeAll,
  canAct,
  floorM,
  positions,
  onNotify,
}) => {
  if (!open) return null;
  const unackCount = alerts.filter(a => !acks[a.id]).length;
  const { X } = Icons;
  return (
    <div className="v1-alert-backdrop" onClick={onClose}>
      <Glass className="v1-alert-drawer" onClick={e => e.stopPropagation()} role="dialog" aria-label="Active Alerts">
        <div className="v1-alert-drawer-head">
          <div className="v1-alert-drawer-title">
            <Section>Alerts (<span className="mono">{alerts.length}</span>)</Section>
            <span className="v1-muted">
              <span className="mono">{unackCount}</span> unacknowledged
            </span>
          </div>
          <div className="v1-alert-drawer-btns">
            {unackCount > 0 && (
              <Button size="sm" onClick={onAcknowledgeAll}>
                Acknowledge all
              </Button>
            )}
            <Button size="sm" variant="ghost" onClick={onClose} aria-label="Close alerts">
              <X className="ui-icon" />
              Close
            </Button>
          </div>
        </div>
        <div className="v1-alert-drawer-body">
          {alerts.length === 0 ? (
            <EmptyState title="No active alerts" detail="All connected drones and airspace feeds are nominal." />
          ) : (
            alerts.map(a => (
              <AlertCard
                key={a.id}
                alert={a}
                ack={acks[a.id]}
                onAcknowledge={onAcknowledge}
                canAct={canAct}
                floorM={floorM}
                dronePos={positions[a.drone]}
                onNotify={onNotify}
              />
            ))
          )}
        </div>
      </Glass>
    </div>
  );
};
