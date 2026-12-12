// Live air traffic: GET /traffic every 2 s -> aircraft markers with course vectors, well-clear
// proximity rings around armed drones, and the alerts the Pilot Alert banner shows.
import { useEffect, useState } from 'react';
import { api } from '../api/fleet';
import { LatLon, toLocal } from './geo';
import { Shape } from './apps/registry';

export interface Aircraft {
  icao: string;
  callsign?: string | null;
  lat: number;
  lon: number;
  alt_pressure_m?: number | null;
  alt_hae_m?: number | null;
  course_deg?: number | null;
  heading_deg?: number | null;
  ground_speed_mps?: number | null;
  vertical_rate_mps?: number | null;
  age_s?: number;
  source?: string;
}

export interface Conflict {
  icao: string;
  callsign?: string | null;
  tier: 'advisory' | 'caution' | 'warning';
  alt_datum?: 'pressure' | 'hae' | 'unknown';
  range_m: number;
  rel_alt_m: number | null;
  time_to_loss_of_wc_s?: number | null;
  ttc_s?: number | null;
  t_cpa_s?: number | null;
  hmd_m?: number | null;
  cpa_m?: number | null;
}

export interface TrafficSnap {
  feed: { source: string; ok: boolean; age_s: number | null; polling: boolean; error?: string | null };
  aircraft: Aircraft[];
  conflicts: Record<string, Conflict[]>;
}

export interface LogEvent {
  time: string;
  operator?: string;
  drone?: string | null;
  command: string;
  ok?: boolean;
  message?: string;
  args?: any;
}

export function useTraffic(): { snap: TrafficSnap | null; events: LogEvent[] } {
  const [snap, setSnap] = useState<TrafficSnap | null>(null);
  const [events, setEvents] = useState<LogEvent[]>([]);
  useEffect(() => {
    let alive = true;
    const load = () => {
      api<TrafficSnap>('GET', '/traffic').then(s => alive && setSnap(s)).catch(() => {});
      api<LogEvent[]>('GET', '/log?limit=40').then(l => alive && setEvents(
        l.filter(e => ['traffic_avoidance_triggered', 'landing_zone_occupied'].includes(e.command)))).catch(() => {});
    };
    load();
    const t = setInterval(load, 2000);
    return () => { alive = false; clearInterval(t); };
  }, []);
  return { snap, events };
}

const TIER_COLOR: Record<string, string> = {
  warning: 'var(--status-danger-solid)',
  caution: 'var(--status-warn-solid)',
  advisory: 'var(--accent)',
};
const ft = (m: number) => Math.round(m / 0.3048);

export function formatAircraftAltitude(a: Aircraft, trend: string): string {
  if (a.alt_pressure_m != null && Number.isFinite(a.alt_pressure_m)) {
    return `${Math.round(a.alt_pressure_m)} m (${ft(a.alt_pressure_m)} ft pressure alt, ${trend})`;
  }
  if (a.alt_hae_m != null && Number.isFinite(a.alt_hae_m)) {
    return `${Math.round(a.alt_hae_m)} m (${ft(a.alt_hae_m)} ft HAE, ${trend})`;
  }
  return `alt unknown (${trend})`;
}

/** Map shapes in the selected drone's home frame. */
export function trafficShapes(
  snap: TrafficSnap | null,
  home: LatLon | null,
  drone: string,
  dronePos: { north: number | null; east: number | null } | undefined,
  armed: boolean,
  aHor: number
): Shape[] {
  if (!snap || !home) return [];
  const tiers: Record<string, Conflict> = {};
  (snap.conflicts[drone] || []).forEach(c => { tiers[c.icao] = c; });
  const out: Shape[] = [];
  snap.aircraft.forEach(a => {
    const p = toLocal(home, { lat: a.lat, lon: a.lon });
    const c = tiers[a.icao];
    const color = TIER_COLOR[c?.tier || 'advisory'];
    const vr = a.vertical_rate_mps || 0;
    const trend = vr > 0.5 ? 'climbing' : vr < -0.5 ? 'descending' : 'level';
    const altText = formatAircraftAltitude(a, trend);
    out.push({
      type: 'marker',
      id: 'ac-' + a.icao,
      north: p.north,
      east: p.east,
      color,
      label: `${a.callsign || a.icao} · ${altText} · ${Math.round(a.ground_speed_mps || 0)} m/s${c ? ' · ' + c.tier.toUpperCase() + ' ' + Math.round(c.range_m) + ' m' : ''}`,
    });
    const course = a.course_deg ?? a.heading_deg;
    if (course != null && Number.isFinite(course) && (a.ground_speed_mps || 0) > 1) {
      const len = Math.min(3000, (a.ground_speed_mps || 0) * 60);       // where it will be in 60 s
      const h = (course * Math.PI) / 180;
      out.push({
        type: 'line',
        id: 'acv-' + a.icao,
        color,
        dashed: true,
        points: [[p.north, p.east], [p.north + len * Math.cos(h), p.east + len * Math.sin(h)]],
      });
    }
  });
  if (armed && dronePos && dronePos.north != null && dronePos.east != null) {
    out.push({
      type: 'circle',
      id: 'ring-warn',
      north: dronePos.north,
      east: dronePos.east,
      radius: aHor,
      color: TIER_COLOR.warning,
      label: `Traffic well-clear ${Math.round(aHor)} m (warning)`,
    });
    out.push({
      type: 'circle',
      id: 'ring-caution',
      north: dronePos.north,
      east: dronePos.east,
      radius: 2 * aHor,
      color: TIER_COLOR.caution,
      label: `caution ${Math.round(2 * aHor)} m`,
    });
  }
  return out;
}
