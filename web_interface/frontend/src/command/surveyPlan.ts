// Client-side survey geometry & mission checks (mirrors plugins/inspect/service.py plan_survey
// and validates polygon/route against the active geofence + altitude limits).
import { insidePolygon, LatLon, toLatLon } from './geo';
import { FenceInfo } from './GeofenceAdmin';

export type NE = [number, number];

export interface SurveyLane {
  heading: number;
  stations: Array<{ drone: NE; target: NE }>;
}

function orient(a: NE, b: NE, c: NE): number {
  return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
}

export function segmentsCross(a: NE, b: NE, c: NE, d: NE): boolean {
  const o1 = orient(a, b, c);
  const o2 = orient(a, b, d);
  const o3 = orient(c, d, a);
  const o4 = orient(c, d, b);
  return o1 * o2 < -1e-9 && o3 * o4 < -1e-9;
}

export function polygonAreaM2(pts: NE[]): number {
  if (pts.length < 3) return 0;
  let sum = 0;
  for (let i = 0; i < pts.length; i++) {
    const j = (i + 1) % pts.length;
    sum += pts[i][0] * pts[j][1] - pts[j][0] * pts[i][1];
  }
  return 0.5 * Math.abs(sum);
}

export function polygonEdgesCross(pts: NE[]): boolean {
  const m = pts.length;
  for (let i = 0; i < m; i++) {
    for (let j = i + 2; j < m; j++) {
      if (i === 0 && j === m - 1) continue;
      if (segmentsCross(pts[i], pts[(i + 1) % m], pts[j], pts[(j + 1) % m])) return true;
    }
  }
  return false;
}

export function boxPolygon(center: NE, lengthM: number, widthM: number): NE[] {
  const hl = lengthM / 2;
  const hw = widthM / 2;
  return [
    [Math.round((center[0] - hl) * 10) / 10, Math.round((center[1] - hw) * 10) / 10],
    [Math.round((center[0] + hl) * 10) / 10, Math.round((center[1] - hw) * 10) / 10],
    [Math.round((center[0] + hl) * 10) / 10, Math.round((center[1] + hw) * 10) / 10],
    [Math.round((center[0] - hl) * 10) / 10, Math.round((center[1] + hw) * 10) / 10],
  ];
}

function sweepAxes(poly: NE[]): [NE, NE] {
  let bestSpan = Infinity;
  let bestU: NE = [1, 0];
  let bestW: NE = [0, 1];
  const m = poly.length;
  for (let i = 0; i < m; i++) {
    const dn = poly[(i + 1) % m][0] - poly[i][0];
    const de = poly[(i + 1) % m][1] - poly[i][1];
    const ln = Math.hypot(dn, de);
    if (ln < 1e-3) continue;
    const u: NE = [dn / ln, de / ln];
    const w: NE = [-u[1], u[0]];
    const vs = poly.map(p => p[0] * w[0] + p[1] * w[1]);
    const span = Math.max(...vs) - Math.min(...vs);
    if (span < bestSpan - 1e-6) {
      bestSpan = span;
      bestU = u;
      bestW = w;
    }
  }
  if (bestU[0] < -1e-6 || (Math.abs(bestU[0]) <= 1e-6 && bestU[1] < 0)) {
    bestU = [-bestU[0], -bestU[1]];
    bestW = [-bestU[1], bestU[0]];
  }
  return [bestU, bestW];
}

/**
 * Computes boustrophedon lawnmower passes and camera photo stations for a 45°-down camera.
 */
export function planSurveyPasses(
  poly: NE[],
  altitude = 50,
  stepM = 15,
  laneSpacing?: number | null
): SurveyLane[] {
  if (poly.length < 3 || polygonAreaM2(poly) < 25) return [];
  const [u, w] = sweepAxes(poly);
  const vs = poly.map(p => p[0] * w[0] + p[1] * w[1]);
  const vMin = Math.min(...vs);
  const vMax = Math.max(...vs);
  const width = Math.max(0, vMax - vMin);
  const spacing = laneSpacing && laneSpacing >= 8 ? laneSpacing : Math.max(10, Math.round(0.45 * altitude * 10) / 10);
  const nLanes = width > 1 ? Math.max(1, Math.ceil(width / spacing)) : 1;
  const dv = width > 0 ? width / nLanes : 0;
  const standoff = altitude; // 45° down => tan(45°) = 1 => horizontal standoff = altitude

  const segments: Array<[number, number, number]> = [];
  const m = poly.length;
  for (let i = 0; i < nLanes; i++) {
    const v = vMin + (i + 0.5) * dv;
    const hits: number[] = [];
    for (let j = 0; j < m; j++) {
      const a = poly[j];
      const b = poly[(j + 1) % m];
      const va = a[0] * w[0] + a[1] * w[1] - v;
      const vb = b[0] * w[0] + b[1] * w[1] - v;
      if ((va <= 0 && vb > 0) || (vb <= 0 && va > 0)) {
        const t = va / (va - vb);
        const qn = a[0] + t * (b[0] - a[0]);
        const qe = a[1] + t * (b[1] - a[1]);
        hits.push(qn * u[0] + qe * u[1]);
      }
    }
    hits.sort((x, y) => x - y);
    for (let k = 0; k < hits.length - 1; k += 2) {
      if (hits[k + 1] - hits[k] >= 0.5) {
        segments.push([v, hits[k], hits[k + 1]]);
      }
    }
  }

  const lanes: SurveyLane[] = [];
  segments.forEach(([v, s0, s1], idx) => {
    const rev = idx % 2 === 1;
    const dn = rev ? -u[0] : u[0];
    const de = rev ? -u[1] : u[1];
    const heading = Math.round((((Math.atan2(de, dn) * 180) / Math.PI) + 360) % 360 * 10) / 10;
    const startS = rev ? s1 : s0;
    const segLen = s1 - s0;
    const nSteps = Math.max(1, Math.ceil(segLen / Math.max(3, stepM)));
    const ds = segLen / nSteps;
    const stations: Array<{ drone: NE; target: NE }> = [];
    for (let k = 0; k <= nSteps; k++) {
      const s = startS + (rev ? -1 : 1) * (k * ds);
      const gn = s * u[0] + v * w[0];
      const ge = s * u[1] + v * w[1];
      stations.push({
        drone: [Math.round((gn - standoff * dn) * 10) / 10, Math.round((ge - standoff * de) * 10) / 10],
        target: [Math.round(gn * 10) / 10, Math.round(ge * 10) / 10],
      });
    }
    lanes.push({ heading, stations });
  });
  return lanes;
}

function pointToSegmentDistM(p: NE, a: NE, b: NE): number {
  const dx = b[0] - a[0];
  const dy = b[1] - a[1];
  const len2 = dx * dx + dy * dy;
  if (len2 <= 1e-9) return Math.hypot(p[0] - a[0], p[1] - a[1]);
  const t = Math.max(0, Math.min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2));
  return Math.hypot(p[0] - (a[0] + t * dx), p[1] - (a[1] + t * dy));
}

export function checkPointsAgainstFence(
  pointsNE: NE[],
  home: LatLon | null,
  droneName: string,
  fenceInfo: FenceInfo | null,
  radiusFallbackM: number | null
): { ok: boolean; state: 'ok' | 'warn' | 'crit' | 'stale'; label: string; marginM: number | null } {
  if (!pointsNE.length) {
    return { ok: false, state: 'stale', label: 'Geofence: —', marginM: null };
  }
  const polyFence = fenceInfo?.fence && fenceInfo.drones[droneName]?.applies ? fenceInfo.fence : null;
  if (polyFence && home) {
    const M_PER_DEG = 111320;
    const cosLat = Math.cos((home.lat * Math.PI) / 180);
    const incNE: NE[] = polyFence.inclusion.map(([lat, lon]) => [
      (lat - home.lat) * M_PER_DEG,
      (lon - home.lon) * M_PER_DEG * cosLat,
    ]);

    let minMargin = Infinity;
    for (const pt of pointsNE) {
      const ll = toLatLon(home, pt[0], pt[1]);
      if (!insidePolygon(ll, polyFence.inclusion)) {
        return { ok: false, state: 'crit', label: 'Outside geofence', marginM: null };
      }
      if ((polyFence.exclusions || []).some(ex => insidePolygon(ll, ex))) {
        return { ok: false, state: 'crit', label: 'Enters no-fly zone', marginM: null };
      }
      for (let i = 0; i < incNE.length; i++) {
        const d = pointToSegmentDistM(pt, incNE[i], incNE[(i + 1) % incNE.length]);
        if (d < minMargin) minMargin = d;
      }
    }
    const m = Math.round(minMargin);
    return {
      ok: true,
      state: m < 10 ? 'warn' : 'ok',
      label: `Inside geofence · ${m} m margin`,
      marginM: m,
    };
  }

  // PX4's live horizontal limit (GF_MAX_HOR_DIST) minus a margin; no limit when PX4 has none or does not report it
  if (!radiusFallbackM || radiusFallbackM <= 0) {
    return { ok: true, state: 'ok', label: 'No PX4 distance limit', marginM: null };
  }
  const maxR = radiusFallbackM - 5;
  let minMargin = Infinity;
  for (const pt of pointsNE) {
    const d = Math.hypot(pt[0], pt[1]);
    if (d > maxR) {
      return { ok: false, state: 'crit', label: `Outside ${Math.round(maxR)} m cylinder`, marginM: null };
    }
    minMargin = Math.min(minMargin, maxR - d);
  }
  const m = Math.round(minMargin);
  return {
    ok: true,
    state: 'ok',
    label: `Inside geofence · ${m} m margin`,
    marginM: m,
  };
}
