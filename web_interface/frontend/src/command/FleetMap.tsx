// Shared Leaflet map for Fleet (M1), Plan (M2), Preflight (M3), Fly (M4/M5 + MM1 mini-map), and Settings (M7).
// Renders drones as SVG heading arrows colored by state, stacks close labels so they never overlap,
// draws the geofence in amber dashed outline, flown tracks solid, planned routes dashed, and photo pins.
// Clicking a drone selects it only — never sends commands or takes control.
import React, { useCallback, useEffect, useRef, useState } from 'react';
import L from 'leaflet';
import 'leaflet/dist/leaflet.css';
import { FleetDrone } from '../api/fleet';
import { homeOf, LatLon, toLatLon, toLocal } from './geo';
import { aboveHome, DroneReadiness, fmt } from './status';
import type { Shape } from './apps/registry';
import { Button, Icons, ToolBar } from '../components/ui';

export type ShapeEvent = { kind: 'click' } | { kind: 'edit'; points: Array<[number, number]> };

export interface MapFence {
  center?: LatLon;
  radius?: number;
  polygon?: Array<[number, number]>;
  exclusions?: Array<Array<[number, number]>>;
  label?: string;
}

interface Props {
  drones: Record<string, FleetDrone>;
  names: string[];
  readinessMap?: Record<string, DroneReadiness>;
  selected: string;
  onSelect: (name: string) => void;
  onMapClick?: (p: LatLon) => void;
  clickHint?: string | null;
  target?: LatLon | null;
  fence: MapFence | null;
  orbit?: { center: LatLon; radius: number } | null;
  overlays?: Shape[];
  onShape?: (shape: Shape, ev: ShapeEvent) => void;
  origin?: LatLon | null;
  flownTracks?: Record<string, Array<[number, number]>>;
  compact?: boolean;
  defaultFollow?: boolean;
  hideTools?: boolean;
  hideDroneMarkers?: boolean;
  toolsClassName?: string;
  toolsStyle?: React.CSSProperties;
  homeLabel?: string | null;
  vignette?: boolean;
  initialMaxZoom?: number;
}

const READINESS_TOKEN_COLOR: Record<string, string> = {
  blocked: 'var(--status-danger-solid)',
  degraded: 'var(--status-warn-solid)',
  flying: 'var(--accent)',
  ready: 'var(--status-ok-solid)',
  offline: 'var(--status-offline)',
};

function createTileLayers() {
  const streets = L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
    maxZoom: 21,
    maxNativeZoom: 19,
  });
  const satellite = L.tileLayer(
    'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}',
    {
      maxZoom: 21,
      maxNativeZoom: 17,
    }
  );
  return { streets, satellite };
}

function escapeHtml(s: string): string {
  return s.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;');
}

function updateDroneMarkerElement(
  el: HTMLElement,
  name: string,
  heading: number,
  color: string,
  subLabel: string,
  isSelected: boolean,
  offsetY: number,
  compact: boolean
) {
  const node = el.querySelector('.fm-drone-node') as HTMLElement | null;
  if (!node) return false;
  const wantClass = `fm-drone-node${isSelected ? ' is-selected' : ''}`;
  if (node.className !== wantClass) node.className = wantClass;
  if (node.style.color !== color) node.style.color = color;

  const svg = node.querySelector('.fm-arrow-svg') as SVGElement | null;
  if (svg) {
    svg.style.transform = `rotate(${heading}deg)`;
  }

  const existingLabel = node.querySelector('.fm-nonoverlap-label') as HTMLElement | null;
  if (compact) {
    if (existingLabel) existingLabel.remove();
  } else {
    const safeName = escapeHtml(name);
    const safeSub = escapeHtml(subLabel);
    const sig = `${safeName}|${safeSub}`;
    if (!existingLabel) {
      return false;
    }
    existingLabel.style.transform = `translate(18px, ${offsetY}px)`;
    if (existingLabel.getAttribute('data-sig') !== sig) {
      existingLabel.setAttribute('data-sig', sig);
      existingLabel.innerHTML = `<strong>${safeName}</strong>${safeSub ? ` <span>· ${safeSub}</span>` : ''}`;
    }
  }
  return true;
}

function droneMarkerIcon(
  name: string,
  heading: number,
  color: string,
  subLabel: string,
  isSelected: boolean,
  offsetY: number,
  compact: boolean
) {
  const safeName = escapeHtml(name);
  const safeSub = escapeHtml(subLabel);
  const sig = escapeHtml(`${safeName}|${safeSub}`);
  return L.divIcon({
    className: 'fm-drone',
    iconSize: [30, 30],
    iconAnchor: [15, 15],
    html: `<div class="fm-drone-node${isSelected ? ' is-selected' : ''}" style="color:${color}">
      <svg width="30" height="30" viewBox="0 0 24 24" style="transform:rotate(${heading}deg)" class="fm-arrow-svg">
        <path d="M12 2l7 19-7-4-7 4z" fill="currentColor" stroke="var(--text-primary)" stroke-width="1.6" stroke-linejoin="round" />
      </svg>
      ${
        compact
          ? ''
          : `<div class="fm-nonoverlap-label" data-sig="${sig}" style="transform:translate(18px, ${offsetY}px)">
               <strong>${safeName}</strong>${safeSub ? ` <span>· ${safeSub}</span>` : ''}
             </div>`
      }
    </div>`,
  });
}

const homeIcon = (name: string, home: LatLon, label?: string | null) =>
  L.divIcon({
    className: 'fm-home',
    iconSize: [18, 18],
    iconAnchor: [9, 9],
    html: `<div class="fm-home-wrap" title="${escapeHtml(name)} PX4 Home" data-lat="${home.lat}" data-lon="${home.lon}">
      <div class="fm-home-dot"></div>
      ${label ? `<span class="fm-home-label">${escapeHtml(label)}</span>` : ''}
    </div>`,
  });

const pointIcon = (n: number | string, kind: 'draft' | 'active', editable: boolean, tone?: 'fence' | 'danger' | 'ok') =>
  L.divIcon({
    className: 'fm-point',
    iconSize: [14, 14],
    iconAnchor: [7, 7],
    html: `<div class="fm-point-dot ${kind}${editable ? ' editable' : ''}${tone ? ' is-' + tone : ''}" title="Point ${escapeHtml(String(n))}">${typeof n === 'string' && isNaN(Number(n)) ? escapeHtml(n) : ''}</div>`,
  });

const photoIcon = (n: number) =>
  L.divIcon({
    className: 'fm-photo-icon',
    iconSize: [18, 18],
    iconAnchor: [9, 9],
    html: `<div class="fm-photo mono">${n}</div>`,
  });

/**
 * Computes vertical pixel offsets for each drone's label so labels never overlap when drones are close.
 */
function computeLabelOffsets(
  m: L.Map,
  items: Array<{ name: string; lat: number; lon: number; isSelected: boolean }>
): Record<string, number> {
  const placed: Array<{ x: number; y: number; w: number; h: number }> = [];
  const offsets: Record<string, number> = {};
  const BOX_W = 180;
  const BOX_H = 26;

  const pts = items
    .map(it => {
      const p = m.latLngToContainerPoint([it.lat, it.lon]);
      return { ...it, px: p.x, py: p.y };
    })
    .sort((a, b) => {
      if (a.isSelected !== b.isSelected) return a.isSelected ? -1 : 1;
      return a.py - b.py;
    });

  for (const pt of pts) {
    let dy = -13;
    const lx = pt.px + 18;
    let guard = 0;
    while (
      guard < 12 &&
      placed.some(
        b =>
          Math.abs(lx - b.x) < BOX_W &&
          Math.abs(pt.py + dy - b.y) < BOX_H
      )
    ) {
      dy += BOX_H + 3;
      guard++;
    }
    offsets[pt.name] = dy;
    placed.push({ x: lx, y: pt.py + dy, w: BOX_W, h: BOX_H });
  }
  return offsets;
}

const FleetMap: React.FC<Props> = ({
  drones,
  names,
  readinessMap = {},
  selected,
  onSelect,
  onMapClick,
  clickHint = null,
  target = null,
  fence,
  orbit = null,
  overlays = [],
  onShape,
  origin = null,
  flownTracks = {},
  compact = false,
  defaultFollow = true,
  hideTools = false,
  hideDroneMarkers = false,
  toolsClassName = '',
  toolsStyle,
  homeLabel = null,
  vignette = true,
  initialMaxZoom = 17,
}) => {
  const el = useRef<HTMLDivElement>(null);
  const map = useRef<L.Map | null>(null);
  const tilesRef = useRef<{ streets: L.TileLayer; satellite: L.TileLayer } | null>(null);
  const layer = useRef<L.LayerGroup | null>(null);
  const routeLayer = useRef<L.LayerGroup | null>(null);
  const droneLayer = useRef<L.LayerGroup | null>(null);
  const droneMarkers = useRef<Record<string, L.Marker>>({});
  const onSelectRef = useRef(onSelect);
  onSelectRef.current = onSelect;

  const [follow, setFollow] = useState(defaultFollow);
  const followRef = useRef(defaultFollow);
  followRef.current = follow;

  const centered = useRef(false);
  const clickRef = useRef(onMapClick);
  clickRef.current = onMapClick;

  const [satellite, setSatellite] = useState(true);
  const [viewTick, setViewTick] = useState(0);

  useEffect(() => {
    if (!el.current || map.current) return;
    let initCenter: [number, number] = [37.4122, -121.9989];
    if (origin) {
      initCenter = [origin.lat, origin.lon];
    } else {
      const selHome = homeOf(drones[selected]);
      if (selHome) {
        initCenter = [selHome.lat, selHome.lon];
      } else {
        for (const n of names) {
          const gd = drones[n]?.gps;
          if (gd?.lat != null && gd.lon != null && (gd.lat !== 0 || gd.lon !== 0)) {
            initCenter = [gd.lat, gd.lon];
            break;
          }
        }
      }
    }
    const m = L.map(el.current, { zoomControl: false, attributionControl: false }).setView(
      initCenter,
      initialMaxZoom
    );
    const tiles = createTileLayers();
    tilesRef.current = tiles;
    tiles.satellite.addTo(m);

    m.on('click', (e: L.LeafletMouseEvent) => {
      clickRef.current?.({ lat: e.latlng.lat, lon: e.latlng.lng });
    });
    m.on('dragstart', () => setFollow(false));
    m.on('zoomend moveend', () => setViewTick(t => t + 1));

    layer.current = L.layerGroup().addTo(m);
    routeLayer.current = L.layerGroup().addTo(m);
    droneLayer.current = L.layerGroup().addTo(m);
    droneMarkers.current = {};
    map.current = m;

    const ro = new ResizeObserver(() => m.invalidateSize());
    ro.observe(el.current);
    return () => {
      ro.disconnect();
      droneMarkers.current = {};
      m.remove();
      map.current = null;
      tilesRef.current = null;
    };
  }, [compact]);

  useEffect(() => {
    const m = map.current;
    const tiles = tilesRef.current;
    if (!m || !tiles) return;
    if (satellite) {
      m.removeLayer(tiles.streets);
      tiles.satellite.addTo(m);
    } else {
      m.removeLayer(tiles.satellite);
      tiles.streets.addTo(m);
    }
  }, [satellite]);

  const fitFleet = useCallback(() => {
    const m = map.current;
    if (!m) return;
    const pts: L.LatLngExpression[] = [];
    names.forEach(n => {
      const d = drones[n];
      if (d?.gps.lat != null && d.gps.lon != null && (d.gps.lat !== 0 || d.gps.lon !== 0)) {
        pts.push([d.gps.lat, d.gps.lon]);
      }
    });
    if (fence?.polygon?.length) {
      fence.polygon.forEach(p => pts.push([p[0], p[1]]));
    } else if (fence?.center) {
      pts.push([fence.center.lat, fence.center.lon]);
    }
    if (pts.length > 0) {
      setFollow(false);
      m.fitBounds(L.latLngBounds(pts).pad(0.28), { maxZoom: 18 });
    }
  }, [names, drones, fence]);

  // Redraw drones, non-overlapping labels, flown tracks, and geofence
  useEffect(() => {
    const m = map.current;
    const g = layer.current;
    const dg = droneLayer.current;
    if (!m || !g || !dg) return;
    g.clearLayers();

    const bounds: L.LatLngExpression[] = [];
    const positionedDrones: Array<{ name: string; lat: number; lon: number; isSelected: boolean }> = [];
    const activeMarkerNames = new Set<string>();

    names.forEach(n => {
      const d = drones[n];
      if (!d || d.gps.lat == null || d.gps.lon == null || (d.gps.lat === 0 && d.gps.lon === 0)) return;
      positionedDrones.push({ name: n, lat: d.gps.lat, lon: d.gps.lon, isSelected: n === selected });
      bounds.push([d.gps.lat, d.gps.lon]);
      if (!hideDroneMarkers) activeMarkerNames.add(n);
    });

    Object.keys(droneMarkers.current).forEach(n => {
      if (!activeMarkerNames.has(n)) {
        dg.removeLayer(droneMarkers.current[n]);
        delete droneMarkers.current[n];
      }
    });

    const offsets = computeLabelOffsets(m, positionedDrones);

    // Geofence in amber dashed outline
    if (fence?.polygon && fence.polygon.length >= 3) {
      L.polygon(fence.polygon, {
        color: 'var(--status-warn-solid)',
        weight: 2,
        dashArray: '8 6',
        fill: true,
        fillColor: 'var(--status-warn-solid)',
        fillOpacity: 0.05,
        interactive: false,
      }).addTo(g);
      (fence.exclusions || []).forEach(ex => {
        L.polygon(ex, {
          color: 'var(--status-danger-solid)',
          weight: 1.8,
          dashArray: '5 4',
          fillColor: 'var(--status-danger-solid)',
          fillOpacity: 0.16,
          interactive: false,
        }).addTo(g);
      });
      fence.polygon.forEach(p => bounds.push([p[0], p[1]]));
    } else if (fence?.center && fence.radius) {
      L.circle([fence.center.lat, fence.center.lon], {
        radius: fence.radius,
        color: 'var(--status-warn-solid)',
        weight: 2,
        dashArray: '8 6',
        fill: false,
        interactive: false,
        className: 'fm-fence-circle',
      }).addTo(g);
    }

    // Flown tracks (solid cyan)
    Object.entries(flownTracks).forEach(([n, track]) => {
      if (track && track.length > 1) {
        L.polyline(track, {
          color: n === selected ? 'var(--accent)' : 'var(--status-offline)',
          weight: n === selected ? 4 : 2,
          opacity: n === selected ? 0.95 : 0.55,
          interactive: false,
        }).addTo(g);
      }
    });

    // Selected drone home marker (with optional label on Plan/Settings)
    let homeShown = false;
    names.forEach(n => {
      const d = drones[n];
      const home = homeOf(d);
      if (home && (n === selected || (!selected && !homeShown))) {
        homeShown = true;
        L.marker([home.lat, home.lon], { icon: homeIcon(n, home, homeLabel), interactive: false }).addTo(g);
      }
      if (hideDroneMarkers) return;
      if (!d || d.gps.lat == null || d.gps.lon == null || (d.gps.lat === 0 && d.gps.lon === 0)) return;

      const rd = readinessMap[n];
      const color = rd
        ? READINESS_TOKEN_COLOR[rd.kind] || 'var(--accent)'
        : d.online
        ? 'var(--status-ok-solid)'
        : 'var(--status-offline)';
      const sub = d.armed
        ? `${aboveHome(d.position.altitude)} · ${d.job || rd?.badgeText.replace(/^FLYING · /, '') || 'FLYING'}`
        : rd?.kind === 'blocked'
        ? 'BLOCKED'
        : rd?.badgeText || (d.online ? 'READY' : 'OFFLINE');

      const heading = d.position.heading || 0;
      const offsetY = offsets[n] ?? -13;
      const isSel = n === selected;
      const zOff = isSel ? 1000 : 100;
      let mk = droneMarkers.current[n];
      if (mk) {
        mk.setLatLng([d.gps.lat, d.gps.lon]);
        mk.setZIndexOffset(zOff);
        const mkEl = mk.getElement();
        if (!mkEl || !updateDroneMarkerElement(mkEl, n, heading, color, sub, isSel, offsetY, compact)) {
          mk.setIcon(droneMarkerIcon(n, heading, color, sub, isSel, offsetY, compact));
        }
      } else {
        mk = L.marker([d.gps.lat, d.gps.lon], {
          icon: droneMarkerIcon(n, heading, color, sub, isSel, offsetY, compact),
          zIndexOffset: zOff,
        });
        mk.on('click', (e: L.LeafletMouseEvent) => {
          L.DomEvent.stopPropagation(e);
          onSelectRef.current(n);
        });
        mk.addTo(dg);
        droneMarkers.current[n] = mk;
      }

      const t = d.target;
      if (d.armed && t && t.lat != null && t.lon != null) {
        const sel = n === selected;
        L.polyline(
          [
            [d.gps.lat, d.gps.lon],
            [t.lat, t.lon],
          ],
          {
            color,
            weight: sel ? 2.5 : 1.5,
            opacity: sel ? 0.9 : 0.5,
            dashArray: '4 6',
            interactive: false,
          }
        ).addTo(g);
        L.marker([t.lat, t.lon], {
          icon: L.divIcon({
            className: 'fm-target-icon',
            iconSize: [0, 0],
            html: `<div class="fm-target" style="border-color:${color}" title="${escapeHtml(n)}: PX4 target"></div>`,
          }),
          interactive: false,
        }).addTo(g);
      }
    });

    if (orbit) {
      L.circle([orbit.center.lat, orbit.center.lon], {
        radius: orbit.radius,
        color: 'var(--accent)',
        weight: 2,
        fillOpacity: 0.08,
        interactive: false,
      }).addTo(g);
      L.circleMarker([orbit.center.lat, orbit.center.lon], {
        radius: 4,
        color: 'var(--accent)',
        weight: 2,
        interactive: false,
      }).addTo(g);
    }

    if (target) {
      L.circleMarker([target.lat, target.lon], {
        radius: 7,
        color: 'var(--accent)',
        weight: 2,
        interactive: false,
      }).addTo(g);
    }

    if (!centered.current && bounds.length) {
      const b = L.latLngBounds(bounds);
      if (b.getNorthEast().equals(b.getSouthWest())) {
        m.setView(b.getCenter(), initialMaxZoom, { animate: false });
      } else {
        m.fitBounds(b.pad(0.35), { maxZoom: initialMaxZoom, animate: false });
      }
      centered.current = true;
      return;
    }

    const sd = drones[selected];
    if (followRef.current && sd?.gps.lat != null && sd.gps.lon != null && (sd.gps.lat !== 0 || sd.gps.lon !== 0)) {
      const c = m.getCenter();
      const dLat = Math.abs(c.lat - sd.gps.lat);
      const dLon = Math.abs(c.lng - sd.gps.lon);
      if (dLat > 0.01 || dLon > 0.01) {
        m.setView([sd.gps.lat, sd.gps.lon], m.getZoom(), { animate: false });
      } else if (dLat > 2e-5 || dLon > 2e-5) {
        m.panTo([sd.gps.lat, sd.gps.lon], { animate: false });
      }
    }
  }, [drones, names, readinessMap, selected, target, fence, orbit, flownTracks, onSelect, compact, hideDroneMarkers, homeLabel, viewTick]);

  useEffect(() => {
    if (defaultFollow) setFollow(true);
  }, [selected, defaultFollow]);

  const originKey = origin ? `${origin.lat.toFixed(6)},${origin.lon.toFixed(6)}` : '';
  useEffect(() => {
    if (!origin || !map.current) return;
    setFollow(false);
    followRef.current = false;
    map.current.setView([origin.lat, origin.lon], 18);
  }, [originKey]); // eslint-disable-line react-hooks/exhaustive-deps

  // Mission / plugin shapes layer
  const selHome = origin || homeOf(drones[selected]);
  const homeKey = selHome ? `${selHome.lat.toFixed(6)},${selHome.lon.toFixed(6)}` : '';
  const routeKey = JSON.stringify([overlays, homeKey]);
  const shapeCb = useRef(onShape);
  shapeCb.current = onShape;

  useEffect(() => {
    const g = routeLayer.current;
    if (!g) return;
    g.clearLayers();
    if (!selHome) return;

    const at = (sh: { north?: number; east?: number; lat?: number; lon?: number }): [number, number] => {
      if (sh.lat != null && sh.lon != null) return [sh.lat, sh.lon];
      const p = toLatLon(selHome, sh.north || 0, sh.east || 0);
      return [p.lat, p.lon];
    };

    const normalizeColor = (raw?: string): string => {
      if (!raw) return 'var(--accent)';
      if (raw.startsWith('var(')) return raw;
      const c = raw.trim().toLowerCase();
      if (c === '#f59e0b' || c === '#fbbf24' || c === '#d29922') return 'var(--status-warn-solid)';
      if (c === '#ef4444' || c === '#f87171' || c === '#dc2626' || c === '#f85149') return 'var(--status-danger-solid)';
      if (c === '#22c55e' || c === '#34d399' || c === '#3fb950') return 'var(--status-ok-solid)';
      if (c === '#fff' || c === '#ffffff') return 'var(--text-primary)';
      return 'var(--accent)';
    };

    (overlays || []).forEach(sh => {
      const col = normalizeColor(sh.color);
      if (sh.type === 'circle') {
        const c = at(sh);
        L.circle(c, { radius: sh.radius, color: col, weight: 2, fillOpacity: 0.08, interactive: false }).addTo(g);
        const cm = L.circleMarker(c, { radius: 5, color: col, weight: 2, interactive: !!(sh.label || sh.id) });
        if (sh.label) cm.bindTooltip(sh.label, { direction: 'top' });
        cm.addTo(g);
      } else if (sh.type === 'line' && sh.points.length > 1) {
        const ll = sh.points.map(([n, e]) => at({ north: n, east: e }));
        if (sh.closed) {
          L.polygon(ll, {
            color: col,
            weight: 1.8,
            dashArray: sh.dashed ? '4 7' : undefined,
            fillColor: col,
            fillOpacity: 0.10,
            interactive: false,
          }).addTo(g);
        } else {
          L.polyline(ll, {
            color: sh.dashed ? 'var(--text-primary)' : col,
            weight: 2,
            opacity: sh.dashed ? 0.78 : 0.95,
            dashArray: sh.dashed ? '4 7' : undefined,
            interactive: false,
          }).addTo(g);
        }
      } else if (sh.type === 'marker') {
        const mk = L.circleMarker(at(sh), {
          radius: 5,
          color: 'var(--text-primary)',
          fillColor: col,
          weight: 2,
          fillOpacity: 1,
          interactive: !!(sh.label || sh.clickable),
        });
        if (sh.label) mk.bindTooltip(sh.label, { direction: 'top' });
        if (sh.clickable) mk.on('click', () => shapeCb.current?.(sh, { kind: 'click' }));
        mk.addTo(g);
      } else if (sh.type === 'photo') {
        const mk = L.marker(at(sh), { icon: photoIcon(sh.n), zIndexOffset: 400 });
        mk.bindTooltip(sh.label || `Photo ${sh.n} (click to open)`, { direction: 'top', offset: [0, -10] });
        mk.on('click', () => shapeCb.current?.(sh, { kind: 'click' }));
        mk.addTo(g);
      } else if (sh.type === 'route' && sh.points.length) {
        const kind = sh.kind || (sh.editable ? 'draft' : 'active');
        const color = normalizeColor(sh.color);
        const tone: 'fence' | 'danger' | 'ok' | undefined =
          color.includes('warn') ? 'fence' : color.includes('danger') ? 'danger' : color.includes('ok') ? 'ok' : undefined;
        const ll = sh.points.map(([n, e]) => at({ north: n, east: e }));
        const closed = sh.closed !== false;
        const line =
          ll.length > 1
            ? closed
              ? L.polygon(ll, {
                  color,
                  weight: 1.8,
                  dashArray: tone === 'fence' ? '8 6' : kind === 'draft' ? '8 5' : undefined,
                  fillColor: color,
                  fillOpacity: 0.10,
                  interactive: false,
                }).addTo(g)
              : L.polyline(ll, {
                  color,
                  weight: 2,
                  dashArray: kind === 'draft' ? '8 5' : undefined,
                  interactive: false,
                }).addTo(g)
            : null;
        const editable = !!sh.editable;

        ll.forEach((p, i) => {
          const name = sh.labels?.[i] ?? String(i + 1);
          const mk = L.marker(p, { icon: pointIcon(name, kind, editable, tone), draggable: editable, zIndexOffset: 500 });
          const n = sh.points[i];
          mk.bindTooltip(
            `${sh.labels?.[i] ? name : `Point ${name}`}: N ${n[0].toFixed(0)} E ${n[1].toFixed(0)} m${
              editable ? '<br>Drag to move · right-click to remove' : ''
            }`,
            { direction: 'top', offset: [0, -10] }
          );
          if (editable) {
            mk.on('drag', () => {
              if (!line) return;
              if (closed && line instanceof L.Polygon) {
                const cur = (line.getLatLngs()[0] as L.LatLng[]).slice();
                cur[i] = mk.getLatLng();
                line.setLatLngs(cur);
              } else if (line instanceof L.Polyline) {
                const cur = (line.getLatLngs() as L.LatLng[]).slice();
                cur[i] = mk.getLatLng();
                line.setLatLngs(cur);
              }
            });
            mk.on('dragend', () => {
              const q = toLocal(selHome, { lat: mk.getLatLng().lat, lon: mk.getLatLng().lng });
              const next = sh.points.map(x => [x[0], x[1]] as [number, number]);
              next[i] = [Math.round(q.north * 10) / 10, Math.round(q.east * 10) / 10];
              shapeCb.current?.(sh, { kind: 'edit', points: next });
            });
            mk.on('contextmenu', (e: L.LeafletMouseEvent) => {
              L.DomEvent.preventDefault(e.originalEvent);
              shapeCb.current?.(sh, { kind: 'edit', points: sh.points.filter((_, j) => j !== i) });
            });
          }
          mk.addTo(g);
        });

        if (editable && ll.length > 1 && map.current) {
          const sides = closed ? ll.length : ll.length - 1;
          for (let i = 0; i < sides; i++) {
            const a = ll[i];
            const b = ll[(i + 1) % ll.length];
            const pxDist = map.current
              .latLngToContainerPoint(a)
              .distanceTo(map.current.latLngToContainerPoint(b));
            if (pxDist < 64) continue;
            const mid = L.latLng((a[0] + b[0]) / 2, (a[1] + b[1]) / 2);
            const plus = L.marker(mid, {
              draggable: true,
              zIndexOffset: 450,
              icon: L.divIcon({ className: 'fm-plus', html: '+', iconSize: [16, 16], iconAnchor: [8, 8] }),
            });
            plus.bindTooltip('Drag or click to insert corner', { direction: 'top', offset: [0, -8] });
            const insert = (atPt: L.LatLng) => {
              const q = toLocal(selHome, { lat: atPt.lat, lon: atPt.lng });
              const next = sh.points.map(x => [x[0], x[1]] as [number, number]);
              next.splice(i + 1, 0, [Math.round(q.north * 10) / 10, Math.round(q.east * 10) / 10]);
              shapeCb.current?.(sh, { kind: 'edit', points: next });
            };
            plus.on('dragend', () => insert(plus.getLatLng()));
            plus.on('click', () => insert(mid));
            plus.addTo(g);
          }
        }
      }
    });
  }, [routeKey]); // eslint-disable-line react-hooks/exhaustive-deps

  const { Plus, Minus, Layers, Scan, LocateFixed } = Icons;

  return (
    <div className={`fm-root${clickHint ? ' fm-armed' : ''}`}>
      <div ref={el} className="fm-map" />
      {vignette && !compact && <div className="v1-map-vignette" aria-hidden />}

      {/* F5 Floating Glass Map Controls */}
      {!compact && !hideTools && (
        <ToolBar
          float
          vertical
          className={`fm-tools ${toolsClassName}`.trim()}
          style={toolsStyle}
          aria-label="Map controls"
        >
          <Button
            size="sm"
            variant="ghost"
            className="fm-tool-btn"
            onClick={() => map.current?.zoomIn()}
            title="Zoom in"
            aria-label="Zoom in"
          >
            <Plus className="ui-icon" />
          </Button>
          <Button
            size="sm"
            variant="ghost"
            className="fm-tool-btn"
            onClick={() => map.current?.zoomOut()}
            title="Zoom out"
            aria-label="Zoom out"
          >
            <Minus className="ui-icon" />
          </Button>
          <Button
            size="sm"
            variant={!satellite ? 'accent' : 'ghost'}
            className="fm-tool-btn"
            onClick={() => setSatellite(s => !s)}
            title={satellite ? 'Switch to streets map' : 'Switch to satellite imagery'}
            aria-label="Switch map imagery"
          >
            <Layers className="ui-icon" />
          </Button>
          <Button
            size="sm"
            variant="ghost"
            className="fm-tool-btn"
            onClick={fitFleet}
            title="Fit fleet and geofence on screen"
            aria-label="Fit fleet"
          >
            <Scan className="ui-icon" />
          </Button>
          <Button
            size="sm"
            variant={follow ? 'accent' : 'ghost'}
            className="fm-tool-btn"
            onClick={() => setFollow(f => !f)}
            disabled={!selected}
            disabledReason={!selected ? 'Select a drone first' : undefined}
            title={follow ? 'Following selected drone' : 'Keep selected drone centered'}
            aria-label={follow ? 'Following selected drone' : 'Follow selected drone'}
          >
            <LocateFixed className="ui-icon" />
          </Button>
        </ToolBar>
      )}

      {clickHint && <div className="fm-hint">{clickHint}</div>}
    </div>
  );
};

export default FleetMap;
