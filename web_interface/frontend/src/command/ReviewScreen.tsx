// M6 Review Screen:
// - Full-bleed satellite replay map with GPS track from /flights/{id}/raw, photo pins, and amber cursor ring
// - R1 Floating left Flights & jobs rail with drone and date filters
// - R3 Floating top-right Photo & Compliance/Version inspector (460×290)
// - R4 + R5 Floating bottom-right Summary metrics + Job report / FAA CSV / FAA bundle (.zip) + Multi-lane timeline
import React, { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import L from 'leaflet';
import 'leaflet/dist/leaflet.css';
import { api, getKey } from '../api/fleet';
import {
  Button,
  Card,
  EmptyState,
  Glass,
  Icons,
  Metric,
  Section,
  SelectField,
  SemanticState,
  StatusBadge,
  ToolBar,
} from '../components/ui';
import type { FlightReport } from './FlightReports';
import type { FenceInfo } from './GeofenceAdmin';
import type { Job } from './apps/registry';
import type { PluginInfo } from './apps/external';

interface RawSample {
  t: number;
  latitude?: number;
  longitude?: number;
  agl?: number;
  nav_state?: string;
  failsafe_reasons?: string[];
}

interface JobPhoto {
  n: number;
  time?: string;
  tsSec?: number;
  lat?: number;
  lon?: number;
  plugin: string;
  reportId: string;
}

type DateRangeFilter = 'all' | '24h' | '7d' | '30d';
type LaneFilter = 'all' | 'safety' | 'people' | 'plugins' | 'link';

async function downloadFlightAsset(path: string, filename: string) {
  const headers: Record<string, string> = {};
  const key = getKey();
  if (key) headers.Authorization = 'Bearer ' + key;
  const res = await fetch('/api/v1' + path, { headers });
  if (!res.ok) return;
  const blob = await res.blob();
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}

async function fetchAuthBlobUrl(path: string): Promise<string> {
  const headers: Record<string, string> = {};
  const key = getKey();
  if (key) headers.Authorization = 'Bearer ' + key;
  const res = await fetch('/api/v1' + path, { headers });
  if (!res.ok) throw new Error(res.statusText);
  return URL.createObjectURL(await res.blob());
}

const formatDuration = (sec: number) => {
  const s = Math.max(0, Math.round(sec));
  if (s < 60) return `${s} s`;
  const m = Math.floor(s / 60);
  const rem = s % 60;
  return `${m} min ${String(rem).padStart(2, '0')} s`;
};

const formatDateShort = (iso: string) => {
  const d = new Date(iso);
  if (isNaN(d.getTime())) return iso;
  const now = new Date();
  const sameDay =
    d.getFullYear() === now.getFullYear() &&
    d.getMonth() === now.getMonth() &&
    d.getDate() === now.getDate();
  const time = d.toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', hour12: false });
  if (sameDay) return `Today ${time}`;
  const day = d.toLocaleDateString([], { month: 'short', day: 'numeric' });
  return `${day} ${time}`;
};

const clockSec = (iso: string) => {
  const d = new Date(iso);
  return isNaN(d.getTime()) ? iso : d.toLocaleTimeString([], { hour12: false });
};

const verdictBadge = (verdict: string): { state: SemanticState; label: string } => {
  if (verdict === 'NOMINAL') return { state: 'ok', label: 'OK' };
  if (verdict === 'WARNING') return { state: 'warn', label: 'WARN' };
  return { state: 'crit', label: 'ANOMALY' };
};

interface ReviewScreenProps {
  droneNames: string[];
  plugins: PluginInfo[];
  fenceInfo?: FenceInfo | null;
  initialFlightId?: string | null;
  onNotify: (msg: string, ok: boolean) => void;
}

const ReviewScreen: React.FC<ReviewScreenProps> = ({
  droneNames,
  plugins,
  fenceInfo,
  initialFlightId,
  onNotify,
}) => {
  const [droneFilter, setDroneFilter] = useState<string>('all');
  const [dateFilter, setDateFilter] = useState<DateRangeFilter>('all');
  const [laneFilter, setLaneFilter] = useState<LaneFilter>('all');

  const [flights, setFlights] = useState<FlightReport[]>([]);
  const [jobsHistory, setJobsHistory] = useState<Job[]>([]);
  const [selectedId, setSelectedId] = useState<string>(initialFlightId || '');
  const [detailCache, setDetailCache] = useState<Record<string, FlightReport>>({});
  const [samplesCache, setSamplesCache] = useState<Record<string, RawSample[]>>({});
  const [photosCache, setPhotosCache] = useState<Record<string, JobPhoto[]>>({});

  const [cursorSec, setCursorSec] = useState<number>(0);
  const [playing, setPlaying] = useState(false);
  const [speedMult, setSpeedMult] = useState<1 | 2 | 4>(1);
  const [inspectorTab, setInspectorTab] = useState<'media' | 'findings'>('media');
  const [photoSrc, setPhotoSrc] = useState<string>('');

  const {
    Camera,
    ChevronLeft,
    ChevronRight,
    FileText,
    FileSpreadsheet,
    Download,
    Play,
    Pause,
    Plus,
    Minus,
    Scan,
  } = Icons;

  const initialFlightIdRef = useRef(initialFlightId);
  initialFlightIdRef.current = initialFlightId;

  // Load flight list + job history
  useEffect(() => {
    let alive = true;
    const load = () => {
      api<FlightReport[]>('GET', '/flights?limit=100')
        .then(res => {
          if (!alive) return;
          const list = res || [];
          setFlights(list);
          if (list.length) {
            setSelectedId(prev => {
              if (prev) return prev;
              const initId = initialFlightIdRef.current;
              return initId && list.some(x => x.id === initId) ? initId : list[0].id;
            });
          }
        })
        .catch(() => {});
      api<Job[]>('GET', '/jobs?limit=100')
        .then(js => alive && setJobsHistory(js || []))
        .catch(() => {});
    };
    load();
    const t = setInterval(load, 6000);
    return () => {
      alive = false;
      clearInterval(t);
    };
  }, []);

  const allKnownDrones = useMemo(() => {
    const s = new Set<string>(droneNames);
    flights.forEach(f => s.add(f.drone));
    jobsHistory.forEach(j => s.add(j.drone));
    return Array.from(s).sort();
  }, [droneNames, flights, jobsHistory]);

  const filteredFlights = useMemo(() => {
    const now = Date.now();
    const maxAgeMs =
      dateFilter === '24h'
        ? 86400 * 1000
        : dateFilter === '7d'
        ? 7 * 86400 * 1000
        : dateFilter === '30d'
        ? 30 * 86400 * 1000
        : null;

    return flights.filter(f => {
      if (droneFilter !== 'all' && f.drone !== droneFilter) return false;
      if (maxAgeMs != null) {
        const ts = Date.parse(f.start_iso);
        if (isFinite(ts) && now - ts > maxAgeMs) return false;
      }
      return true;
    });
  }, [flights, droneFilter, dateFilter]);

  useEffect(() => {
    if (filteredFlights.length && !filteredFlights.some(f => f.id === selectedId)) {
      setSelectedId(filteredFlights[0].id);
    }
  }, [filteredFlights, selectedId]);

  const matchJobForFlight = (f: FlightReport | undefined): Job | null => {
    if (!f) return null;
    const f0 = Date.parse(f.start_iso);
    const f1 = Date.parse(f.end_iso);
    if (!isFinite(f0) || !isFinite(f1)) return null;
    return (
      jobsHistory.find(j => {
        if (j.drone !== f.drone) return false;
        const j0 = Date.parse(j.started);
        const j1 = j.ended ? Date.parse(j.ended) : j0 + 600000;
        return isFinite(j0) && j0 <= f1 + 15000 && f0 <= j1 + 15000;
      }) || null
    );
  };

  // Load selected flight full report + raw JSONL samples
  useEffect(() => {
    if (!selectedId) return;
    setPlaying(false);
    setCursorSec(0);

    if (!detailCache[selectedId]) {
      api<FlightReport>('GET', `/flights/${encodeURIComponent(selectedId)}`)
        .then(rep => setDetailCache(prev => ({ ...prev, [selectedId]: rep })))
        .catch(() => {});
    }

    if (!samplesCache[selectedId]) {
      const headers: Record<string, string> = {};
      const key = getKey();
      if (key) headers.Authorization = 'Bearer ' + key;
      fetch(`/api/v1/flights/${encodeURIComponent(selectedId)}/raw`, { headers })
        .then(r => (r.ok ? r.text() : ''))
        .then(text => {
          const parsed: RawSample[] = [];
          text.split('\n').forEach(line => {
            const s = line.trim();
            if (!s) return;
            try {
              const obj = JSON.parse(s);
              if (typeof obj.t === 'number') parsed.push(obj);
            } catch {
              /* skip malformed line */
            }
          });
          setSamplesCache(prev => ({ ...prev, [selectedId]: parsed }));
        })
        .catch(() => {});
    }
  }, [selectedId]); // eslint-disable-line react-hooks/exhaustive-deps

  const currentSummary = filteredFlights.find(f => f.id === selectedId);
  const full: FlightReport | undefined = detailCache[selectedId] || currentSummary;
  const rawSamples: RawSample[] = samplesCache[selectedId] || [];
  const matchedJob = useMemo(() => matchJobForFlight(full), [full, jobsHistory]); // eslint-disable-line react-hooks/exhaustive-deps

  // Load matched job's photos if Inspect or Patrol
  useEffect(() => {
    if (!selectedId || !matchedJob || !full || photosCache[selectedId]) return;
    const rid = matchedJob.links?.report || matchedJob.id;
    const fStartSec = Date.parse(full.start_iso) / 1000;
    if (matchedJob.plugin === 'inspect') {
      api<Array<{ id: string; photos?: any[] }>>(
        'GET',
        `/plugins/inspect/reports?drone=${encodeURIComponent(full.drone)}&limit=20`
      )
        .then(list => {
          const rep = (list || []).find(r => r.id === rid);
          const shots: JobPhoto[] = (rep?.photos || []).map((p: any) => ({
            n: p.n,
            time: p.time,
            tsSec: p.time && isFinite(Date.parse(p.time)) ? Math.max(0, Date.parse(p.time) / 1000 - fStartSec) : undefined,
            lat: p.lat,
            lon: p.lon,
            plugin: 'inspect',
            reportId: rep!.id,
          }));
          setPhotosCache(prev => ({ ...prev, [selectedId]: shots }));
        })
        .catch(() => {});
    } else if (matchedJob.plugin === 'patrol') {
      api<{ id: string; points?: any[] }>('GET', `/plugins/patrol/reports/${encodeURIComponent(rid)}`)
        .then(rep => {
          const shots: JobPhoto[] = (rep?.points || [])
            .filter((p: any) => p.photo)
            .map((p: any) => ({
              n: p.n,
              time: p.time,
              tsSec: p.time && isFinite(Date.parse(p.time)) ? Math.max(0, Date.parse(p.time) / 1000 - fStartSec) : undefined,
              lat: p.lat,
              lon: p.lon,
              plugin: 'patrol',
              reportId: rep.id,
            }));
          setPhotosCache(prev => ({ ...prev, [selectedId]: shots }));
        })
        .catch(() => {});
    }
  }, [selectedId, matchedJob, full, photosCache]);

  const photos: JobPhoto[] = photosCache[selectedId] || [];
  const durationSec = Math.max(1, full?.duration_s || 1);

  // Playback timer
  useEffect(() => {
    if (!playing) return;
    const dt = 0.2;
    const timer = setInterval(() => {
      setCursorSec(prev => {
        const next = prev + dt * speedMult;
        if (next >= durationSec) {
          setPlaying(false);
          return durationSec;
        }
        return next;
      });
    }, 200);
    return () => clearInterval(timer);
  }, [playing, speedMult, durationSec]);

  // Photo nearest to cursorSec
  const activePhotoIdx = useMemo(() => {
    if (!photos.length) return -1;
    let bestIdx = 0;
    let bestDist = Infinity;
    photos.forEach((p, idx) => {
      const t = p.tsSec ?? ((idx + 1) / (photos.length + 1)) * durationSec;
      const dist = Math.abs(t - cursorSec);
      if (dist < bestDist) {
        bestDist = dist;
        bestIdx = idx;
      }
    });
    return bestIdx;
  }, [photos, cursorSec, durationSec]);

  const activePhoto: JobPhoto | null = activePhotoIdx >= 0 ? photos[activePhotoIdx] : null;

  const stepPhoto = (delta: -1 | 1) => {
    if (!photos.length) return;
    const nextIdx = Math.max(0, Math.min(photos.length - 1, activePhotoIdx + delta));
    const target = photos[nextIdx];
    const t = target.tsSec ?? ((nextIdx + 1) / (photos.length + 1)) * durationSec;
    setCursorSec(t);
    setInspectorTab('media');
  };

  useEffect(() => {
    if (!activePhoto) {
      setPhotoSrc('');
      return;
    }
    let alive = true;
    let revoke = '';
    fetchAuthBlobUrl(
      `/plugins/${activePhoto.plugin}/reports/${encodeURIComponent(activePhoto.reportId)}/photos/${activePhoto.n}.jpg`
    )
      .then(url => {
        if (!alive) {
          URL.revokeObjectURL(url);
          return;
        }
        revoke = url;
        setPhotoSrc(url);
      })
      .catch(() => alive && setPhotoSrc(''));
    return () => {
      alive = false;
      if (revoke) URL.revokeObjectURL(revoke);
    };
  }, [activePhoto?.plugin, activePhoto?.reportId, activePhoto?.n]); // eslint-disable-line react-hooks/exhaustive-deps

  // ---- R2 Full-bleed Replay Leaflet Map ----
  const mapEl = useRef<HTMLDivElement>(null);
  const mapRef = useRef<L.Map | null>(null);
  const trackGroupRef = useRef<L.LayerGroup | null>(null);
  const cursorMarkerRef = useRef<L.CircleMarker | null>(null);

  useEffect(() => {
    if (!mapEl.current || mapRef.current) return;
    const m = L.map(mapEl.current, { zoomControl: false, attributionControl: false }).setView([37.4122, -121.9989], 18);
    L.tileLayer(
      'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}',
      { maxZoom: 21, maxNativeZoom: 19 }
    ).addTo(m);
    trackGroupRef.current = L.layerGroup().addTo(m);
    mapRef.current = m;
    const ro = new ResizeObserver(() => m.invalidateSize());
    ro.observe(mapEl.current);
    return () => {
      ro.disconnect();
      m.remove();
      mapRef.current = null;
    };
  }, []);

  const gpsSamples = useMemo(() => {
    if (!rawSamples.length) return [];
    const t0 = rawSamples[0].t;
    return rawSamples
      .filter(s => s.latitude != null && s.longitude != null && (s.latitude !== 0 || s.longitude !== 0))
      .map(s => ({
        relSec: Math.max(0, s.t - t0),
        lat: s.latitude!,
        lon: s.longitude!,
      }));
  }, [rawSamples]);

  const fitTrack = useCallback(() => {
    const m = mapRef.current;
    if (!m) return;
    const pts: L.LatLngExpression[] = gpsSamples.map(s => [s.lat, s.lon]);
    photos.forEach(p => {
      if (p.lat != null && p.lon != null) pts.push([p.lat, p.lon]);
    });
    if (pts.length > 0) {
      m.fitBounds(L.latLngBounds(pts).pad(0.32), { maxZoom: 18 });
    }
  }, [gpsSamples, photos]);

  useEffect(() => {
    const m = mapRef.current;
    const g = trackGroupRef.current;
    if (!m || !g) return;
    g.clearLayers();
    cursorMarkerRef.current = null;

    const bounds: L.LatLngExpression[] = [];
    if (gpsSamples.length > 1) {
      const latlngs: L.LatLngExpression[] = gpsSamples.map(s => [s.lat, s.lon]);
      L.polyline(latlngs, { color: 'var(--accent)', weight: 4 }).addTo(g);
      latlngs.forEach(p => bounds.push(p));
    }

    photos.forEach((p, idx) => {
      if (p.lat != null && p.lon != null) {
        const mk = L.circleMarker([p.lat, p.lon], {
          radius: 6,
          color: 'var(--text-primary)',
          weight: 2,
          fillColor: 'var(--status-ok-solid)',
          fillOpacity: 1,
        });
        mk.bindTooltip(`Photo ${p.n}`, { direction: 'top' });
        mk.on('click', () => {
          const targetT = p.tsSec ?? ((idx + 1) / (photos.length + 1)) * durationSec;
          setCursorSec(targetT);
          setInspectorTab('media');
        });
        mk.addTo(g);
        bounds.push([p.lat, p.lon]);
      }
    });

    if (gpsSamples.length > 0) {
      cursorMarkerRef.current = L.circleMarker([gpsSamples[0].lat, gpsSamples[0].lon], {
        radius: 9,
        color: 'var(--status-warn-solid)',
        weight: 3,
        fillColor: 'var(--status-warn-solid)',
        fillOpacity: 0.2,
      }).addTo(g);
    }

    if (bounds.length > 0) {
      m.fitBounds(L.latLngBounds(bounds).pad(0.32), { maxZoom: 18 });
    }
  }, [gpsSamples, photos, durationSec]);

  useEffect(() => {
    const cm = cursorMarkerRef.current;
    if (!cm || !gpsSamples.length) return;
    let best = gpsSamples[0];
    for (const s of gpsSamples) {
      if (s.relSec <= cursorSec) best = s;
      else break;
    }
    cm.setLatLng([best.lat, best.lon]);
  }, [cursorSec, gpsSamples]);

  const openJobReport = async (j: Job) => {
    const rid = j.links?.report || j.id;
    const href = `/api/v1/plugins/${encodeURIComponent(j.plugin)}/reports/${encodeURIComponent(rid)}/report.html?download=1`;
    const win = window.open('', '_blank');
    const headers: Record<string, string> = {};
    const key = getKey();
    if (key) headers.Authorization = 'Bearer ' + key;
    try {
      const res = await fetch(href, { headers });
      if (!res.ok) {
        win?.close();
        onNotify(`No HTML report available (${res.status})`, false);
        return;
      }
      const html = await res.text();
      const url = URL.createObjectURL(new Blob([html], { type: 'text/html;charset=utf-8' }));
      if (win) win.location.href = url;
      else window.open(url, '_blank');
      setTimeout(() => URL.revokeObjectURL(url), 60000);
    } catch (e: any) {
      win?.close();
      onNotify(String(e?.message || e), false);
    }
  };

  // ---- R5 Timeline Lanes Calculation ----
  const timelineData = useMemo(() => {
    if (!full) return null;
    const startMs = Date.parse(full.start_iso);
    const pctAt = (sec: number) => Math.max(0, Math.min(94, (sec / durationSec) * 100));

    const peopleEvents: Array<{ pct: number; label: string }> = [];
    const pluginEvents: Array<{ pct: number; label: string }> = [];
    const alertEvents: Array<{ pct: number; label: string; state: SemanticState }> = [];
    let takeoverCount = 0;

    const systemOps = new Set(['px4', 'fleet-api', 'traffic', 'detector', 'system']);

    (full.events || []).forEach(ev => {
      const evMs = Date.parse(ev.time);
      const relSec = isFinite(evMs) && isFinite(startMs) ? Math.max(0, (evMs - startMs) / 1000) : 0;
      const pct = pctAt(relSec);
      const op = ev.operator || '';
      const isPlug = plugins.some(p => p.operator === op || p.id === op) || ev.command.startsWith('job_');

      if (ev.command === 'take_control' && ev.message?.includes('took over')) {
        takeoverCount += 1;
      }

      if (
        ['traffic_alert', 'traffic_avoidance_triggered', 'traffic_avoidance_failed', 'landing_zone_occupied'].includes(
          ev.command
        ) ||
        ev.ok === false
      ) {
        alertEvents.push({
          pct,
          label: ev.message || ev.command,
          state: ev.ok === false ? 'crit' : 'warn',
        });
      } else if (isPlug) {
        const label = `${op}: ${ev.command.replace(/_/g, ' ')}`;
        const prev = pluginEvents[pluginEvents.length - 1];
        if (!prev || pct - prev.pct >= 15) {
          pluginEvents.push({ pct, label });
        }
      } else if (!systemOps.has(op.toLowerCase())) {
        const label = `${op}: ${ev.command.replace(/_/g, ' ')}`;
        const prev = peopleEvents[peopleEvents.length - 1];
        if (!prev || pct - prev.pct >= 14) {
          peopleEvents.push({ pct, label });
        }
      }
    });

    const modeTransitions: Array<{ pct: number; mode: string; state: SemanticState }> = [];
    const series = full.series || [];
    let lastMode = '';
    series.forEach(pt => {
      const m = (pt.mode || '').replace(/^AUTO_/, '');
      if (m && m !== 'UNKNOWN' && m !== lastMode) {
        lastMode = m;
        const st: SemanticState =
          m.includes('RTL') || m.includes('RETURN')
            ? 'warn'
            : m.includes('LAND') || m.includes('TAKEOFF')
            ? 'stale'
            : 'info';
        modeTransitions.push({ pct: pctAt(pt.t), mode: m, state: st });
      }
    });

    if (full.failsafes?.triggered) {
      alertEvents.push({
        pct: 50,
        label: `Failsafe: ${full.failsafes.reasons.join(', ')}`,
        state: 'warn',
      });
    }

    const maxY = Math.max(...series.map(p => p.agl ?? 0), full.altitude.commanded_agl_m || 0, 5) * 1.15;
    const altPts = series.map(
      p => `${((p.t / durationSec) * 1000).toFixed(1)},${(28 - (Math.max(0, p.agl ?? 0) / maxY) * 22).toFixed(1)}`
    );
    const altPath =
      altPts.length > 1
        ? `M 0,28 L ${altPts.join(' L ')} L 1000,28 Z`
        : '';
    const altStroke = altPts.join(' ');

    const compactPins = <T extends { pct: number; label: string }>(arr: T[]): T[] => {
      const out: Array<T & { count?: number }> = [];
      arr.forEach(item => {
        const prev = out[out.length - 1];
        if (prev && Math.abs(item.pct - prev.pct) < 13) {
          prev.count = (prev.count || 1) + 1;
          prev.label = `${prev.label.replace(/ ×\d+$/, '')} ×${prev.count}`;
        } else {
          out.push({ ...item });
        }
      });
      return out;
    };

    return {
      peopleEvents: compactPins(peopleEvents),
      pluginEvents: compactPins(pluginEvents),
      modeTransitions: compactPins(modeTransitions.map(m => ({ ...m, label: m.mode }))).map(m => ({
        pct: m.pct,
        mode: m.label,
        state: m.state,
      })),
      alertEvents: compactPins(alertEvents),
      takeoverCount,
      altPath,
      altStroke,
    };
  }, [full, durationSec, plugins]);

  const scrubTimeline = (e: React.MouseEvent<HTMLDivElement>) => {
    const rect = e.currentTarget.getBoundingClientRect();
    const labelW = 110;
    const x = e.clientX - rect.left - labelW;
    const trackW = Math.max(1, rect.width - labelW);
    const ratio = Math.max(0, Math.min(1, x / trackW));
    setCursorSec(ratio * durationSec);
  };

  const pinPosStyle = (pct: number): React.CSSProperties =>
    pct > 80 ? { right: `${Math.max(0, 100 - pct)}%` } : { left: `${pct}%` };

  const cursorTimeIso = full
    ? new Date(Date.parse(full.start_iso) + cursorSec * 1000).toISOString()
    : '';

  const px4LogId =
    full?.recording?.px4_log_id ?? full?.version?.px4_log_id ?? full?.px4_log_id ?? null;
  const ulogStatus =
    full?.recording?.px4_ulog_status ?? full?.version?.px4_ulog_status ?? full?.px4_ulog_status ?? null;
  const ulogWarnFinding = (full?.findings || []).find(f => f.code === 'px4_ulog_status_warning');
  const ulogWarningText =
    full?.recording?.px4_ulog_status_warning ||
    full?.version?.px4_ulog_status_warning ||
    full?.px4_ulog_status_warning ||
    ulogWarnFinding?.title ||
    null;

  const dateBadgeLabel =
    dateFilter === '24h' ? '24h' : dateFilter === '7d' ? '7 days' : dateFilter === '30d' ? '30 days' : `${filteredFlights.length}`;

  return (
    <div className="v1-screen">
      {/* Full-bleed Replay Satellite Map */}
      <div className="fm-root">
        <div ref={mapEl} className="fm-map" />
        <div className="v1-map-vignette" aria-hidden />
        <ToolBar float vertical className="fm-tools fm-tools--review" aria-label="Replay map controls">
          <Button
            size="sm"
            variant="ghost"
            className="fm-tool-btn"
            onClick={() => mapRef.current?.zoomIn()}
            title="Zoom in"
            aria-label="Zoom in"
          >
            <Plus className="ui-icon" />
          </Button>
          <Button
            size="sm"
            variant="ghost"
            className="fm-tool-btn"
            onClick={() => mapRef.current?.zoomOut()}
            title="Zoom out"
            aria-label="Zoom out"
          >
            <Minus className="ui-icon" />
          </Button>
          <Button
            size="sm"
            variant="ghost"
            className="fm-tool-btn"
            onClick={fitTrack}
            title="Fit flight track"
            aria-label="Fit flight track"
          >
            <Scan className="ui-icon" />
          </Button>
        </ToolBar>
      </div>

      {/* R1: Left Floating Flights & Jobs Rail */}
      <Glass float role="region" aria-label="Flights and Jobs" className="v1-review-rail">
        <div className="v1-rail-head">
          <Section className="v1-rail-heading">Flights and jobs</Section>
          <span className="v1-muted mono">{dateBadgeLabel}</span>
        </div>

        <div className="v1-review-filters">
          <SelectField
            value={droneFilter}
            onChange={e => setDroneFilter(e.target.value)}
            aria-label="Filter by drone"
          >
            <option value="all">All drones</option>
            {allKnownDrones.map(n => (
              <option key={n} value={n}>
                {n}
              </option>
            ))}
          </SelectField>

          <SelectField
            value={dateFilter}
            onChange={e => setDateFilter(e.target.value as DateRangeFilter)}
            aria-label="Filter by date"
          >
            <option value="all">All dates</option>
            <option value="24h">Last 24h</option>
            <option value="7d">Last 7 days</option>
            <option value="30d">Last 30 days</option>
          </SelectField>
        </div>

        <div className="v1-rail-scroll">
          {filteredFlights.map(item => {
            const vb = verdictBadge(item.verdict);
            const mj = matchJobForFlight(item);
            const active = item.id === selectedId;
            return (
              <Card
                key={item.id}
                selected={active}
                onClick={() => setSelectedId(item.id)}
                title={formatDateShort(item.start_iso)}
                status={<StatusBadge state={vb.state} label={vb.label} />}
                sub={
                  <>
                    {item.drone} ·{' '}
                    {mj ? `${mj.plugin}${mj.args?.title ? ` · ${mj.args.title}` : ''}` : item.headline}
                  </>
                }
              />
            );
          })}

          {!filteredFlights.length && (
            <EmptyState
              title="No flight logs found"
              detail="Flights are recorded automatically from ARM to DISARM."
            />
          )}
        </div>
      </Glass>

      {/* R3: Top-Right Floating Photo & Compliance Panel (460×290) */}
      {full && (
        <Glass float role="region" aria-label="Flight Media and Findings" className="v1-review-media">
          {inspectorTab === 'media' ? (
            <div className="v1-review-photo-stage">
              {photos.length > 0 && activePhoto ? (
                photoSrc ? (
                  <img src={photoSrc} alt={`Photo ${activePhoto.n}`} className="v1-review-photo-img" />
                ) : (
                  <div className="v1-muted">
                    Loading photo <span className="mono">{activePhoto.n}</span>…
                  </div>
                )
              ) : (
                <EmptyState
                  title="No mission photos recorded"
                  detail="Open Findings to inspect post-flight FAA & PX4 compliance checks."
                />
              )}

              <div className="cc-camera-hud-left">
                <span className="cc-camera-tag">
                  <Camera className="ui-icon--sm" />
                  {activePhoto ? (
                    <>
                      Photo <span className="mono">{activePhoto.n}</span> of <span className="mono">{photos.length}</span>
                      {activePhoto.time && (
                        <>
                          {' · '}
                          <span className="mono">{clockSec(activePhoto.time)}</span>
                        </>
                      )}
                    </>
                  ) : (
                    <>
                      Photos <span className="mono">—</span>
                    </>
                  )}
                </span>
              </div>

              <div className="cc-camera-hud-right">
                <button
                  type="button"
                  className="cc-camera-tag v1-tag-btn"
                  onClick={() => setInspectorTab('findings')}
                >
                  Findings (<span className="mono">{full.findings?.length || 0}</span>)
                </button>
              </div>

              {photos.length > 1 && (
                <div className="v1-review-photo-nav">
                  <button
                    type="button"
                    className="cc-camera-icon-btn"
                    onClick={() => stepPhoto(-1)}
                    disabled={activePhotoIdx <= 0}
                    aria-label="Previous photo"
                  >
                    <ChevronLeft className="ui-icon--sm" />
                  </button>
                  <button
                    type="button"
                    className="cc-camera-icon-btn"
                    onClick={() => stepPhoto(1)}
                    disabled={activePhotoIdx >= photos.length - 1}
                    aria-label="Next photo"
                  >
                    <ChevronRight className="ui-icon--sm" />
                  </button>
                </div>
              )}
            </div>
          ) : (
            <div className="v1-review-findings-pane">
              <div className="v1-review-findings-head">
                <Section className="v1-rail-heading">Compliance &amp; stamp</Section>
                <button
                  type="button"
                  className="v1-filter-btn is-active"
                  onClick={() => setInspectorTab('media')}
                >
                  Media (<span className="mono">{photos.length || '—'}</span>)
                </button>
              </div>

              <div className="v1-review-findings-body">
                {(full.version || full.recording || px4LogId != null || ulogStatus != null || ulogWarningText) && (
                  <div className="v1-version-box mono">
                    <div>
                      <b>Flight {full.id}</b> · SHA {full.version?.git_sha || '—'}
                      {full.version?.drone_core_git_sha ? ` · core ${full.version.drone_core_git_sha}` : ''}
                    </div>
                    <div>
                      Fence {full.version?.geofence_onboard_hash || '—'} · PX4 params{' '}
                      {full.version?.px4_params_sha256 || '—'}
                      {(full.recording?.onboard_backfilled || full.version?.onboard_backfilled) && (
                        <>
                          {' '}
                          · <StatusBadge state="info" label="BACKFILLED" />
                        </>
                      )}
                    </div>
                    <div>
                      PX4 log {px4LogId != null && px4LogId !== '' ? String(px4LogId) : '—'} · ULog{' '}
                      {ulogStatus || ulogWarningText ? (
                        <>
                          <StatusBadge
                            state={ulogStatus === 'ok' && !ulogWarningText ? 'ok' : 'warn'}
                            label={(ulogStatus || 'WARN').toUpperCase()}
                          />
                          {ulogWarningText ? ` · ${ulogWarningText}` : ''}
                        </>
                      ) : (
                        '—'
                      )}
                    </div>
                  </div>
                )}

                {(full.findings || []).map((fd, idx) => {
                  const st: SemanticState =
                    fd.severity === 'OK'
                      ? 'ok'
                      : fd.severity === 'CRITICAL'
                      ? 'crit'
                      : fd.severity === 'INFO'
                      ? 'info'
                      : 'warn';
                  return (
                    <div key={idx} className="v1-finding-card">
                      <div className="v1-finding-head">
                        <StatusBadge state={st} label={fd.severity} />
                        <strong>{fd.subsystem}</strong>
                      </div>
                      <div>{fd.title}</div>
                      <div className="v1-muted">{fd.detail}</div>
                    </div>
                  );
                })}
              </div>
            </div>
          )}
        </Glass>
      )}

      {/* R4 + R5: Bottom-Right Floating Summary & Scrubbable Multi-Lane Timeline */}
      <Glass float role="region" aria-label="Flight Summary and Timeline" className="v1-review-bottom">
        {!full ? (
          <EmptyState
            title="Select a flight to review"
            detail="Flight tracks, timeline events, compliance findings, and FAA bundles appear here."
          />
        ) : (
          <>
            <div className="v1-review-summary-row">
              <div className="v1-review-metrics">
                <Metric label="Duration" value={formatDuration(full.duration_s)} />
                <Metric
                  label="Max altitude"
                  value={full.altitude.effective_peak_agl_m != null ? `${full.altitude.effective_peak_agl_m} m` : '—'}
                />
                <Metric
                  label="Photos"
                  value={photos.length > 0 ? `${photos.length} of ${photos.length}` : '—'}
                />
                <Metric label="Alerts" value={timelineData?.alertEvents.length ?? 0} />
                <Metric label="Takeovers" value={timelineData?.takeoverCount ?? 0} />
                <Metric
                  label="PX4 log"
                  value={px4LogId != null && px4LogId !== '' ? String(px4LogId) : '—'}
                />
                <Metric
                  label="ULog"
                  mono={false}
                  value={
                    ulogStatus || ulogWarningText ? (
                      <>
                        <StatusBadge
                          state={ulogStatus === 'ok' && !ulogWarningText ? 'ok' : 'warn'}
                          label={(ulogStatus || 'WARN').toUpperCase()}
                          mono
                        />
                        {ulogWarningText ? <span className="v1-muted"> · {ulogWarningText}</span> : null}
                      </>
                    ) : (
                      <span className="mono">—</span>
                    )
                  }
                />
                <Metric
                  label="Pilot"
                  mono={false}
                  value={
                    <>
                      {full.operator}
                      {matchedJob ? ` · ${matchedJob.operator} started ${matchedJob.plugin}` : ''}
                    </>
                  }
                />
              </div>

              <div className="v1-review-downloads">
                <Button
                  size="sm"
                  disabled={!matchedJob?.links?.report}
                  disabledReason={!matchedJob?.links?.report ? 'No plugin job report linked to this flight' : undefined}
                  onClick={() => matchedJob && openJobReport(matchedJob)}
                >
                  <FileText className="ui-icon--sm" />
                  Job report
                </Button>
                <Button
                  size="sm"
                  onClick={() =>
                    downloadFlightAsset(`/flights/${encodeURIComponent(full.id)}/csv`, `${full.id}.csv`)
                  }
                >
                  <FileSpreadsheet className="ui-icon--sm" />
                  FAA CSV
                </Button>
                <Button
                  size="sm"
                  variant="accent"
                  data-testid="faa-bundle"
                  onClick={() =>
                    downloadFlightAsset(`/flights/${encodeURIComponent(full.id)}/bundle.zip`, `${full.id}.bundle.zip`)
                  }
                >
                  <Download className="ui-icon--sm" />
                  FAA bundle (.zip)
                </Button>
              </div>
            </div>

            <div className="v1-lanes-wrap" onClick={scrubTimeline}>
              {/* Altitude lane */}
              <div className="v1-lane-row">
                <span className="v1-lane-label">Altitude</span>
                <div className="v1-lane-track">
                  {timelineData?.altStroke && (
                    <svg viewBox="0 0 1000 30" preserveAspectRatio="none" className="v1-lane-svg">
                      {timelineData.altPath && (
                        <path d={timelineData.altPath} fill="var(--accent-subtle)" />
                      )}
                      <polyline
                        fill="none"
                        stroke="var(--accent)"
                        strokeWidth="1.5"
                        vectorEffect="non-scaling-stroke"
                        points={timelineData.altStroke}
                      />
                    </svg>
                  )}
                </div>
              </div>

              {/* People commands lane */}
              {(laneFilter === 'all' || laneFilter === 'people') && (
                <div className="v1-lane-row">
                  <span className="v1-lane-label">People</span>
                  <div className="v1-lane-track">
                    {timelineData?.peopleEvents.length ? (
                      timelineData.peopleEvents.map((ev, i) => (
                        <span key={i} className="v1-lane-pin" style={pinPosStyle(ev.pct)}>
                          <StatusBadge state="info" label={ev.label} />
                        </span>
                      ))
                    ) : (
                      <span className="v1-muted mono">—</span>
                    )}
                  </div>
                </div>
              )}

              {/* AI / Plugins lane */}
              {(laneFilter === 'all' || laneFilter === 'plugins') && (
                <div className="v1-lane-row">
                  <span className="v1-lane-label">AI / plugins</span>
                  <div className="v1-lane-track">
                    {timelineData?.pluginEvents.length ? (
                      timelineData.pluginEvents.map((ev, i) => (
                        <span key={i} className="v1-lane-pin" style={pinPosStyle(ev.pct)}>
                          <StatusBadge state="ai" label={ev.label} />
                        </span>
                      ))
                    ) : (
                      <span className="v1-muted mono">—</span>
                    )}
                  </div>
                </div>
              )}

              {/* Mode transitions lane */}
              {(laneFilter === 'all' || laneFilter === 'safety') && (
                <div className="v1-lane-row">
                  <span className="v1-lane-label">Mode</span>
                  <div className="v1-lane-track">
                    {timelineData?.modeTransitions.length ? (
                      timelineData.modeTransitions.map((m, i) => (
                        <span key={i} className="v1-lane-pin" style={pinPosStyle(m.pct)}>
                          <StatusBadge state={m.state} label={m.mode} />
                        </span>
                      ))
                    ) : (
                      <span className="v1-muted mono">—</span>
                    )}
                  </div>
                </div>
              )}

              {/* Photos lane */}
              {laneFilter === 'all' && (
                <div className="v1-lane-row">
                  <span className="v1-lane-label">Photos</span>
                  <div className="v1-lane-track">
                    {photos.length > 0 ? (
                      photos.map((p, idx) => {
                        const t = p.tsSec ?? ((idx + 1) / (photos.length + 1)) * durationSec;
                        const pct = Math.max(0, Math.min(96, (t / durationSec) * 100));
                        const isCur = idx === activePhotoIdx;
                        return (
                          <span
                            key={p.n}
                            className={`v1-photo-tick${isCur ? ' is-active' : ''}`}
                            style={{ left: `${pct}%` }}
                            title={`Photo ${p.n}`}
                          />
                        );
                      })
                    ) : (
                      <span className="v1-muted mono">—</span>
                    )}
                  </div>
                </div>
              )}

              {/* Alerts lane (shown when alerts exist or safety filter selected) */}
              {(laneFilter === 'safety' || (timelineData?.alertEvents.length ?? 0) > 0) && (
                <div className="v1-lane-row">
                  <span className="v1-lane-label">Alerts</span>
                  <div className="v1-lane-track">
                    {timelineData?.alertEvents.length ? (
                      timelineData.alertEvents.map((a, i) => (
                        <span key={i} className="v1-lane-pin" style={pinPosStyle(a.pct)}>
                          <StatusBadge state={a.state} label={a.label} />
                        </span>
                      ))
                    ) : (
                      <StatusBadge state="stale" label="NONE" />
                    )}
                  </div>
                </div>
              )}

              {/* Link / video lane */}
              {(laneFilter === 'all' || laneFilter === 'link') && (
                <div className="v1-lane-row">
                  <span className="v1-lane-label">Link / video</span>
                  <div className="v1-lane-track">
                    {full.recording?.onboard_backfilled ? (
                      <StatusBadge
                        state="warn"
                        label={`BACKFILLED (${full.recording.backfilled_samples || 0}) · VIDEO —`}
                      />
                    ) : (full.failsafes?.reasons || []).includes('gcs_connection_lost') ? (
                      <StatusBadge state="crit" label="GCS LINK LOST · VIDEO —" />
                    ) : (
                      <span className="v1-link-bar" title="Telemetry nominal · video: —" />
                    )}
                  </div>
                </div>
              )}

              {/* Glowing Amber Vertical Timeline Cursor */}
              <div
                className="v1-timeline-cursor"
                style={{ left: `calc(110px + ${(cursorSec / durationSec).toFixed(4)} * (100% - 110px))` }}
              />
            </div>

            <div className="v1-timeline-controls">
              <Button size="sm" variant="accent" onClick={() => setPlaying(p => !p)}>
                {playing ? <Pause className="ui-icon--sm" /> : <Play className="ui-icon--sm" />}
                {playing ? 'Pause' : 'Play'}
              </Button>
              <Button
                size="sm"
                onClick={() => setSpeedMult(s => (s === 1 ? 2 : s === 2 ? 4 : 1))}
              >
                <span className="mono">{speedMult}×</span>
              </Button>
              <span className="v1-muted">
                <span className="mono">{clockSec(cursorTimeIso)}</span> ·{' '}
                <span className="mono">{formatDuration(cursorSec)}</span> into flight
              </span>

              <div className="v1-spacer" />

              <div className="v1-filter-bar" role="group" aria-label="Filter timeline lanes">
                {(
                  [
                    ['all', 'All'],
                    ['safety', 'Safety'],
                    ['people', 'People'],
                    ['plugins', 'AI · Plugins'],
                    ['link', 'Link'],
                  ] as Array<[LaneFilter, string]>
                ).map(([id, label]) => (
                  <button
                    key={id}
                    type="button"
                    className={`v1-filter-btn${laneFilter === id ? ' is-active' : ''}`}
                    onClick={() => setLaneFilter(id)}
                  >
                    {label}
                  </button>
                ))}
              </div>
            </div>
          </>
        )}
      </Glass>
    </div>
  );
};

export default ReviewScreen;
