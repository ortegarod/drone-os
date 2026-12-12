// DroneOS Web Interface v1 Root Orchestrator:
// Connects live Fleet API telemetry, preflight checks, geofence, air traffic, plugins, jobs,
// alerts, and client-side routing across Fleet (M1), Plan (M2), Preflight (M3), Fly (M4/M5),
// Review (M6), and Settings (M7). The legacy narrow right-column tabs have been removed.
import React, { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { api, command, FleetDrone, useFleet } from '../api/fleet';
import { useRole } from '../components/LoginGate';
import { useRouter } from '../router';
import AppShell from './AppShell';
import FleetScreen from './FleetScreen';
import PlanScreen, { PlannedMission } from './PlanScreen';
import PreflightScreen from './PreflightScreen';
import FlyScreen from './FlyScreen';
import ReviewScreen from './ReviewScreen';
import SettingsScreen from './SettingsScreen';
import { AlertDrawer, useAlerts } from './alerts';
import { VideoStatus } from './CameraView';
import { LogEntry } from './ActivityLog';
import { FenceInfo } from './GeofenceAdmin';
import {
  ceilingOf,
  fenceRadiusOf,
  PatrolStatus,
  PreflightData,
  useDroneFreshness,
  useReadiness,
} from './status';
import { distance, homeOf } from './geo';
import { trafficShapes, useTraffic } from './traffic';
import { JOBS as BUILTIN_JOBS, AppCtx, Job, JobType, Shape } from './apps/registry';
import { loadPluginUi, PluginInfo } from './apps/sandbox';
import './CommandCenter.css';

interface Config {
  geofence: { radius_m: number | null; max_altitude_m: number | null };   // PX4 fence pins; null when not pinned
  max_speed_mps: number | null;
}

const CommandCenter: React.FC<{ operator: string }> = ({ operator }) => {
  const role = useRole();
  const isViewer = role === 'viewer';
  const { tab, preflight, param, navigate } = useRouter();

  const fleet = useFleet();
  const freshness = useDroneFreshness(fleet);
  const traffic = useTraffic();

  const [selected, setSelected] = useState<string>('');
  const [config, setConfig] = useState<Config | null>(null);
  const [fenceInfo, setFenceInfo] = useState<FenceInfo | null>(null);
  const [pluginList, setPluginList] = useState<PluginInfo[]>([]);
  const [external, setExternal] = useState<JobType[]>([]);
  const uiCache = useRef(new Map<string, { key: string; job: JobType | null; retryAt?: number }>());

  const [patrols, setPatrols] = useState<Record<string, PatrolStatus>>({});
  const [jobs, setJobs] = useState<Record<string, Job>>({});
  const [preflightByDrone, setPreflightByDrone] = useState<Record<string, PreflightData>>({});
  const [videoByDrone, setVideoByDrone] = useState<Record<string, VideoStatus>>({});
  const [flownTracks, setFlownTracks] = useState<Record<string, Array<[number, number]>>>({});
  const [log, setLog] = useState<LogEntry[]>([]);

  const [plannedMission, setPlannedMission] = useState<PlannedMission | null>(null);
  const [alertsOpen, setAlertsOpen] = useState(false);
  const [busy, setBusy] = useState(false);
  const [killPendingByDrone, setKillPendingByDrone] = useState<Record<string, number>>({});
  const [note, setNote] = useState<{ text: string; ok: boolean } | null>(null);
  const noteTimer = useRef<ReturnType<typeof setTimeout> | null>(null);

  const say = useCallback((text: string, ok: boolean) => {
    setNote({ text, ok });
    if (noteTimer.current) clearTimeout(noteTimer.current);
    noteTimer.current = setTimeout(() => setNote(null), 6000);
  }, []);

  // Sync URL param /fly/:drone to selected drone (never takes control)
  useEffect(() => {
    if (tab === 'fly' && param && fleet.names.includes(param) && param !== selected) {
      setSelected(param);
    }
  }, [tab, param, fleet.names, selected]);

  useEffect(() => {
    if (fleet.names.length && !fleet.names.includes(selected)) {
      setSelected(fleet.names[0]);
    }
  }, [fleet.names.join(','), selected]); // eslint-disable-line react-hooks/exhaustive-deps

  // Fetch /config and /geofence
  useEffect(() => {
    api<Config>('GET', '/config').then(setConfig).catch(() => {});
  }, []);

  const loadFence = useCallback(() => {
    api<FenceInfo>('GET', '/geofence').then(setFenceInfo).catch(() => {});
  }, []);

  useEffect(() => {
    loadFence();
    const t = setInterval(loadFence, 15000);
    return () => clearInterval(t);
  }, [loadFence]);

  // Sync plugins & external plugin UIs
  const syncPlugins = useCallback(async (force = false) => {
    let ps: PluginInfo[];
    try {
      ps = await api<PluginInfo[]>('GET', '/plugins');
    } catch {
      return;
    }
    setPluginList(ps);
    const cache = uiCache.current;
    const now = Date.now();
    const want = ps.filter(p => !BUILTIN_JOBS.some(j => j.id === p.id));
    let changed = Array.from(cache.keys()).some(id => !want.some(p => p.id === id));
    for (const id of Array.from(cache.keys())) {
      if (!want.some(p => p.id === id)) cache.delete(id);
    }
    for (const p of want) {
      const key = [p.version, p.ui, p.name].join('|');
      const have = cache.get(p.id);
      if (!force && have && have.key === key && (have.job || !p.ui || (have.retryAt && now < have.retryAt))) {
        continue;
      }
      const job = await loadPluginUi(p);
      const retryAt = job ? undefined : now + 60000;
      if (have && have.key === key && !have.job && !job) {
        cache.set(p.id, { key, job: null, retryAt });
        continue;
      }
      cache.set(p.id, { key, job, retryAt });
      changed = true;
    }
    if (changed) {
      setExternal(want.map(p => cache.get(p.id)?.job).filter((x): x is JobType => !!x));
    }
  }, []);

  useEffect(() => {
    syncPlugins();
    const t = setInterval(syncPlugins, 10000);
    return () => clearInterval(t);
  }, [syncPlugins]);

  const JOBS = useMemo(() => [...BUILTIN_JOBS, ...external], [external]);

  // Activity log polling
  const loadLog = useCallback(() => {
    api<LogEntry[]>('GET', '/log?limit=60')
      .then(entries => setLog([...entries].sort((a, b) => (a.time < b.time ? 1 : -1))))
      .catch(() => {});
  }, []);

  useEffect(() => {
    loadLog();
    const t = setInterval(loadLog, 3000);
    return () => clearInterval(t);
  }, [loadLog]);

  // Poll patrols, active jobs, and preflight per drone
  const refreshPreflight = useCallback((droneName: string) => {
    if (!droneName) return;
    api<PreflightData>('GET', `/drones/${encodeURIComponent(droneName)}/preflight`)
      .then(pf => {
        setPreflightByDrone(prev => ({ ...prev, [droneName]: pf }));
      })
      .catch(() => {});
  }, []);

  const namesKey = fleet.names.join(',');
  useEffect(() => {
    if (!namesKey) return;
    let alive = true;
    const names = namesKey.split(',');
    const pollFast = () => {
      names.forEach(n => {
        api<PatrolStatus>('GET', `/drones/${encodeURIComponent(n)}/patrol`)
          .then(p => alive && setPatrols(prev => ({ ...prev, [n]: p })))
          .catch(() => {});
      });
      api<Record<string, Job>>('GET', '/jobs/active')
        .then(j => alive && setJobs(j || {}))
        .catch(() => {});
    };
    const pollPreflight = () => {
      names.forEach(n => {
        api<PreflightData>('GET', `/drones/${encodeURIComponent(n)}/preflight`)
          .then(pf => {
            if (!alive) return;
            setPreflightByDrone(prev => ({ ...prev, [n]: pf }));
          })
          .catch(() => {});
      });
    };
    pollFast();
    pollPreflight();
    const tFast = setInterval(pollFast, 2500);
    const tPf = setInterval(pollPreflight, 5000);
    return () => {
      alive = false;
      clearInterval(tFast);
      clearInterval(tPf);
    };
  }, [namesKey]);

  // Record live airborne GPS breadcrumb tracks per drone
  useEffect(() => {
    fleet.names.forEach(n => {
      const d = fleet.drones[n];
      if (!d) return;
      if (!d.armed) return;
      const lat = d.gps.lat;
      const lon = d.gps.lon;
      if (!d.gps.valid || lat == null || lon == null || (lat === 0 && lon === 0)) return;
      setFlownTracks(prev => {
        const cur = prev[n] || [];
        if (cur.length > 0) {
          const last = cur[cur.length - 1];
          if (distance({ lat: last[0], lon: last[1] }, { lat, lon }) < 1.5) return prev;
        }
        const next = [...cur.slice(-400), [lat, lon] as [number, number]];
        return { ...prev, [n]: next };
      });
    });
  }, [fleet]);

  const handleVideoStatus = useCallback((droneName: string, st: VideoStatus) => {
    setVideoByDrone(prev => {
      const old = prev[droneName];
      if (old && old.live === st.live && old.lost === st.lost && old.lostSec === st.lostSec) {
        return prev;
      }
      return { ...prev, [droneName]: st };
    });
  }, []);

  // Compute debounced readiness per drone (used by topbar S2, Fleet M1, Plan M2, Fly rail L1)
  const readinessMap = useReadiness(
    fleet,
    freshness,
    patrols,
    jobs,
    preflightByDrone
  );

  // Alerts engine (AL1 + S2 count)
  const { allAlerts, unacknowledged, acks, acknowledge, acknowledgeAll } = useAlerts({
    fleet,
    freshness,
    readinessMap,
    trafficSnap: traffic.snap,
    trafficEvents: traffic.events,
    fenceInfo,
    preflightByDrone,
    videoByDrone,
    log,
    operator,
  });

  // Command runner
  const run = useCallback(
    async (label: string, fn: () => Promise<{ message?: string }>) => {
      setBusy(true);
      try {
        const r = await fn();
        say(`${label}: ${r?.message || 'ok'}`, true);
        return true;
      } catch (e: any) {
        say(`${label} failed: ${e?.message || String(e)}`, false);
        return false;
      } finally {
        setBusy(false);
        loadLog();
      }
    },
    [say, loadLog]
  );

  const handleKill = useCallback(
    (droneName: string) => {
      if (!droneName || isViewer) return;
      setKillPendingByDrone(prev => ({ ...prev, [droneName]: (prev[droneName] || 0) + 1 }));
      command(droneName, 'kill')
        .then((r: any) => {
          if (r && r.ok === true) {
            const msg =
              typeof r.message === 'string' && r.message.trim() !== ''
                ? r.message
                : 'fleet API reported success without detail';
            say(`Emergency stop (${droneName}): ${msg}`, true);
          } else {
            const detail =
              (typeof r?.detail === 'string' && r.detail.trim() !== '' && r.detail) ||
              (typeof r?.message === 'string' && r.message.trim() !== '' && r.message) ||
              'fleet API did not confirm emergency stop';
            say(`Emergency stop FAILED (${droneName}): ${detail}`, false);
          }
        })
        .catch((e: any) => {
          const detail =
            typeof e?.message === 'string' && e.message.trim() !== ''
              ? e.message
              : String(e || 'request failed');
          say(`Emergency stop FAILED (${droneName}): ${detail}`, false);
        })
        .finally(() => {
          setKillPendingByDrone(prev => {
            const nextCount = (prev[droneName] || 1) - 1;
            if (nextCount <= 0) {
              const { [droneName]: _, ...rest } = prev;
              return rest;
            }
            return { ...prev, [droneName]: nextCount };
          });
          loadLog();
        });
    },
    [isViewer, say, loadLog]
  );

  // Shared AppCtx for external plugin UIs
  const d: FleetDrone | undefined = fleet.drones[selected];
  const home = homeOf(d);
  const activeJob: Job | null = (selected && jobs[selected]) || null;
  // The selected drone's live PX4 fence radius and ceiling; the release pins only when it does not report them
  const fenceRadiusM = fenceRadiusOf(d, config?.geofence.radius_m);
  const ceilingM = ceilingOf(d, config?.geofence.max_altitude_m);
  const patrol: PatrolStatus | null = (selected && patrols[selected]) || null;

  const appCtx: AppCtx = useMemo(
    () => ({
      drone: selected,
      d,
      home,
      operator,
      busy,
      run,
      returnHome: () => {
        if (selected) run('Return home', () => command(selected, 'return_home'));
      },
      mission: patrol,
      job: activeJob,
      map: {
        pick: () => Promise.resolve(null),
        draw: () => {},
      },
      api,
      geofenceRadius: fenceRadiusM,
    }),
    [selected, d, home, operator, busy, run, patrol, activeJob, fenceRadiusM]
  );

  // The active job's plugin UI runs in a hidden frame that reports its overlay(ctx)
  const activeJobPlugin = activeJob ? JOBS.find(j => j.id === activeJob.plugin) || null : null;
  const [frameOverlay, setFrameOverlay] = useState<{ key: string; shapes: Shape[] }>({ key: '', shapes: [] });
  const overlayKey = activeJobPlugin ? `${activeJobPlugin.id}|${selected}` : '';
  const onFrameOverlay = useCallback((shapes: Shape[]) => setFrameOverlay({ key: overlayKey, shapes }), [overlayKey]);

  // Overlays for Fleet & Fly maps (active job route, object detections, ADS-B traffic)
  const liveOverlays = useMemo<Shape[]>(() => {
    const jobShapes = activeJobPlugin?.overlay
      ? activeJobPlugin.overlay(appCtx) || []
      : frameOverlay.key === overlayKey ? frameOverlay.shapes : [];

    const DET_COLOR: Record<string, string> = {
      person: 'var(--status-danger-solid)',
      car: 'var(--accent)',
      truck: 'var(--accent)',
      bus: 'var(--accent)',
    };
    const seen: Shape[] = (d?.detections?.tracks || [])
      .filter(t => t.ground)
      .map(t => ({
        type: 'marker' as const,
        north: t.ground!.north,
        east: t.ground!.east,
        color: DET_COLOR[t.label] || 'var(--status-ok-solid)',
        label: `${t.label} ${Math.round(t.score * 100)}%, seen ${t.seen}x (${selected})`,
      }));

    const aHor = Number((d as any)?.capabilities?.px4_params?.NAV_TRAFF_A_HOR) || 610;
    const airShapes = trafficShapes(traffic.snap, home, selected, d?.position, !!d?.armed, aHor);

    return [...jobShapes, ...seen, ...airShapes];
  }, [activeJobPlugin, frameOverlay, overlayKey, appCtx, d, traffic.snap, home, selected]);

  const dronePositions = useMemo(
    () =>
      Object.fromEntries(
        fleet.names.map(n => [
          n,
          {
            north: fleet.drones[n]?.position.north ?? null,
            east: fleet.drones[n]?.position.east ?? null,
          },
        ])
      ),
    [fleet]
  );

  const selectDroneOnly = useCallback(
    (name: string) => {
      setSelected(name);
      if (tab === 'fly' && param && param !== name) {
        navigate(`/fly/${encodeURIComponent(name)}`, true);
      }
    },
    [tab, param, navigate]
  );

  const JobBackground = activeJobPlugin?.Background;
  return (
    <>
      {JobBackground && <JobBackground key={overlayKey} ctx={appCtx} onOverlay={onFrameOverlay} />}
      <AppShell
        operator={operator}
        role={role}
        socketOpen={fleet.socket}
        rosConnected={fleet.connected}
        droneNames={fleet.names}
        readinessMap={readinessMap}
        unackAlerts={unacknowledged}
        onToggleAlerts={() => setAlertsOpen(o => !o)}
      >
        {tab === 'fleet' && (
          <FleetScreen
            fleet={fleet}
            selected={selected}
            onSelect={selectDroneOnly}
            operator={operator}
            role={role}
            readinessMap={readinessMap}
            freshness={freshness}
            patrols={patrols}
            jobs={jobs}
            plugins={pluginList}
            preflightByDrone={preflightByDrone}
            videoByDrone={videoByDrone}
            fenceInfo={fenceInfo}
            geofenceRadiusM={fenceRadiusM}
            overlays={liveOverlays}
            flownTracks={flownTracks}
            log={log}
            busy={busy}
            run={run}
          />
        )}

        {tab === 'plan' && !preflight && (
          <PlanScreen
            fleet={fleet}
            selected={selected}
            onSelect={selectDroneOnly}
            operator={operator}
            role={role}
            readinessMap={readinessMap}
            plugins={pluginList}
            externalJobs={external}
            fenceInfo={fenceInfo}
            geofenceRadiusM={fenceRadiusM}
            maxAltitudeConfigM={ceilingM}
            maxSpeedMps={config?.max_speed_mps ?? null}
            busy={busy}
            appCtx={appCtx}
            plannedMission={plannedMission}
            onSetPlannedMission={setPlannedMission}
            onNotify={say}
          />
        )}

        {tab === 'plan' && preflight && (
          <PreflightScreen
            fleet={fleet}
            selected={selected}
            operator={operator}
            role={role}
            readinessMap={readinessMap}
            preflightByDrone={preflightByDrone}
            onRefreshPreflight={refreshPreflight}
            fenceInfo={fenceInfo}
            onRefreshFence={loadFence}
            geofenceRadiusM={fenceRadiusM}
            plannedMission={plannedMission}
            busy={busy}
            run={run}
            onNotify={say}
          />
        )}

        {tab === 'fly' && (
          <FlyScreen
            fleet={fleet}
            selected={selected}
            onSelect={selectDroneOnly}
            operator={operator}
            role={role}
            readinessMap={readinessMap}
            freshness={freshness}
            patrols={patrols}
            jobs={jobs}
            plugins={pluginList}
            externalJobs={external}
            preflightByDrone={preflightByDrone}
            videoByDrone={videoByDrone}
            onVideoStatusChange={handleVideoStatus}
            fenceInfo={fenceInfo}
            geofenceRadiusM={fenceRadiusM}
            ceilingM={ceilingM}
            overlays={liveOverlays}
            flownTracks={flownTracks}
            unackAlerts={unacknowledged}
            acks={acks}
            onAcknowledgeAlert={acknowledge}
            appCtx={appCtx}
            busy={busy}
            run={run}
            killPending={Boolean(selected && killPendingByDrone[selected])}
            onKill={handleKill}
            onNotify={say}
          />
        )}

        {tab === 'review' && (
          <ReviewScreen
            droneNames={fleet.names}
            plugins={pluginList}
            fenceInfo={fenceInfo}
            initialFlightId={param}
            onNotify={say}
          />
        )}

        {tab === 'settings' && (
          <SettingsScreen
            fleet={fleet}
            selected={selected}
            onSelect={selectDroneOnly}
            operator={operator}
            role={role}
            readinessMap={readinessMap}
            preflightByDrone={preflightByDrone}
            onRefreshPreflight={refreshPreflight}
            fenceInfo={fenceInfo}
            onReloadFence={loadFence}
            plugins={pluginList}
            onReloadPlugins={() => syncPlugins(true)}
            onNotify={say}
          />
        )}
      </AppShell>

      {/* S2 Alert List Drawer */}
      <AlertDrawer
        open={alertsOpen}
        onClose={() => setAlertsOpen(false)}
        alerts={allAlerts}
        acks={acks}
        onAcknowledge={acknowledge}
        onAcknowledgeAll={acknowledgeAll}
        canAct={!isViewer}
        floorM={Number(fenceInfo?.fence?.min_cruise_altitude_m) || 0}
        positions={dronePositions}
        onNotify={say}
      />

      {/* Command Feedback Toast */}
      {note && (
        <div className={`cc-note ${note.ok ? 'ok' : 'bad'}`} role="status">
          {note.text}
        </div>
      )}
    </>
  );
};

export default CommandCenter;
