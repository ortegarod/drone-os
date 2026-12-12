// M4 + M5 Fly Screen:
// - Full-bleed satellite map (or full-bleed video in Video focus) with floating glass panels
// - Left floating Fleet rail (click switches drone without taking control) + Layout switch & link dots
// - Top-left AlertCard toast overlay for active unacknowledged alerts
// - Top-right Live Video (640×360 in Split) with 2s VIDEO LOST rule + Mission panel (640px) below
// - Bottom floating Telemetry Strip with 3s STALE rule (ST1) and data-testid="safety-speed"
// - Bottom floating Action Bar (Hold, Resume, Abort mission, Return home, Land + 2s Hold Emergency Stop)
import React, { useEffect, useMemo, useState } from 'react';
import { api, command, FleetSnapshot } from '../api/fleet';
import {
  Button,
  Card,
  Glass,
  HoldKillButton,
  Icons,
  Metric,
  ProgressBar,
  Section,
  SegmentedControl,
  Segments,
  SemanticState,
  StatusBadge,
  StatusDot,
  StatusTone,
  UnitInput,
} from '../components/ui';
import FleetMap, { MapFence, ShapeEvent } from './FleetMap';
import CameraView, { VideoStatus } from './CameraView';
import { AlertAck, AlertCard, AlertItem } from './alerts';
import {
  batteryLevel,
  batteryThresholdsText,
  DRONEOS_MAX_ALT_M,
  DroneFreshness,
  DroneReadiness,
  fmt,
  formatMode,
  motion,
  PatrolStatus,
  patrolAt,
  patrolTotal,
  PreflightData,
  px4Failsafe,
  sortDroneNames,
} from './status';
import { FenceInfo } from './GeofenceAdmin';
import { distance, homeOf, insidePolygon, LatLon, NO_HOME, toLocal } from './geo';
import type { AppCtx, Job, JobType, Shape } from './apps/registry';
import type { PluginInfo } from './apps/sandbox';

export type FlyLayoutMode = 'split' | 'video' | 'map';
type ManualClickMode = 'none' | 'goto' | 'orbit';

interface FlyScreenProps {
  fleet: FleetSnapshot;
  selected: string;
  onSelect: (name: string) => void;
  operator: string;
  role: string;
  readinessMap: Record<string, DroneReadiness>;
  freshness: Record<string, DroneFreshness>;
  patrols: Record<string, PatrolStatus>;
  jobs: Record<string, Job>;
  plugins: PluginInfo[];
  externalJobs: JobType[];
  preflightByDrone: Record<string, PreflightData>;
  videoByDrone: Record<string, VideoStatus>;
  onVideoStatusChange: (drone: string, st: VideoStatus) => void;
  fenceInfo: FenceInfo | null;
  geofenceRadiusM: number | null;
  ceilingM: number | null;   // live PX4 GF_MAX_VER_DIST (or its pin); null = PX4 sets no ceiling
  overlays: Shape[];
  onShape?: (shape: Shape, ev: ShapeEvent) => void;
  flownTracks: Record<string, Array<[number, number]>>;
  unackAlerts: AlertItem[];
  acks: Record<string, AlertAck>;
  onAcknowledgeAlert: (id: string) => void;
  appCtx: AppCtx;
  busy: boolean;
  run: (label: string, fn: () => Promise<{ message?: string }>) => Promise<boolean>;
  killPending?: boolean;
  onKill: (drone: string) => void;
  onNotify: (msg: string, ok: boolean) => void;
}

const stateToTone = (s: SemanticState): StatusTone => {
  switch (s) {
    case 'ok':
      return 'ok';
    case 'warn':
      return 'warn';
    case 'crit':
      return 'bad';
    case 'info':
    case 'ai':
      return 'busy';
    default:
      return 'off';
  }
};

const stateToMetricTone = (s: SemanticState): 'default' | 'ok' | 'warn' | 'crit' | 'stale' | 'accent' => {
  switch (s) {
    case 'ok':
      return 'ok';
    case 'warn':
      return 'warn';
    case 'crit':
      return 'crit';
    case 'stale':
      return 'stale';
    default:
      return 'default';
  }
};

const FlyScreen: React.FC<FlyScreenProps> = ({
  fleet,
  selected,
  onSelect,
  operator,
  role,
  readinessMap,
  freshness,
  patrols,
  jobs,
  externalJobs,
  preflightByDrone,
  videoByDrone,
  onVideoStatusChange,
  fenceInfo,
  geofenceRadiusM,
  ceilingM,
  overlays,
  onShape,
  flownTracks,
  unackAlerts,
  acks,
  onAcknowledgeAlert,
  appCtx,
  busy,
  run,
  killPending = false,
  onKill,
  onNotify,
}) => {
  const isViewer = role === 'viewer';

  const [layout, setLayout] = useState<FlyLayoutMode>('split');
  const [miniMapCollapsed, setMiniMapCollapsed] = useState(false);
  const [manualOpen, setManualOpen] = useState(false);
  const [clickMode, setClickMode] = useState<ManualClickMode>('none');
  const [manualAltText, setManualAltText] = useState('50');
  const manualAlt = Number(manualAltText);
  const [orbitRadius, setOrbitRadius] = useState(25);
  const [orbitSpeed, setOrbitSpeed] = useState(4);
  const [targetMarker, setTargetMarker] = useState<LatLon | null>(null);
  const [orbitMarker, setOrbitMarker] = useState<{ center: LatLon; radius: number } | null>(null);

  useEffect(() => {
    setClickMode('none');
    setTargetMarker(null);
    setOrbitMarker(null);
  }, [selected]);

  const sortedNames = useMemo(
    () => sortDroneNames(fleet.names, readinessMap),
    [fleet.names, readinessMap]
  );

  const d = fleet.drones[selected];
  const fr = selected ? freshness[selected] : undefined;
  const activeJob = selected ? jobs[selected] : undefined;
  const patrol = selected ? patrols[selected] : undefined;
  const pf = selected ? preflightByDrone[selected] : undefined;
  const vid = selected ? videoByDrone[selected] : undefined;
  const home = homeOf(d);
  const mv = motion(d);

  const mine = !!d && d.controller === operator;
  const isStale = !d || !!fr?.isStale;
  const staleShort = fr?.label || 'STALE';

  const polyFence =
    fenceInfo?.fence && (fenceInfo.drones[selected]?.applies || !selected)
      ? fenceInfo.fence
      : fenceInfo?.fence || null;
  const mapFence: MapFence | null = polyFence
    ? { polygon: polyFence.inclusion, exclusions: polyFence.exclusions }
    : home && geofenceRadiusM
    ? { center: home, radius: geofenceRadiusM }
    : null;

  // Manual altitude bound: PX4's ceiling and the site fence, whichever is lower; DroneOS's own bound without either
  const fenceCeilingM = polyFence && (fenceInfo?.drones[selected]?.applies ?? false) ? polyFence.max_altitude_m : null;
  const altBound =
    ceilingM != null && (fenceCeilingM == null || ceilingM <= fenceCeilingM)
      ? { m: ceilingM, source: 'PX4 ceiling (GF_MAX_VER_DIST)' }
      : fenceCeilingM != null
      ? { m: fenceCeilingM, source: 'site fence ceiling' }
      : { m: DRONEOS_MAX_ALT_M, source: 'DroneOS bound' };
  const manualAltError =
    manualAltText.trim() === '' || !Number.isFinite(manualAlt)
      ? 'Enter an altitude'
      : manualAlt < 2
      ? `${manualAlt} m is below the 2 m minimum`
      : manualAlt > altBound.m
      ? `${manualAlt} m is above the ${altBound.m} m ${altBound.source}`
      : undefined;

  const {
    BatteryFull,
    BatteryMedium,
    BatteryLow,
    Radio,
    Satellite,
    ArrowUpFromLine,
    Gauge,
    Shield,
    ScanLine,
    Pause,
    Play,
    CircleX,
    House,
    ArrowDownToLine,
    Hand,
    SlidersHorizontal,
    ChevronDown,
    ChevronUp,
    Map: MapIcon,
  } = Icons;

  // Inspect live photo count if running Inspect
  const [inspectPhotos, setInspectPhotos] = useState<
    Array<{ n: number; lat?: number; lon?: number; north?: number; east?: number }>
  >([]);
  useEffect(() => {
    if (!selected || activeJob?.plugin !== 'inspect') {
      setInspectPhotos([]);
      return;
    }
    let alive = true;
    const poll = () => {
      api<Array<{ id: string; photos?: any[] }>>(
        'GET',
        `/plugins/inspect/reports?drone=${encodeURIComponent(selected)}&limit=3`
      )
        .then(list => {
          if (!alive) return;
          const match = (list || []).find(r => r.id === activeJob.id);
          setInspectPhotos(match?.photos || []);
        })
        .catch(() => {});
    };
    poll();
    const t = setInterval(poll, 2500);
    return () => {
      alive = false;
      clearInterval(t);
    };
  }, [selected, activeJob?.id, activeJob?.plugin]);

  const combinedOverlays: Shape[] = useMemo(() => {
    const photoPins: Shape[] = inspectPhotos
      .filter(p => (p.lat != null && p.lon != null) || (p.north != null && p.east != null))
      .map(p => ({
        type: 'photo' as const,
        id: `live-p-${p.n}`,
        n: p.n,
        lat: p.lat,
        lon: p.lon,
        north: p.north,
        east: p.east,
        color: 'var(--status-ok-solid)',
        label: `Photo ${p.n}`,
      }));
    return [...overlays, ...photoPins];
  }, [overlays, inspectPhotos]);

  // ---- B1 Safety Bar cells (with ST1 3s stale rule) ----
  const b1 = useMemo(() => {
    const pct = d?.battery.percent;
    const batLevel = batteryLevel(d);
    const batState: SemanticState = isStale || pct == null ? 'stale' : batLevel;

    const fd = selected ? fenceInfo?.drones[selected] : undefined;
    const breached = (d?.failsafe_reasons || []).some(r => r.includes('geofence'));
    let gfState: SemanticState = 'stale';
    let gfVal = '—';
    let gfUnit: string | undefined;
    if (isStale) {
      gfState = 'stale';
      gfVal = staleShort;
    } else if (breached) {
      gfState = 'crit';
      gfVal = 'BREACH';
    } else if (fenceInfo?.fence && fd?.applies) {
      const inside =
        d?.gps.valid && d.gps.lat != null && d.gps.lon != null
          ? insidePolygon({ lat: d.gps.lat, lon: d.gps.lon }, fenceInfo.fence.inclusion)
          : null;
      if (inside === false) {
        gfState = 'crit';
        gfVal = 'OUTSIDE';
      } else if (fd.onboard === false) {
        gfState = 'warn';
        gfVal = 'UNSYNCED';
      } else {
        gfState = 'ok';
        gfVal = 'INSIDE';
        gfUnit = '· —';
      }
    } else if (geofenceRadiusM) {
      gfState = 'ok';
      gfVal = String(geofenceRadiusM);
      gfUnit = 'm cyl';
    }

    const ridCheck = pf?.checks.find(c => c.id === 'remote_id');
    const ridState: SemanticState =
      !d?.online || !ridCheck
        ? 'stale'
        : ridCheck.ok
        ? 'ok'
        : pf?.bvlos_mode || d?.armed
        ? 'crit'
        : 'warn';
    const ridLabel =
      !d?.online || !ridCheck
        ? '—'
        : ridCheck.ok
        ? ridCheck.detail.includes('attest')
          ? 'ATTESTED'
          : 'ON'
        : 'OFF';

    return {
      batState,
      gfState,
      gfVal,
      gfUnit,
      ridState,
      ridLabel,
    };
  }, [d, isStale, staleShort, selected, fenceInfo, geofenceRadiusM, pf]);

  // ---- B2 Independent Health States: CONTROL · TELEMETRY · VIDEO ----
  const controlState: SemanticState = !fleet.socket ? 'crit' : d?.controller ? 'ok' : 'stale';
  const telemState: SemanticState = !d || !d.online ? 'crit' : isStale ? 'warn' : 'ok';
  const videoState: SemanticState =
    layout === 'map' && !vid ? 'stale' : vid?.live ? 'ok' : 'warn';

  // ---- Commands ----
  const takeControl = (force = false) =>
    run('Take control', () => api('POST', `/drones/${encodeURIComponent(selected)}/control`, { force }));
  const releaseControl = () =>
    run('Release control', () => api('DELETE', `/drones/${encodeURIComponent(selected)}/control`));

  const doHold = () => {
    setOrbitMarker(null);
    if (patrol?.running && !patrol.paused) {
      return run('Hold', () => command(selected, 'patrol_pause'));
    }
    return run('Hold', () => command(selected, 'hold'));
  };

  const doResume = () => run('Resume', () => command(selected, 'patrol_resume'));

  const doAbortMission = () => {
    if (activeJob) {
      return run('Abort mission', () =>
        api('DELETE', `/drones/${encodeURIComponent(selected)}/job`, {
          reason: `aborted by ${operator}`,
        }).then(() => ({ message: 'mission stopped' }))
      );
    }
    return run('Hold', () => command(selected, 'hold'));
  };

  const doReturnHome = () => {
    setOrbitMarker(null);
    return run('Return home', () => command(selected, 'return_home'));
  };

  const doLand = () => {
    setOrbitMarker(null);
    return run('Land', () => command(selected, 'land'));
  };

  const doTakeoff = () => run('Take off', () => command(selected, 'takeoff', { altitude: manualAlt }));

  // A pending map pick is measured from PX4 Home: drop it if Home is lost
  const hasHome = !!home;
  useEffect(() => {
    if (!hasHome) setClickMode('none');
  }, [hasHome]);

  const handleMapClick = async (p: LatLon) => {
    if (clickMode === 'none' || !home || !selected || isViewer) return;
    const { north, east } = toLocal(home, p);
    const n = Math.round(north * 10) / 10;
    const e = Math.round(east * 10) / 10;
    if (polyFence) {
      if (!insidePolygon(p, polyFence.inclusion) || polyFence.exclusions.some(x => insidePolygon(p, x))) {
        onNotify('Point is outside the geofence or inside a no-fly zone.', false);
        return;
      }
    } else if (geofenceRadiusM && Math.hypot(north, east) > geofenceRadiusM - 5) {
      onNotify(`Point is outside the ${geofenceRadiusM} m geofence.`, false);
      return;
    }
    const modeNow = clickMode;
    setClickMode('none');
    if (modeNow === 'orbit') {
      const ok = await run('Orbit', () =>
        command(selected, 'orbit', {
          north: n,
          east: e,
          radius: orbitRadius,
          speed: orbitSpeed,
          altitude: manualAlt,
        })
      );
      if (ok) {
        setOrbitMarker({ center: p, radius: orbitRadius });
        setTargetMarker(null);
      }
    } else if (modeNow === 'goto') {
      setOrbitMarker(null);
      setTargetMarker(p);
      await run('Go to', () => command(selected, 'goto', { north: n, east: e, altitude: manualAlt }));
    }
  };

  const clickHint =
    clickMode === 'goto'
      ? `Click the map to send ${selected} there at ${manualAlt} m above Home`
      : clickMode === 'orbit'
      ? `Click the point ${selected} should orbit (radius ${orbitRadius} m at ${orbitSpeed} m/s)`
      : null;

  // Disabled reasons for the 5 action buttons (disabled, NEVER hidden for pilots/admins)
  const commonGuard = !selected
    ? 'Select a drone first'
    : !d?.online
    ? `${selected} is offline`
    : !mine
    ? 'Take control first to command this drone'
    : busy
    ? 'Command in progress…'
    : undefined;

  // Go to / orbit targets are sent in meters from PX4 Home
  const clickTargetReason =
    commonGuard || (!d?.armed ? 'Take off first' : !home ? NO_HOME : manualAltError);
  const holdReason = commonGuard || (!d?.armed ? `${selected} is on the ground` : undefined);
  const resumeReason =
    commonGuard || (!patrol?.paused ? 'No paused onboard patrol/mission to resume' : undefined);
  const abortReason =
    commonGuard ||
    (!activeJob && !patrol?.running && !patrol?.paused ? 'No active mission running' : undefined);
  const rtlReason = commonGuard || (!d?.armed ? `${selected} is on the ground` : undefined);
  const landReason = commonGuard || (!d?.armed ? `${selected} is disarmed` : undefined);

  // Emergency stop availability: independent of control ownership and busy state
  const killReason = !selected
    ? 'Select a drone first'
    : !d?.online
    ? `${selected} is offline: no telemetry, the fleet API won't send commands`
    : !d.armed
    ? `${selected} is disarmed: motors are already stopped`
    : undefined;

  const segTotal =
    patrol && (patrol.running || patrol.paused)
      ? patrolTotal(patrol)
      : activeJob?.plugin === 'inspect' && inspectPhotos.length > 0
      ? Math.max(inspectPhotos.length, 10)
      : 10;
  const segDone =
    patrol && (patrol.running || patrol.paused)
      ? Math.max(0, patrolAt(patrol) - 1)
      : inspectPhotos.length;
  const segActive = Boolean(activeJob || (patrol && (patrol.running || patrol.paused)));

  const distToTarget =
    d?.gps.lat != null && d.gps.lon != null && d.target?.lat != null && d.target?.lon != null
      ? Math.round(distance({ lat: d.gps.lat, lon: d.gps.lon }, { lat: d.target.lat, lon: d.target.lon }))
      : null;

  const linkLoss = px4Failsafe(d, 'link_loss');
  const otherFailsafes: Array<{ label: string; fs: ReturnType<typeof px4Failsafe> }> = [
    { label: 'RC signal lost', fs: px4Failsafe(d, 'rc_loss') },
    { label: 'Battery low', fs: px4Failsafe(d, 'low_battery') },
    { label: 'Fence crossed', fs: px4Failsafe(d, 'geofence') },
    { label: 'Flight time', fs: px4Failsafe(d, 'flight_time') },
  ];

  const topAlert = unackAlerts.find(a => a.drone === selected) || unackAlerts[0] || null;
  const activeExternalLive = activeJob ? externalJobs.find(j => j.id === activeJob.plugin) : undefined;

  const missionTitle = activeJob
    ? `${activeJob.plugin[0].toUpperCase() + activeJob.plugin.slice(1)}${activeJob.args?.title ? ` · ${activeJob.args.title}` : ''}`
    : patrol && (patrol.running || patrol.paused)
    ? 'Patrol · Active route'
    : d?.armed
    ? `Flying · ${formatMode(d?.mode)}`
    : 'Idle on ground';

  const missionMeta = activeJob
    ? `started by ${activeJob.operator}`
    : patrol?.running
    ? 'onboard patrol'
    : d?.online
    ? formatMode(d?.mode)
    : 'offline';

  const nextValue: React.ReactNode =
    patrol && (patrol.running || patrol.paused) ? (
      <>
        Waypoint <span className="mono">{patrolAt(patrol)}</span> of <span className="mono">{patrolTotal(patrol)}</span>
        {distToTarget != null && (
          <>
            {' · '}
            <span className="mono">{distToTarget} m</span> away
          </>
        )}
      </>
    ) : activeJob ? (
      activeJob.text || 'Executing job'
    ) : distToTarget != null ? (
      <>
        Target · <span className="mono">{distToTarget} m</span> away
      </>
    ) : (
      <span className="mono">—</span>
    );

  return (
    <div className={`v1-screen v1-fly-screen v1-fly-screen--${layout}`}>
      {/* Full-bleed Map (Split and Map modes) */}
      {(layout === 'split' || layout === 'map') && (
        <FleetMap
          drones={fleet.drones}
          names={fleet.names}
          readinessMap={readinessMap}
          selected={selected}
          onSelect={onSelect}
          onMapClick={handleMapClick}
          clickHint={clickHint}
          target={targetMarker}
          orbit={orbitMarker}
          fence={mapFence}
          overlays={combinedOverlays}
          onShape={onShape}
          flownTracks={flownTracks}
          defaultFollow={true}
          toolsClassName={layout === 'split' ? 'fm-tools--fly-split' : 'fm-tools--fly-map'}
        />
      )}

      {/* Full-bleed Video (Video focus mode) */}
      {layout === 'video' && (
        <div className="v1-fly-video-full">
          <CameraView
            drone={selected}
            det={d?.detections}
            onStatusChange={onVideoStatusChange}
            onSwap={() => setLayout('split')}
            swapLabel="Split view"
            expanded={true}
          />
        </div>
      )}

      {/* L1: Left Floating Fleet Rail */}
      <Glass float role="region" aria-label="Fleet Rail" className="v1-float-rail v1-fly-rail">
        <div className="v1-rail-head">
          <Section className="v1-rail-heading">Fleet</Section>
          <span className="v1-muted mono">{sortedNames.length}</span>
        </div>

        <div className="v1-rail-scroll">
          {sortedNames.map(n => {
            const item = fleet.drones[n];
            const r = readinessMap[n];
            const itemFr = freshness[n];
            const itemPatrol = patrols[n];
            const pct = item?.battery.percent;
            const BatIcon =
              batteryLevel(item) !== 'ok' ? BatteryLow : pct == null || pct >= 75 ? BatteryFull : BatteryMedium;
            const progressPct =
              itemPatrol && (itemPatrol.running || itemPatrol.paused)
                ? Math.round((itemPatrol.progress || 0) * 100)
                : jobs[n]
                ? 45
                : null;

            return (
              <Card
                key={n}
                selected={n === selected}
                critical={r?.kind === 'blocked'}
                onClick={() => onSelect(n)}
                title={n}
                status={r && <StatusBadge state={r.badgeState} label={r.badgeText} />}
                sub={r?.summary}
                meta={
                  itemFr?.isStale ? (
                    <span>
                      <StatusBadge state="stale" label={itemFr.label} mono />
                    </span>
                  ) : (
                    <>
                      <span>
                        <BatIcon className="ui-icon--sm" />
                        <span className="mono">{fmt(pct, 0)}%</span>
                      </span>
                      {item?.armed && (
                        <span>
                          <Radio className="ui-icon--sm" />
                          <span className="mono">—</span> ms
                        </span>
                      )}
                      <span>
                        <Satellite className="ui-icon--sm" />
                        <span className="mono">{item?.gps.satellites ?? '—'}</span>
                      </span>
                    </>
                  )
                }
              >
                {progressPct != null && (
                  <ProgressBar value={progressPct} title={`Mission progress: ${progressPct}%`} />
                )}
              </Card>
            );
          })}
        </div>
      </Glass>

      {/* B3 + B2: Floating Layout Switch & Independent Link Health Card (bottom-left above Action Bar) */}
      <Glass float className="v1-fly-layout-card">
        <SegmentedControl<FlyLayoutMode>
          ariaLabel="Cockpit Layout"
          options={[
            { id: 'split', label: 'Split', title: 'Map + live camera + mission' },
            { id: 'video', label: 'Video', title: 'Full-screen live camera + mini-map' },
            { id: 'map', label: 'Map', title: 'Full-screen map + mission' },
          ]}
          value={layout}
          onChange={setLayout}
        />
        <div className="v1-fly-health-dots" aria-label="Independent channel health">
          <span title={`Control channel: ${controlState.toUpperCase()}`}>
            <StatusDot tone={stateToTone(controlState)} />
            Control
          </span>
          <span title={`Telemetry channel: ${telemState.toUpperCase()}`}>
            <StatusDot tone={stateToTone(telemState)} />
            Telemetry
          </span>
          <span title={`Video stream: ${videoState.toUpperCase()}`}>
            <StatusDot tone={stateToTone(videoState)} />
            Video
          </span>
        </div>
      </Glass>

      {/* AL1: Active Unacknowledged Alert Toast Overlay */}
      {topAlert && (
        <div className="v1-fly-alert-overlay">
          <AlertCard
            alert={topAlert}
            ack={acks[topAlert.id]}
            onAcknowledge={onAcknowledgeAlert}
            canAct={!isViewer}
            floorM={Number(fenceInfo?.fence?.min_cruise_altitude_m) || 0}
            dronePos={
              fleet.drones[topAlert.drone]
                ? {
                    north: fleet.drones[topAlert.drone].position.north,
                    east: fleet.drones[topAlert.drone].position.east,
                  }
                : undefined
            }
            onNotify={onNotify}
            compact
          />
        </div>
      )}

      {/* V1: Floating Video Panel (Split mode: 640×360 top-right) */}
      {layout === 'split' && (
        <Glass float className="v1-fly-video">
          <CameraView
            drone={selected}
            det={d?.detections}
            onStatusChange={onVideoStatusChange}
            onSwap={() => setLayout('video')}
            swapLabel="Video focus"
            expanded={false}
          />
        </Glass>
      )}

      {/* MM1: Collapsible Mini-Map (Video focus mode: top-right) */}
      {layout === 'video' && (
        <Glass float className={`v1-fly-minimap${miniMapCollapsed ? ' is-collapsed' : ''}`}>
          <button
            type="button"
            className="v1-minimap-toggle"
            onClick={() => setMiniMapCollapsed(c => !c)}
            aria-expanded={!miniMapCollapsed}
          >
            <MapIcon className="ui-icon--sm" />
            <span>Mini-map</span>
            {miniMapCollapsed ? <ChevronDown className="ui-icon--sm" /> : <ChevronUp className="ui-icon--sm" />}
          </button>
          {!miniMapCollapsed && (
            <div className="v1-minimap-body">
              <FleetMap
                drones={fleet.drones}
                names={fleet.names}
                readinessMap={readinessMap}
                selected={selected}
                onSelect={onSelect}
                fence={mapFence}
                overlays={combinedOverlays}
                flownTracks={flownTracks}
                compact
                hideTools
                vignette={false}
                defaultFollow={true}
              />
            </div>
          )}
        </Glass>
      )}

      {/* P1: Floating Mission Progress & Manual Flight Tools Panel */}
      <Glass
        float
        role="region"
        aria-label="Mission Progress"
        className={`v1-fly-mission v1-fly-mission--${layout}${layout === 'video' && miniMapCollapsed ? ' is-minimap-collapsed' : ''}`}
      >
        <div className="v1-fly-mission-head">
          <span className="v1-fly-mission-title">{missionTitle}</span>
          <div className="v1-fly-mission-right">
            <span className="v1-muted">{missionMeta}</span>
            {!isViewer && (
              <Button size="sm" variant="ghost" onClick={() => setManualOpen(o => !o)}>
                <SlidersHorizontal className="ui-icon--sm" />
                Manual
                {manualOpen ? <ChevronUp className="ui-icon--sm" /> : <ChevronDown className="ui-icon--sm" />}
              </Button>
            )}
          </div>
        </div>

        <Segments total={segTotal} done={segDone} active={segActive} className="v1-fly-segs" />

        <div className="v1-fly-kv-grid">
          <Metric size="sm" mono={false} label="Next" value={nextValue} />
          <Metric size="sm" mono={true} label="Time left" value="—" />
          <Metric
            size="sm"
            mono={false}
            label="After mission"
            value={activeJob || patrol?.running ? 'Return home and land' : <span className="mono">—</span>}
          />
          <Metric
            size="sm"
            mono={false}
            label="If link is lost"
            value={<span data-testid="failsafe-link_loss">{linkLoss.text}</span>}
            tone={linkLoss.known ? 'default' : 'warn'}
          />
        </div>

        <details className="v1-fly-failsafes">
          <summary>PX4 failsafes</summary>
          <dl>
            {otherFailsafes.map(({ label, fs }) => (
              <React.Fragment key={fs.trigger}>
                <dt>{label}</dt>
                <dd data-testid={`failsafe-${fs.trigger}`} className={fs.known ? undefined : 'is-unknown'}>
                  {fs.text}
                </dd>
              </React.Fragment>
            ))}
          </dl>
        </details>

        {activeExternalLive && activeJob && (
          <div className="v1-mp-ext">
            <activeExternalLive.Live ctx={appCtx} />
          </div>
        )}

        {manualOpen && !isViewer && (
          <div className="v1-manual-drawer">
            <div className="v1-manual-row">
              <UnitInput
                type="number"
                min={2}
                max={altBound.m}
                unit="m above Home"
                value={manualAltText}
                onChange={e => setManualAltText(e.target.value)}
                wrapClassName="v1-unit-compact"
                aria-label="Manual altitude (m above Home)"
                aria-invalid={!!manualAltError}
                title={`Max ${altBound.m} m above Home (${altBound.source})`}
              />
              <Button
                size="sm"
                variant="success"
                disabled={!!commonGuard || !!d?.armed || !!manualAltError}
                disabledReason={commonGuard || (d?.armed ? 'Already armed' : manualAltError)}
                onClick={doTakeoff}
              >
                Take off
              </Button>
              <Button
                size="sm"
                variant={clickMode === 'goto' ? 'accent' : 'secondary'}
                disabled={!!clickTargetReason}
                disabledReason={clickTargetReason}
                onClick={() => setClickMode(m => (m === 'goto' ? 'none' : 'goto'))}
              >
                {clickMode === 'goto' ? 'Cancel go-to' : 'Go to'}
              </Button>
              <Button
                size="sm"
                variant={clickMode === 'orbit' ? 'accent' : 'secondary'}
                disabled={!!clickTargetReason}
                disabledReason={clickTargetReason}
                onClick={() => setClickMode(m => (m === 'orbit' ? 'none' : 'orbit'))}
              >
                {clickMode === 'orbit' ? 'Cancel orbit' : 'Orbit'}
              </Button>
              <UnitInput
                type="number"
                min={5}
                max={200}
                unit="m"
                value={orbitRadius}
                onChange={e => setOrbitRadius(Math.max(5, Math.min(200, Number(e.target.value) || 25)))}
                wrapClassName="v1-unit-compact"
                aria-label="Orbit radius (m)"
              />
              <UnitInput
                type="number"
                min={1}
                max={10}
                step={0.5}
                unit="m/s"
                value={orbitSpeed}
                onChange={e => setOrbitSpeed(Math.max(1, Math.min(10, Number(e.target.value) || 4)))}
                wrapClassName="v1-unit-compact"
                aria-label="Orbit speed (m/s)"
              />
            </div>
            {manualAltError && (
              <small className="v1-field-error" role="alert" data-testid="manual-alt-error">
                {manualAltError}
              </small>
            )}
          </div>
        )}
      </Glass>

      {/* B1: Floating Telemetry Safety Strip (honors 3s STALE rule) */}
      <Glass float role="region" aria-label="Telemetry Safety Bar" className="v1-fly-telemetry">
        <Metric
          size="lg"
          icon={<ArrowUpFromLine className="ui-icon--sm" />}
          label="Altitude"
          value={isStale ? staleShort : fmt(d?.position.altitude, 0)}
          unit={isStale || d?.position.altitude == null ? undefined : 'm above Home'}
          tone={isStale ? 'stale' : 'default'}
          className="v1-tele-cell"
        />
        <Metric
          size="lg"
          icon={<Gauge className="ui-icon--sm" />}
          label="Speed"
          value={isStale ? staleShort : d?.armed ? fmt(mv.speed, 1) : '0.0'}
          unit={isStale ? undefined : 'm/s'}
          tone={isStale ? 'stale' : 'default'}
          valueTestId="safety-speed"
          className="v1-tele-cell"
        />
        <Metric
          size="lg"
          icon={<BatteryMedium className="ui-icon--sm" />}
          label="Battery"
          value={
            isStale ? (
              staleShort
            ) : (
              <span title={batteryThresholdsText(d)} data-testid="safety-battery">
                {fmt(d?.battery.percent, 0)}
              </span>
            )
          }
          unit={
            isStale
              ? undefined
              : b1.batState === 'ok' || b1.batState === 'stale'
              ? '%'
              : `% · PX4 ${d?.battery.warning && d.battery.warning !== 'NONE' ? d.battery.warning : 'TIME LOW'}`
          }
          tone={stateToMetricTone(b1.batState)}
          className="v1-tele-cell"
        />
        <Metric
          size="lg"
          icon={<Radio className="ui-icon--sm" />}
          label="Link"
          value={!d?.online ? 'LOST' : isStale ? staleShort : 'OK'}
          unit={!d?.online || isStale ? undefined : '· — ms'}
          tone={!d?.online ? 'crit' : isStale ? 'stale' : 'ok'}
          className="v1-tele-cell v1-tele-cell--word"
        />
        <Metric
          size="lg"
          icon={<Shield className="ui-icon--sm" />}
          label="Fence"
          value={b1.gfVal}
          unit={b1.gfUnit}
          tone={stateToMetricTone(b1.gfState)}
          className="v1-tele-cell v1-tele-cell--word"
        />
        <Metric
          size="lg"
          icon={<ScanLine className="ui-icon--sm" />}
          label="Remote ID"
          value={b1.ridLabel}
          tone={stateToMetricTone(b1.ridState)}
          className="v1-tele-cell v1-tele-cell--word"
        />
      </Glass>

      {/* A1 + A2: Bottom Floating Flight Action Bar + 2s Hold Emergency Stop */}
      <Glass float role="region" aria-label="Flight Action Bar" className="v1-bottom-bar v1-fly-actions">
        {isViewer ? (
          <div className="v1-watching-banner">
            <StatusBadge state="warn" label="VIEWER · READ-ONLY" />
            <span>
              You&apos;re watching <b className="mono">{selected || 'fleet'}</b> (command buttons hidden for viewer accounts).
            </span>
          </div>
        ) : (
          <>
            <div className="v1-ctl-block">
              <span className="v1-avatar" aria-hidden>
                {(d?.controller || operator || '?')[0].toUpperCase()}
              </span>
              <div className="v1-ctl-meta">
                <span className="v1-ctl-label">
                  {mine ? 'In control' : d?.controller ? `Held by ${d.controller}` : 'Watching'}
                </span>
                <strong className="v1-ctl-name">
                  {mine ? `${operator} (you)` : <span className="mono">{selected || '—'}</span>}
                </strong>
              </div>
              {mine ? (
                <Button size="sm" variant="ghost" onClick={releaseControl} disabled={busy}>
                  Release
                </Button>
              ) : (
                <Button
                  size="sm"
                  variant="accent"
                  disabled={!selected || !d?.online || busy}
                  disabledReason={!selected ? 'Select a drone' : !d?.online ? 'Drone offline' : undefined}
                  onClick={() => takeControl(!!d?.controller)}
                >
                  <Hand className="ui-icon--sm" />
                  {d?.controller ? 'Take over' : 'Take control'}
                </Button>
              )}
            </div>

            <div className="v1-action-btns">
              <Button
                size="lg"
                variant={!holdReason ? 'accent' : 'secondary'}
                disabled={!!holdReason}
                disabledReason={holdReason}
                onClick={doHold}
              >
                <Pause className="ui-icon" />
                Hold
              </Button>
              <Button size="lg" disabled={!!resumeReason} disabledReason={resumeReason} onClick={doResume}>
                <Play className="ui-icon" />
                Resume
              </Button>
              <Button size="lg" disabled={!!abortReason} disabledReason={abortReason} onClick={doAbortMission}>
                <CircleX className="ui-icon" />
                Abort mission
              </Button>
              <Button size="lg" disabled={!!rtlReason} disabledReason={rtlReason} onClick={doReturnHome}>
                <House className="ui-icon" />
                Return home
              </Button>
              <Button size="lg" disabled={!!landReason} disabledReason={landReason} onClick={doLand}>
                <ArrowDownToLine className="ui-icon" />
                Land
              </Button>
            </div>

            <div className="v1-spacer" />

            <div className="v1-emergency-zone">
              <span className="v1-kill-hint">
                {killPending
                  ? 'Waiting for PX4…'
                  : killReason ?? 'Cuts all motors now. If flying, the drone falls. Hold 2 s'}
              </span>
              <HoldKillButton
                drone={selected}
                holdMs={2000}
                label="EMERGENCY STOP"
                disabled={!!killReason}
                disabledReason={killReason}
                onConfirm={() => {
                  if (!killReason && selected) onKill(selected);
                }}
              />
            </div>
          </>
        )}
      </Glass>
    </div>
  );
};

export default FlyScreen;
