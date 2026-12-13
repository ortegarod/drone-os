// M1 Fleet Screen: floating left drone rail (F1-F3), full-bleed satellite map with non-overlapping labels (F4-F5),
// floating right drone inspector & actions (F6-F7), and floating collapsible filtered activity strip (F8).
// Selecting a drone NEVER takes control. Viewers see no command buttons.
import React, { useMemo, useState } from 'react';
import { api, command, FleetSnapshot } from '../api/fleet';
import {
  Button,
  Card,
  EmptyState,
  Glass,
  Icons,
  KeyValue,
  ProgressBar,
  Section,
  Segments,
  SemanticState,
  StatusBadge,
  StatusTone,
} from '../components/ui';
import { useRouter } from '../router';
import FleetMap, { MapFence } from './FleetMap';
import ActivityLog, { LogEntry } from './ActivityLog';
import {
  batteryLevel,
  batteryThresholdsText,
  batteryWhy,
  DroneFreshness,
  DroneReadiness,
  fmt,
  getControlBadge,
  PatrolStatus,
  patrolAt,
  patrolTotal,
  PreflightData,
  sortDroneNames,
} from './status';
import { FenceInfo } from './GeofenceAdmin';
import { homeOf, insidePolygon } from './geo';
import type { Job, Shape } from './apps/registry';
import type { PluginInfo } from './apps/sandbox';
import type { VideoStatus } from './CameraView';

interface FleetScreenProps {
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
  preflightByDrone: Record<string, PreflightData>;
  videoByDrone: Record<string, VideoStatus>;
  fenceInfo: FenceInfo | null;
  geofenceRadiusM: number | null;
  overlays: Shape[];
  flownTracks: Record<string, Array<[number, number]>>;
  log: LogEntry[];
  busy: boolean;
  run: (label: string, fn: () => Promise<{ message?: string }>) => Promise<boolean>;
}

const clock = (iso: string) => {
  const t = new Date(iso);
  return isNaN(t.getTime()) ? iso : t.toLocaleTimeString([], { hour12: false });
};

const stateToDotTone = (s: SemanticState): StatusTone => {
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

const FleetScreen: React.FC<FleetScreenProps> = ({
  fleet,
  selected,
  onSelect,
  operator,
  role,
  readinessMap,
  freshness,
  patrols,
  jobs,
  plugins,
  preflightByDrone,
  videoByDrone,
  fenceInfo,
  geofenceRadiusM,
  overlays,
  flownTracks,
  log,
  busy,
  run,
}) => {
  const { navigate } = useRouter();
  const isViewer = role === 'viewer';

  const [leftCollapsed, setLeftCollapsed] = useState(false);
  const [rightCollapsed, setRightCollapsed] = useState(false);
  const [logCollapsed, setLogCollapsed] = useState(false);

  const sortedNames = useMemo(
    () => sortDroneNames(fleet.names, readinessMap),
    [fleet.names, readinessMap]
  );

  const d = fleet.drones[selected];
  const rd = selected ? readinessMap[selected] : undefined;
  const fr = selected ? freshness[selected] : undefined;
  const activeJob = selected ? jobs[selected] : undefined;
  const patrol = selected ? patrols[selected] : undefined;
  const pf = selected ? preflightByDrone[selected] : undefined;
  const vid = selected ? videoByDrone[selected] : undefined;

  const home = homeOf(d);
  const polyFence =
    fenceInfo?.fence && (fenceInfo.drones[selected]?.applies || !selected)
      ? fenceInfo.fence
      : fenceInfo?.fence || null;
  const mapFence: MapFence | null = polyFence
    ? { polygon: polyFence.inclusion, exclusions: polyFence.exclusions }
    : home && geofenceRadiusM
    ? { center: home, radius: geofenceRadiusM }
    : null;

  const mine = !!d && d.controller === operator;
  const ctlBadge = getControlBadge(d?.controller, operator, plugins);

  const controlledSince = useMemo(() => {
    if (!d?.controller || !selected) return null;
    const hit = log.find(
      e => e.drone === selected && e.operator === d.controller && e.command === 'take_control' && e.ok
    );
    return hit ? clock(hit.time) : '—';
  }, [d?.controller, selected, log]);

  const {
    BatteryFull,
    BatteryMedium,
    BatteryLow,
    Radio,
    Satellite,
    Shield,
    ScanLine,
    Video,
    User,
    Navigation,
    Map: MapIcon,
    Hand,
    Pause,
    ChevronLeft,
    ChevronRight,
  } = Icons;

  // Health rows for F6 inspector (honoring ST1 3s stale rule + "—" placeholders)
  const healthRows = useMemo(() => {
    if (!d) return [];
    // stale telemetry, or the fleet API says this status is not current (offline, or no PX4 data on the drone)
    const stale = !!fr?.isStale || !!d.stale;
    const staleVal = (
      <span className="mono">{fr?.isStale ? fr?.staleText || '— STALE' : d.stale ? (d.online ? '— NO PX4 DATA' : '— OFFLINE') : '— STALE'}</span>
    );

    // 1. Battery
    const pct = d.battery.percent;
    const batState: SemanticState = stale || pct == null ? 'stale' : batteryLevel(d);
    const batVal = stale ? (
      staleVal
    ) : pct != null ? (
      <>
        <span className="mono">{fmt(pct, 0)}%</span>
        {batState !== 'ok' && <> · {batteryWhy(d)}</>} · <span data-testid="battery-thresholds">{batteryThresholdsText(d)}</span>
      </>
    ) : (
      <span className="mono">—</span>
    );

    // 2. Control link (latency ms not in Fleet API -> "—")
    const linkState: SemanticState = !d.online ? 'crit' : stale ? 'stale' : 'ok';
    const linkVal = !d.online ? (
      'Offline'
    ) : stale ? (
      staleVal
    ) : (
      <>
        Good · <span className="mono">—</span> ms
      </>
    );

    // 3. GPS
    const gpsState: SemanticState = stale
      ? 'stale'
      : !d.gps.valid
      ? 'crit'
      : (d.gps.satellites ?? 0) < 6
      ? 'warn'
      : 'ok';
    const gpsVal = stale ? (
      staleVal
    ) : d.gps.valid ? (
      <>
        <span className="mono">{d.gps.fix || '—'}</span> fix · <span className="mono">{d.gps.satellites ?? '—'}</span> sats
      </>
    ) : (
      'No GPS fix'
    );

    // 4. Geofence (margin not provided by API -> "—")
    const fd = fenceInfo?.drones[selected];
    const breached = (d.failsafe_reasons || []).some(r => r.includes('geofence'));
    let gfState: SemanticState = 'stale';
    let gfVal: React.ReactNode = <span className="mono">—</span>;
    if (stale) {
      gfState = 'stale';
      gfVal = staleVal;
    } else if (breached) {
      gfState = 'crit';
      gfVal = (
        <>
          Breached · <span className="mono">—</span>
        </>
      );
    } else if (fenceInfo?.fence && fd?.applies) {
      const inside =
        d.gps.valid && d.gps.lat != null && d.gps.lon != null
          ? insidePolygon({ lat: d.gps.lat, lon: d.gps.lon }, fenceInfo.fence.inclusion)
          : null;
      if (inside === false) {
        gfState = 'crit';
        gfVal = (
          <>
            Outside · <span className="mono">—</span>
          </>
        );
      } else if (fd.onboard === false) {
        gfState = 'warn';
        gfVal = (
          <>
            Not onboard · <span className="mono">—</span>
          </>
        );
      } else {
        gfState = 'ok';
        gfVal = (
          <>
            Inside · <span className="mono">—</span> to edge
          </>
        );
      }
    } else if (geofenceRadiusM) {
      gfState = 'ok';
      gfVal = (
        <>
          Cylinder <span className="mono">{geofenceRadiusM} m</span> · <span className="mono">—</span>
        </>
      );
    }

    // 5. Remote ID
    const ridCheck = pf?.checks.find(c => c.id === 'remote_id');
    const ridState: SemanticState = !d.online || !ridCheck
      ? 'stale'
      : ridCheck.ok
      ? 'ok'
      : pf?.bvlos_mode
      ? 'crit'
      : 'warn';
    const ridVal: React.ReactNode = !d.online || !ridCheck
      ? <span className="mono">—</span>
      : ridCheck.ok
      ? ridCheck.detail.includes('attest') ? 'Attested module' : 'Broadcasting'
      : 'Not broadcasting';

    // 6. Video
    const vidState: SemanticState = !d.online
      ? 'stale'
      : vid?.live
      ? 'ok'
      : vid?.lost
      ? 'warn'
      : 'stale';
    const vidVal: React.ReactNode = !d.online ? (
      'Offline'
    ) : vid?.live ? (
      <>
        Live · <span className="mono">—</span> delay
      </>
    ) : vid?.lost ? (
      <>
        Lost (<span className="mono">{vid.lostSec ?? 2} s</span>)
      </>
    ) : (
      <>
        Standby · <span className="mono">—</span>
      </>
    );

    const BatIcon = batteryLevel(d) !== 'ok' ? BatteryLow : pct == null || pct >= 75 ? BatteryFull : BatteryMedium;

    return [
      { key: 'bat', icon: <BatIcon className="ui-icon" />, label: 'Battery', value: batVal, tone: stateToDotTone(batState) },
      { key: 'link', icon: <Radio className="ui-icon" />, label: 'Control link', value: linkVal, tone: stateToDotTone(linkState) },
      { key: 'gps', icon: <Satellite className="ui-icon" />, label: 'GPS', value: gpsVal, tone: stateToDotTone(gpsState) },
      { key: 'gf', icon: <Shield className="ui-icon" />, label: 'Geofence', value: gfVal, tone: stateToDotTone(gfState) },
      { key: 'rid', icon: <ScanLine className="ui-icon" />, label: 'Remote ID', value: ridVal, tone: stateToDotTone(ridState) },
      { key: 'vid', icon: <Video className="ui-icon" />, label: 'Video', value: vidVal, tone: stateToDotTone(vidState) },
    ];
  }, [d, fr, fenceInfo, selected, geofenceRadiusM, pf, vid, BatteryFull, BatteryMedium, BatteryLow, Radio, Satellite, Shield, ScanLine, Video]);

  const takeControl = (force = false) =>
    run('Take control', () => api('POST', `/drones/${selected}/control`, { force }));
  const releaseControl = () =>
    run('Release control', () => api('DELETE', `/drones/${selected}/control`));
  const holdNow = () =>
    run('Hold', () => command(selected, 'hold'));

  const segTotal =
    patrol && (patrol.running || patrol.paused)
      ? patrolTotal(patrol)
      : 10;
  const segDone =
    patrol && (patrol.running || patrol.paused)
      ? Math.max(0, patrolAt(patrol) - 1)
      : activeJob
      ? Math.round(segTotal * 0.4)
      : 0;
  const segActive = Boolean(activeJob || (patrol && (patrol.running || patrol.paused)));

  return (
    <div className="v1-screen">
      {/* F4 + F5: Full-bleed Fleet Map */}
      <FleetMap
        drones={fleet.drones}
        names={fleet.names}
        readinessMap={readinessMap}
        selected={selected}
        onSelect={onSelect}
        fence={mapFence}
        overlays={overlays}
        flownTracks={flownTracks}
        defaultFollow={false}
        toolsClassName={rightCollapsed ? 'fm-tools--fleet-collapsed' : 'fm-tools--fleet'}
      />

      {/* F1-F3: Left Floating Drone Rail */}
      <Glass
        float
        role="region"
        aria-label="Fleet List"
        className={`v1-float-rail v1-fleet-rail${leftCollapsed ? ' is-collapsed' : ''}${logCollapsed ? ' is-log-collapsed' : ''}`}
      >
        <div className="v1-rail-head">
          {!leftCollapsed && <Section className="v1-rail-heading">Fleet</Section>}
          <div className="v1-rail-head-right">
            {!leftCollapsed && <span className="v1-muted mono">{sortedNames.length}</span>}
            <button
              type="button"
              className="v1-icon-btn"
              onClick={() => setLeftCollapsed(c => !c)}
              title={leftCollapsed ? 'Expand fleet list' : 'Collapse fleet list'}
              aria-label={leftCollapsed ? 'Expand fleet list' : 'Collapse fleet list'}
              aria-expanded={!leftCollapsed}
            >
              {leftCollapsed ? <ChevronRight className="ui-icon--sm" /> : <ChevronLeft className="ui-icon--sm" />}
            </button>
          </div>
        </div>

        {leftCollapsed ? (
          <div className="v1-rail-compact-list">
            {sortedNames.map(n => {
              const r = readinessMap[n];
              return (
                <button
                  key={n}
                  type="button"
                  className={`v1-rail-compact-btn${n === selected ? ' is-selected' : ''}`}
                  onClick={() => onSelect(n)}
                  title={`${n} · ${r?.badgeText || ''}`}
                >
                  <span className="mono">{n.replace(/^drone/i, 'd')}</span>
                </button>
              );
            })}
          </div>
        ) : (
          <div className="v1-rail-scroll">
            {sortedNames.map(n => {
              const item = fleet.drones[n];
              const r = readinessMap[n];
              const itemFr = freshness[n];
              const itemPatrol = patrols[n];
              const cBadge = getControlBadge(item?.controller, operator, plugins);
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
                        {item?.armed ? (
                          <span>
                            <Radio className="ui-icon--sm" />
                            <span className="mono">—</span> ms
                          </span>
                        ) : (
                          <span>
                            <Satellite className="ui-icon--sm" />
                            <span className="mono">{item?.gps.satellites ?? '—'}</span>
                          </span>
                        )}
                        <span>
                          {item?.controller ? (
                            <>
                              <User className="ui-icon--sm" />
                              {cBadge.isPlugin ? `AI · ${item.controller}` : item.controller}
                            </>
                          ) : (
                            'no pilot'
                          )}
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

            {!sortedNames.length && (
              <EmptyState
                title={!fleet.socket ? 'Connecting to Fleet API…' : 'No drones discovered'}
                detail={
                  !fleet.socket
                    ? 'Waiting for live WebSocket connection.'
                    : 'Start SITL or connect drone_core over rosbridge.'
                }
              />
            )}
          </div>
        )}
      </Glass>

      {/* F6 + F7: Right Floating Drone Inspector */}
      <Glass
        float
        role="region"
        aria-label="Selected Drone Details"
        className={`v1-fleet-inspector${rightCollapsed ? ' is-collapsed' : ''}${logCollapsed ? ' is-log-collapsed' : ''}`}
      >
        {rightCollapsed ? (
          <button
            type="button"
            className="v1-icon-btn"
            onClick={() => setRightCollapsed(false)}
            title="Expand drone inspector"
            aria-label="Expand drone inspector"
          >
            <ChevronLeft className="ui-icon--sm" />
          </button>
        ) : !selected || !d ? (
          <EmptyState title="No drone selected" detail="Select a drone from the list or map to inspect health." />
        ) : (
          <div className="v1-inspector-scroll">
            <div className="v1-inspector-head">
              <strong className="v1-inspector-name">{selected}</strong>
              <div className="v1-inspector-head-right">
                {rd && <StatusBadge state={rd.badgeState} label={rd.badgeText} />}
                <button
                  type="button"
                  className="v1-icon-btn"
                  onClick={() => setRightCollapsed(true)}
                  title="Collapse drone inspector"
                  aria-label="Collapse drone inspector"
                >
                  <ChevronRight className="ui-icon--sm" />
                </button>
              </div>
            </div>

            <div className="v1-inspector-sub">
              {d.controller ? (
                <>
                  Controlled by <b className="v1-accent-text">{d.controller}</b>
                  {mine ? ' (you)' : ''} since <span className="mono">{controlledSince || '—'}</span>
                </>
              ) : (
                'No pilot in control'
              )}
            </div>

            <Section>Health</Section>
            <div className="v1-inspector-kv">
              {healthRows.map(row => (
                <KeyValue
                  key={row.key}
                  icon={row.icon}
                  label={row.label}
                  value={row.value}
                  tone={row.tone}
                />
              ))}
            </div>

            <Section>Mission</Section>
            {activeJob ? (
              <>
                <div className="v1-inspector-mission-title">
                  {activeJob.plugin[0].toUpperCase() + activeJob.plugin.slice(1)}
                  {activeJob.args?.title ? ` · ${activeJob.args.title}` : ''}
                </div>
                <div className="v1-inspector-sub">
                  {activeJob.text || 'Running'} · then returns home
                </div>
              </>
            ) : patrol && (patrol.running || patrol.paused) ? (
              <>
                <div className="v1-inspector-mission-title">
                  Patrol · waypoint <span className="mono">{patrolAt(patrol)}</span> of{' '}
                  <span className="mono">{patrolTotal(patrol)}</span>
                </div>
                <div className="v1-inspector-sub">
                  {patrol.paused ? 'Paused (holding position)' : 'In progress · then returns home'}
                </div>
              </>
            ) : (
              <>
                <div className="v1-inspector-mission-title">No active mission</div>
                <div className="v1-inspector-sub">
                  Idle on ground · after mission: <span className="mono">—</span>
                </div>
              </>
            )}

            <Segments
              total={segTotal}
              done={segDone}
              active={segActive}
              className="v1-inspector-segs"
            />

            {/* F7: Actions (Viewers see NO command buttons) */}
            {isViewer ? (
              <div className="v1-inspector-actions">
                <Button
                  variant="accent"
                  wide
                  onClick={() => navigate(`/fly/${encodeURIComponent(selected)}`)}
                >
                  <Navigation className="ui-icon" />
                  Watch in Fly
                </Button>
                <div className="v1-inspector-footnote">
                  Viewer role: read-only access (commands hidden).
                </div>
              </div>
            ) : (
              <>
                <div className="v1-inspector-actions">
                  <Button
                    variant="accent"
                    className="v1-flex-1"
                    onClick={() => navigate(`/fly/${encodeURIComponent(selected)}`)}
                  >
                    <Navigation className="ui-icon" />
                    Open in Fly
                  </Button>
                  <Button onClick={() => navigate('/plan')}>
                    <MapIcon className="ui-icon" />
                    Plan
                  </Button>
                  {mine ? (
                    <Button onClick={releaseControl} disabled={busy}>
                      <Hand className="ui-icon" />
                      Release
                    </Button>
                  ) : d.controller ? (
                    <Button variant="warn" onClick={() => takeControl(true)} disabled={busy || !d.online}>
                      <Hand className="ui-icon" />
                      Take over
                    </Button>
                  ) : (
                    <Button onClick={() => takeControl(false)} disabled={busy || !d.online}>
                      <Hand className="ui-icon" />
                      Take control
                    </Button>
                  )}
                  {d.armed && (
                    <Button variant="warn" onClick={holdNow} disabled={busy || !d.online}>
                      <Pause className="ui-icon" />
                      Hold
                    </Button>
                  )}
                </div>
                <div className="v1-inspector-footnote">Selecting a drone never takes control.</div>
              </>
            )}
          </div>
        )}
      </Glass>

      {/* F8: Floating Activity Strip */}
      <ActivityLog
        log={log}
        me={operator}
        plugins={plugins}
        collapsed={logCollapsed}
        onToggleCollapse={() => setLogCollapsed(c => !c)}
      />
    </div>
  );
};

export default FleetScreen;
