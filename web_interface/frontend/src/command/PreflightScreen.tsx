// M3 Preflight Screen (Step 2 of Plan):
// Centered floating glass checklist over a dimmed, blurred satellite map.
// Regroups the existing 8 BVLOS preflight checks into 4 groups
// (Aircraft · Mission and area · Safety and legal · Airspace and weather) with PASS / WARN / BLOCK / N/A,
// expandable raw values + admin fixes under Details, warning acceptance checkbox,
// and "Authorize & start" disabled while any item is BLOCK.
import React, { useEffect, useMemo, useState } from 'react';
import { api, command, FleetError, FleetSnapshot } from '../api/fleet';
import {
  Button,
  CheckRow,
  CheckState,
  Chip,
  Glass,
  Icons,
  Section,
  StepBar,
} from '../components/ui';
import { useRouter } from '../router';
import FleetMap, { MapFence } from './FleetMap';
import {
  DroneReadiness,
  formatCanArmFailure,
  formatFailsafeFailure,
  KNOWN_PREFLIGHT_IDS,
  PreflightData,
  px4Failsafe,
} from './status';
import { FenceInfo } from './GeofenceAdmin';
import { homeOf, NO_HOME } from './geo';
import type { PlannedMission } from './PlanScreen';

type CheckVerdict = 'PASS' | 'WARN' | 'BLOCK' | 'N/A';

interface GroupedRow {
  id: string;
  verdict: CheckVerdict;
  checkState: CheckState;
  sentence: string;
  subDetail?: string;
  rawDetail: string;
  apiOk?: boolean;
}

interface PreflightScreenProps {
  fleet: FleetSnapshot;
  selected: string;
  operator: string;
  role: string;
  readinessMap: Record<string, DroneReadiness>;
  preflightByDrone: Record<string, PreflightData>;
  onRefreshPreflight: (drone: string) => void;
  fenceInfo: FenceInfo | null;
  onRefreshFence: () => void;
  geofenceRadiusM: number | null;
  plannedMission: PlannedMission | null;
  busy: boolean;
  run: (label: string, fn: () => Promise<{ message?: string }>) => Promise<boolean>;
  onNotify: (msg: string, ok: boolean) => void;
}

const VERDICT_CHECK_STATE: Record<CheckVerdict, CheckState> = {
  PASS: 'pass',
  WARN: 'warn',
  BLOCK: 'block',
  'N/A': 'na',
};

const PreflightScreen: React.FC<PreflightScreenProps> = ({
  fleet,
  selected,
  operator,
  role,
  readinessMap,
  preflightByDrone,
  onRefreshPreflight,
  fenceInfo,
  onRefreshFence,
  geofenceRadiusM,
  plannedMission,
  busy,
  run,
  onNotify,
}) => {
  const { navigate } = useRouter();
  const isAdmin = role === 'admin';
  const isViewer = role === 'viewer';

  const [expanded, setExpanded] = useState<Record<string, boolean>>({});
  const [warningsAccepted, setWarningsAccepted] = useState(false);
  const [actionBusy, setActionBusy] = useState(false);
  const [ridModule, setRidModule] = useState('');
  const [ridSerial, setRidSerial] = useState('');

  useEffect(() => {
    setWarningsAccepted(false);
  }, [selected, plannedMission]);

  useEffect(() => {
    if (!selected) return;
    onRefreshPreflight(selected);
    const t = setInterval(() => onRefreshPreflight(selected), 2000);
    return () => clearInterval(t);
  }, [selected, onRefreshPreflight]);

  const d = fleet.drones[selected];
  const pf = selected ? preflightByDrone[selected] : undefined;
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

  const findCheck = (id: string) => pf?.checks.find(c => c.id === id);

  const groups = useMemo(() => {
    const bvlosOn = !!pf?.bvlos_mode;
    const liveParams = (d?.capabilities as any)?.px4_params || {};
    const failingSet = new Set<string>([
      ...(pf?.failing || []),
      ...(pf?.checks || []).filter(c => !c.ok).map(c => c.id),
    ]);

    const toRow = (
      id: string,
      passSentence: string,
      failSentence: string,
      nonBvlosSeverity: 'WARN' | 'BLOCK',
      subDetail?: string
    ): GroupedRow => {
      const c = findCheck(id);
      if (!c) {
        if (failingSet.has(id)) {
          const verdict: CheckVerdict = bvlosOn ? 'BLOCK' : nonBvlosSeverity;
          return {
            id,
            verdict,
            checkState: VERDICT_CHECK_STATE[verdict],
            sentence: failSentence,
            rawDetail: failSentence,
            apiOk: false,
          };
        }
        const v: CheckVerdict = d?.online ? 'WARN' : 'BLOCK';
        return {
          id,
          verdict: v,
          checkState: VERDICT_CHECK_STATE[v],
          sentence: d?.online ? 'Checking readiness…' : `${selected || 'Drone'} is offline`,
          rawDetail: 'Waiting for GET /api/v1/drones/{name}/preflight',
        };
      }
      const isOk = c.ok && !failingSet.has(id);
      if (isOk) {
        return {
          id,
          verdict: 'PASS',
          checkState: 'pass',
          sentence: passSentence,
          subDetail,
          rawDetail: c.detail,
          apiOk: true,
        };
      }
      const verdict: CheckVerdict = bvlosOn ? 'BLOCK' : nonBvlosSeverity;
      return {
        id,
        verdict,
        checkState: VERDICT_CHECK_STATE[verdict],
        sentence: failSentence,
        subDetail: c.detail && c.detail !== failSentence ? c.detail : undefined,
        rawDetail: c.detail,
        apiOk: false,
      };
    };

    const batC = findCheck('battery');
    const gpsC = findCheck('gps');
    const canArmC = findCheck('can_arm');
    const fsC = findCheck('failsafe');
    const logC = findCheck('logger');
    const geoC = findCheck('geofence');
    const ridC = findCheck('remote_id');
    const swC = findCheck('software');
    const airC = findCheck('airspace');

    // Group 1: Aircraft
    const aircraft: GroupedRow[] = [
      toRow(
        'battery',
        `Battery ${d?.battery.percent != null ? `${Math.round(d.battery.percent)}%` : 'ready'} · meets the DroneOS launch minimum`,
        'Battery below the DroneOS launch minimum',
        'BLOCK',
        batC?.detail
      ),
      toRow(
        'gps',
        `GPS: ${d?.gps.fix || '3D'} fix, ${d?.gps.satellites ?? '—'} satellites`,
        'GPS check failing',
        'BLOCK',
        gpsC?.detail
      ),
      toRow(
        'can_arm',
        'PX4 pre-flight checks pass',
        canArmC ? formatCanArmFailure(canArmC.detail) : 'PX4 refuses arming',
        'BLOCK'
      ),
      toRow(
        'failsafe',
        'No active PX4 failsafe',
        fsC ? formatFailsafeFailure(fsC.detail, d?.failsafe_reasons) : formatFailsafeFailure('', d?.failsafe_reasons),
        'BLOCK'
      ),
      toRow(
        'px4_params',
        'Flight controller parameters match the approved set',
        'Flight settings differ from the approved set',
        'WARN'
      ),
      toRow(
        'logger',
        'Onboard flight logger running',
        'Onboard flight logger is not running',
        'WARN',
        logC?.ok ? undefined : logC?.detail
      ),
    ];

    // Group 2: Mission and area
    const fenceConfiguredAndApplies = Boolean(fenceInfo?.fence && fenceInfo.drones[selected]?.applies);
    const fenceNonBvlosSeverity: 'WARN' | 'BLOCK' =
      fenceConfiguredAndApplies && fenceInfo?.drones[selected]?.onboard === false ? 'BLOCK' : 'WARN';
    const missionValid = Boolean(
      plannedMission && plannedMission.routeValid && plannedMission.fenceOk && plannedMission.altitudeOk
    );
    const missionRow: GroupedRow = plannedMission
      ? {
          id: 'mission_plan',
          verdict: missionValid ? 'PASS' : 'BLOCK',
          checkState: missionValid ? 'pass' : 'block',
          sentence: missionValid
            ? 'Route stays inside the geofence'
            : 'Planned mission has validation errors',
          subDetail: missionValid
            ? `${plannedMission.summaryLabel} · max ${plannedMission.altitude} m above Home`
            : 'Return to Plan to fix route or altitude',
          rawDetail: JSON.stringify(plannedMission.args, null, 2),
        }
      : {
          id: 'mission_plan',
          verdict: 'N/A',
          checkState: 'na',
          sentence: 'No automated mission selected in Plan',
          subDetail: 'Manual takeoff (50 m above Home) or readiness inspection',
          rawDetail: 'Return to Step 1 Plan to configure an automated plugin job, or authorize manual takeoff.',
        };

    const missionAndArea: GroupedRow[] = [
      missionRow,
      toRow(
        'geofence',
        'Geofence and rally points loaded on the drone',
        fenceConfiguredAndApplies
          ? 'Geofence not loaded on the drone itself'
          : 'Property geofence not configured',
        fenceNonBvlosSeverity,
        geoC?.detail
      ),
    ];

    // Group 3: Safety and legal (+ any check ids the UI does not know)
    const swOffline = Boolean(
      swC && (!swC.ok || failingSet.has('software')) && (swC.detail.includes('offline') || swC.detail.includes('link stale'))
    );
    const swNonBvlosSeverity: 'WARN' | 'BLOCK' = swOffline ? 'BLOCK' : 'WARN';
    // What PX4 does on link loss, worded by the fleet API from the live NAV_DLL_ACT / COM_DL_LOSS_T / COM_FAIL_ACT_T.
    // Return home (2) passes. Disabled (0), Terminate (5) and Disarm (6) block in BVLOS mode, like the server's gate.
    const linkLoss = px4Failsafe(d, 'link_loss');
    const dllAct = linkLoss.params.NAV_DLL_ACT ?? liveParams.NAV_DLL_ACT;
    const dllUnsafe = dllAct != null && [0, 5, 6].includes(Number(dllAct));
    const linkLossVerdict: CheckVerdict = !linkLoss.known
      ? 'N/A'
      : Number(dllAct) === 2
      ? 'PASS'
      : bvlosOn && dllUnsafe
      ? 'BLOCK'
      : 'WARN';
    const linkLossRow: GroupedRow = {
      id: 'link_loss',
      verdict: linkLossVerdict,
      checkState: VERDICT_CHECK_STATE[linkLossVerdict],
      sentence: `If link is lost: ${linkLoss.text}`,
      subDetail:
        linkLossVerdict === 'BLOCK'
          ? 'Not allowed in BVLOS mode: PX4 must return home on link loss (NAV_DLL_ACT=2)'
          : linkLossVerdict === 'WARN'
          ? 'Recommended: NAV_DLL_ACT=2 (Return home)'
          : undefined,
      rawDetail: Object.keys(linkLoss.params).length
        ? Object.entries(linkLoss.params)
            .map(([k, v]) => `${k}=${v ?? '—'}`)
            .join(', ')
        : 'Live PX4 parameters not received yet.',
    };

    // Outside BVLOS Mode these only warn (the landing-pause battery budget and the landing check among them).
    const WARN_ONLY_OUTSIDE_BVLOS = new Set(['px4_params', 'logger', 'remote_id', 'battery_reserve', 'landing_check']);
    const unknownIds = new Set<string>();
    const unknownRows: GroupedRow[] = [];
    (pf?.checks || []).forEach(c => {
      if (!KNOWN_PREFLIGHT_IDS.has(c.id)) {
        unknownIds.add(c.id);
        const ok = c.ok && !failingSet.has(c.id);
        const v: CheckVerdict =
          !ok ? (!bvlosOn && WARN_ONLY_OUTSIDE_BVLOS.has(c.id) ? 'WARN' : 'BLOCK') : c.warn ? 'WARN' : 'PASS';
        unknownRows.push({
          id: c.id,
          verdict: v,
          checkState: VERDICT_CHECK_STATE[v],
          sentence: c.id,
          subDetail: c.detail || '—',
          rawDetail: c.detail || '—',
          apiOk: ok,
        });
      }
    });
    (pf?.failing || []).forEach(id => {
      if (!KNOWN_PREFLIGHT_IDS.has(id) && !unknownIds.has(id)) {
        unknownIds.add(id);
        unknownRows.push({
          id,
          verdict: 'BLOCK',
          checkState: 'block',
          sentence: id,
          subDetail: '—',
          rawDetail: 'Reported failing by pre-flight API',
          apiOk: false,
        });
      }
    });

    const safetyAndLegal: GroupedRow[] = [
      toRow(
        'remote_id',
        ridC?.detail.includes('attest')
          ? 'Standalone FAA DoC Remote ID module attested'
          : 'Remote ID broadcasting',
        'Remote ID not broadcasting',
        'WARN',
        ridC?.detail
      ),
      linkLossRow,
      toRow(
        'software',
        'Software matches frozen BVLOS release',
        swOffline ? 'Drone or PX4 link offline' : 'Software release not frozen',
        swNonBvlosSeverity,
        swC?.detail
      ),
      ...unknownRows,
    ];

    // Group 4: Airspace and weather
    const trafficConflict = Boolean(
      airC && (!airC.ok || failingSet.has('airspace')) && airC.detail.includes('traffic:')
    );
    const airNonBvlosSeverity: 'WARN' | 'BLOCK' = trafficConflict ? 'BLOCK' : 'WARN';
    const airspaceAndWeather: GroupedRow[] = [
      toRow(
        'airspace',
        'ADS-B feed live',
        trafficConflict ? 'Conflicting air traffic detected' : 'ADS-B feed not healthy',
        airNonBvlosSeverity,
        airC?.detail
      ),
      {
        id: 'weather',
        verdict: 'N/A',
        checkState: 'na',
        sentence: 'Weather feed not connected (—)',
        rawDetail: 'Weather telemetry integration is not in v1.',
      },
    ];

    // Overall ready/blocked state derived from the API's ready/failing, never from the UI's own row list.
    const isApiCheckBlocking = (id: string): boolean => {
      if (bvlosOn) return true;
      if (id === 'geofence') return fenceNonBvlosSeverity === 'BLOCK';
      if (id === 'software') return swNonBvlosSeverity === 'BLOCK';
      if (id === 'airspace') return airNonBvlosSeverity === 'BLOCK';
      if (WARN_ONLY_OUTSIDE_BVLOS.has(id)) return false;
      return true;
    };

    const apiFailingList = Array.from(failingSet);
    const apiBlockingIds = apiFailingList.filter(isApiCheckBlocking);
    const apiWarningIds = apiFailingList.filter(id => !isApiCheckBlocking(id));
    const apiUnexplainedNotReady = Boolean(pf && !pf.ready && apiFailingList.length === 0);
    const missionBlocked = Boolean(plannedMission && !missionValid);

    const apiBlockCount = !pf
      ? d?.online
        ? 0
        : 1
      : apiBlockingIds.length + (apiUnexplainedNotReady ? 1 : 0) + (bvlosOn && !pf.ready && apiBlockingIds.length === 0 && !apiUnexplainedNotReady ? 1 : 0);
    const totalBlockCount = apiBlockCount + (missionBlocked ? 1 : 0) + (linkLossVerdict === 'BLOCK' ? 1 : 0);
    const totalWarnCount = !pf ? (d?.online ? 1 : 0) : apiWarningIds.length;

    return {
      aircraft,
      missionAndArea,
      safetyAndLegal,
      airspaceAndWeather,
      totalBlockCount,
      totalWarnCount,
    };
  }, [pf, d, fenceInfo, selected, plannedMission]); // eslint-disable-line react-hooks/exhaustive-deps

  const allRows = [
    ...groups.aircraft,
    ...groups.missionAndArea,
    ...groups.safetyAndLegal,
    ...groups.airspaceAndWeather,
  ];
  const blockCount = groups.totalBlockCount;
  const warnCount = groups.totalWarnCount;
  const passCount = allRows.filter(r => r.verdict === 'PASS').length;

  const toggleExpand = (id: string) => setExpanded(prev => ({ ...prev, [id]: !prev[id] }));

  // Admin quick fixes wired to existing Fleet API endpoints
  const toggleBvlosMode = async () => {
    if (!pf) return;
    setActionBusy(true);
    try {
      await api('POST', '/bvlos', { enabled: !pf.bvlos_mode });
      onNotify(`BVLOS Mode ${pf.bvlos_mode ? 'turned off' : 'turned ON'}`, true);
      onRefreshPreflight(selected);
    } catch (e: any) {
      onNotify(String(e.message || e), false);
    }
    setActionBusy(false);
  };

  const freezeRelease = async () => {
    setActionBusy(true);
    try {
      const m = await api<{ release: string }>('POST', '/bvlos/freeze');
      onNotify(`Froze software release ${m.release}`, true);
      onRefreshPreflight(selected);
    } catch (e: any) {
      onNotify(String(e.message || e), false);
    }
    setActionBusy(false);
  };

  const syncFence = async () => {
    setActionBusy(true);
    try {
      await api('POST', '/geofence/sync');
      onNotify('Re-sent geofence to drones', true);
      onRefreshFence();
      onRefreshPreflight(selected);
    } catch (e: any) {
      onNotify(String(e.message || e), false);
    }
    setActionBusy(false);
  };

  const attestRemoteId = async () => {
    if (!ridModule.trim() || !ridSerial.trim()) return;
    setActionBusy(true);
    try {
      await api('POST', `/bvlos/remote_id/${encodeURIComponent(selected)}`, {
        module: ridModule.trim(),
        serial: ridSerial.trim(),
      });
      onNotify(`Attested Remote ID module ${ridModule.trim()}`, true);
      setRidModule('');
      setRidSerial('');
      onRefreshPreflight(selected);
    } catch (e: any) {
      onNotify(String(e.message || e), false);
    }
    setActionBusy(false);
  };

  const authorizeDisabledReason = !selected
    ? 'Select a drone first'
    : isViewer
    ? 'Viewer role: read-only'
    : !d?.online
    ? `${selected} is offline`
    : plannedMission && !home
    ? NO_HOME
    : blockCount > 0
    ? `${blockCount} blocking item(s) must pass before launch`
    : warnCount > 0 && !warningsAccepted
    ? `Accept the ${warnCount} warning(s) above to unlock launch`
    : busy
    ? 'Command in progress…'
    : undefined;

  const authorizeAndStart = async () => {
    if (!selected || authorizeDisabledReason) return;
    if (plannedMission) {
      const ok = await run(plannedMission.pluginName, async () => {
        try {
          const j: any = await api('POST', `/drones/${encodeURIComponent(selected)}/job`, {
            plugin: plannedMission.plugin,
            args: plannedMission.args,
          });
          return { message: j?.text || 'job started' };
        } catch (err) {
          if (
            plannedMission.plugin === 'patrol' &&
            err instanceof FleetError &&
            (err.status === 502 || err.status === 503)
          ) {
            return command(selected, 'patrol', plannedMission.args);
          }
          throw err;
        }
      });
      if (ok) navigate(`/fly/${encodeURIComponent(selected)}`);
    } else {
      const ok = await run('Take off', () => command(selected, 'takeoff', { altitude: 50 }));
      if (ok) navigate(`/fly/${encodeURIComponent(selected)}`);
    }
  };

  const { OctagonAlert, TriangleAlert, ArrowLeft, Lock, Play } = Icons;

  const renderCheckRow = (row: GroupedRow) => {
    const isOpen = !!expanded[row.id];
    return (
      <CheckRow
        key={row.id}
        state={row.checkState}
        label={row.sentence}
        detail={row.subDetail}
        expanded={isOpen}
        onToggle={() => toggleExpand(row.id)}
        checkId={row.id}
        apiOk={row.apiOk}
      >
        <div className="mono">{row.rawDetail}</div>

        {isAdmin && row.id === 'software' && (
          <div className="v1-pf-admin-actions">
            <Button size="sm" variant="accent" onClick={freezeRelease} disabled={actionBusy}>
              Freeze current software release
            </Button>
            <Button size="sm" onClick={toggleBvlosMode} disabled={actionBusy}>
              {pf?.bvlos_mode ? 'Turn BVLOS Mode OFF' : 'Turn BVLOS Mode ON'}
            </Button>
          </div>
        )}

        {isAdmin && row.id === 'geofence' && (
          <div className="v1-pf-admin-actions">
            <Button size="sm" variant="accent" onClick={syncFence} disabled={actionBusy}>
              Sync geofence to drones
            </Button>
            <Button size="sm" onClick={() => navigate('/settings')}>
              Edit geofence in Settings
            </Button>
          </div>
        )}

        {isAdmin && row.id === 'remote_id' && row.verdict !== 'PASS' && (
          <div className="v1-pf-admin-actions">
            <input
              type="text"
              className="ui-input"
              placeholder="Module name"
              value={ridModule}
              onChange={e => setRidModule(e.target.value)}
            />
            <input
              type="text"
              className="ui-input mono"
              placeholder="Serial"
              value={ridSerial}
              onChange={e => setRidSerial(e.target.value)}
            />
            <Button
              size="sm"
              variant="accent"
              onClick={attestRemoteId}
              disabled={actionBusy || !ridModule.trim() || !ridSerial.trim()}
            >
              Attest Remote ID
            </Button>
          </div>
        )}
      </CheckRow>
    );
  };

  return (
    <div className="v1-screen" data-testid="bvlos-preflight">
      {/* Blurred, dimmed satellite map background */}
      <div className="v1-pf-bgmap" aria-hidden="true">
        <FleetMap
          drones={fleet.drones}
          names={fleet.names}
          readinessMap={readinessMap}
          selected={selected}
          onSelect={() => {}}
          fence={mapFence}
          compact
          hideTools
          vignette={false}
          defaultFollow={false}
        />
      </div>

      {/* P1: Center Floating StepBar (Step 2 current, Step 1 done & clickable) */}
      <Glass float className="v1-stepbar-float">
        <StepBar
          current={1}
          clickableSteps={[0]}
          onStepClick={idx => idx === 0 && navigate('/plan')}
        />
      </Glass>

      {/* C1..C5: Centered Floating Preflight Checklist Panel */}
      <Glass float role="region" aria-label="Preflight Checklist" className="v1-pf-panel">
        <div className="v1-pf-header">
          <div>
            <h2 className="v1-pf-title">
              Preflight · <span className="mono">{selected || '—'}</span>
            </h2>
            <div className="v1-pf-sub">
              {plannedMission ? plannedMission.summaryLabel : 'Manual takeoff (50 m above Home)'} · Site:{' '}
              {plannedMission?.site || '—'} · Pilot: {operator} · Safety pilot: <span className="mono">—</span>
              {pf && (
                <span className="v1-muted">
                  {' '}
                  · BVLOS {pf.bvlos_mode ? 'ON' : 'off'} · release{' '}
                  <span className="mono">{pf.manifest?.release || '—'}</span>
                </span>
              )}
            </div>
          </div>

          <div className="v1-pf-chips">
            {blockCount > 0 && (
              <Chip tone="crit" icon={<OctagonAlert className="ui-icon--sm" />}>
                <span className="mono">{blockCount}</span> {blockCount === 1 ? 'item blocks' : 'items block'} launch
              </Chip>
            )}
            {warnCount > 0 && (
              <Chip tone="warn" icon={<TriangleAlert className="ui-icon--sm" />}>
                <span className="mono">{warnCount}</span> {warnCount === 1 ? 'warning' : 'warnings'}
              </Chip>
            )}
            <Chip tone="ok">
              <span className="mono">{passCount}</span> passed
            </Chip>
          </div>
        </div>

        {/* C2: 4-Group Checklist in 2 Columns */}
        <div className="v1-pf-grid">
          <div>
            <Section>Aircraft</Section>
            <div>{groups.aircraft.map(renderCheckRow)}</div>

            <Section>Mission and area</Section>
            <div>{groups.missionAndArea.map(renderCheckRow)}</div>
          </div>

          <div>
            <Section>Safety and legal</Section>
            <div>{groups.safetyAndLegal.map(renderCheckRow)}</div>

            <Section>Airspace and weather</Section>
            <div>{groups.airspaceAndWeather.map(renderCheckRow)}</div>

            {/* C4: Warning Acceptance */}
            {warnCount > 0 && (
              <label className="v1-pf-accept-box">
                <input
                  type="checkbox"
                  checked={warningsAccepted}
                  onChange={e => setWarningsAccepted(e.target.checked)}
                  disabled={isViewer}
                />
                <span>
                  I&apos;ve read the <b className="mono">{warnCount}</b> warning{warnCount === 1 ? '' : 's'} and accept
                  them for this flight
                </span>
              </label>
            )}
          </div>
        </div>

        {/* C5: Footer & Authorize & Start */}
        <div className="v1-pf-footer">
          <Button onClick={() => navigate('/plan')}>
            <ArrowLeft className="ui-icon" />
            Back to plan
          </Button>
          <span className="v1-muted">
            {authorizeDisabledReason
              ? 'Launch unlocks when nothing blocks and warnings are accepted.'
              : 'All blocking checks passed — ready to authorize launch.'}
          </span>
          <Button
            variant={authorizeDisabledReason ? 'accent' : 'primary'}
            size="lg"
            disabled={!!authorizeDisabledReason}
            disabledReason={authorizeDisabledReason}
            onClick={authorizeAndStart}
          >
            {authorizeDisabledReason ? <Lock className="ui-icon" /> : <Play className="ui-icon" />}
            Authorize &amp; start · <span className="mono">{selected || '—'}</span> ·{' '}
            {plannedMission?.title || 'Takeoff'}
          </Button>
        </div>
      </Glass>
    </div>
  );
};

export default PreflightScreen;
