// M7 Settings Screen (Admin Only):
// - Full-bleed satellite map with floating glass panels
// - G1 Left floating section navigation: Sites and geofences · Drones · People and roles · Plugins · Diagnostics
// - G2..G5 Floating Sites card, top-right Geofence drawbar, and bottom-right Site Rules panel wired to /api/v1/geofence
// - Drones, People and roles, Plugins, and Diagnostics rendered in floating glass admin panels
import React, { useEffect, useState } from 'react';
import { api, FleetSnapshot } from '../api/fleet';
import {
  Button,
  Card,
  EmptyState,
  Glass,
  Icons,
  NavItem,
  Section,
  SelectField,
  StatusBadge,
  ToolBar,
  UnitInput,
} from '../components/ui';
import { useRouter } from '../router';
import FleetMap, { MapFence } from './FleetMap';
import { FenceInfo } from './GeofenceAdmin';
import OperatorAdmin from './OperatorAdmin';
import PluginAdmin from './PluginAdmin';
import DevState from './DevState';
import {
  ceilingOf,
  DroneReadiness,
  DRONEOS_MAX_ALT_M,
  PreflightData,
  PX4_PARAM_NOT_REPORTED,
  px4Failsafe,
} from './status';
import { homeOf, LatLon, toLatLon, toLocal } from './geo';
import type { Shape } from './apps/registry';
import type { PluginInfo } from './apps/sandbox';
import type { NE } from './surveyPlan';

type SettingsSection = 'sites' | 'drones' | 'people' | 'plugins' | 'diagnostics';

interface Spot {
  name: string;
  at: NE;
  alt_m: number;
}

const r1 = (v: number) => Math.round(v * 10) / 10;
const nextSpotName = (xs: Spot[]) => {
  let i = 1;
  while (xs.some(x => x.name === 'R' + i)) i++;
  return 'R' + i;
};

interface SettingsScreenProps {
  fleet: FleetSnapshot;
  selected: string;
  onSelect: (name: string) => void;
  operator: string;
  role: string;
  readinessMap: Record<string, DroneReadiness>;
  preflightByDrone: Record<string, PreflightData>;
  onRefreshPreflight: (drone: string) => void;
  fenceInfo: FenceInfo | null;
  onReloadFence: () => void;
  plugins: PluginInfo[];
  onReloadPlugins: () => void;
  onNotify: (msg: string, ok: boolean) => void;
}

const SettingsScreen: React.FC<SettingsScreenProps> = ({
  fleet,
  selected,
  onSelect,
  operator,
  role,
  readinessMap,
  preflightByDrone,
  onRefreshPreflight,
  fenceInfo,
  onReloadFence,
  plugins,
  onReloadPlugins,
  onNotify,
}) => {
  const { navigate } = useRouter();
  const isAdmin = role === 'admin';
  const [section, setSection] = useState<SettingsSection>('sites');

  // Geofence editor state
  const [editing, setEditing] = useState(false);
  const [dirty, setDirty] = useState(false);
  const [placingSpot, setPlacingSpot] = useState(false);
  const [origin, setOrigin] = useState<LatLon | null>(null);
  const [whereText, setWhereText] = useState('');
  const [inc, setInc] = useState<NE[]>([]);
  const [exc, setExc] = useState<NE[][]>([]);
  const [maxAlt, setMaxAlt] = useState(60);
  const [cruiseFloor, setCruiseFloor] = useState(0);
  const [rtlAlt, setRtlAlt] = useState(30);
  const [spots, setSpots] = useState<Spot[]>([]);
  const [busy, setBusy] = useState(false);

  // Drones / BVLOS admin state
  const [bvlosInfo, setBvlosInfo] = useState<any>(null);
  const [ridMod, setRidMod] = useState('');
  const [ridSer, setRidSer] = useState('');

  useEffect(() => {
    if (!isAdmin || section !== 'drones') return;
    api('GET', '/bvlos').then(setBvlosInfo).catch(() => {});
  }, [isAdmin, section]);

  const f = fenceInfo?.fence || null;
  const selDrone = fleet.drones[selected];
  const droneHome = homeOf(selDrone);

  useEffect(() => {
    if (editing || !f) return;
    setMaxAlt(f.max_altitude_m);
    setCruiseFloor(f.min_cruise_altitude_m ?? 0);
    setRtlAlt(f.rtl_return_alt_m ?? Math.min(f.max_altitude_m, 30));
  }, [f, editing]);

  const {
    MapPinned,
    Plane,
    Users,
    Puzzle,
    Activity,
    Plus,
    Eraser,
    Save,
    ArrowLeft,
  } = Icons;

  if (!isAdmin) {
    return (
      <div className="v1-screen v1-centered-guard">
        <Glass className="v1-guard-card">
          <EmptyState
            title="Settings restricted to administrators"
            detail="Pilots and viewers do not have access to system settings."
          />
          <Button variant="primary" onClick={() => navigate('/fleet')}>
            <ArrowLeft className="ui-icon" />
            Back to Fleet
          </Button>
        </Glass>
      </div>
    );
  }

  const startEditingFence = () => {
    let ref: LatLon | null = null;
    if (f && f.inclusion.length > 0) {
      const n = f.inclusion.length;
      ref = {
        lat: f.inclusion.reduce((s, p) => s + p[0], 0) / n,
        lon: f.inclusion.reduce((s, p) => s + p[1], 0) / n,
      };
    } else {
      const m = whereText.match(/^\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*$/);
      ref = m ? { lat: Number(m[1]), lon: Number(m[2]) } : droneHome;
    }
    if (!ref) {
      onNotify('Enter site origin as "lat, lon" or select an online drone with GPS fix.', false);
      return;
    }
    const homeRef = ref;
    setOrigin(homeRef);
    const loc = (p: [number, number]): NE => {
      const q = toLocal(homeRef, { lat: p[0], lon: p[1] });
      return [r1(q.north), r1(q.east)];
    };
    if (f) {
      setInc(f.inclusion.map(loc));
      setExc(f.exclusions.map(x => x.map(loc)));
      setMaxAlt(f.max_altitude_m);
      setCruiseFloor(f.min_cruise_altitude_m ?? 0);
      setRtlAlt(f.rtl_return_alt_m ?? Math.min(f.max_altitude_m, 30));
      setSpots(
        (f.rally_points || []).map(rp => ({
          name: rp.name,
          at: loc([rp.lat, rp.lon]),
          alt_m: rp.alt_m ?? 0,
        }))
      );
    } else {
      setInc([
        [45, -45],
        [45, 45],
        [-45, 45],
        [-45, -45],
      ]);
      setExc([]);
      setMaxAlt(60);
      setCruiseFloor(0);
      setRtlAlt(30);
      setSpots([]);
    }
    setPlacingSpot(false);
    setEditing(true);
    setDirty(false);
  };

  const cancelEditing = () => {
    setEditing(false);
    setDirty(false);
    setPlacingSpot(false);
    setOrigin(null);
  };

  const saveFence = async () => {
    if (!origin) return;
    const ll = (p: NE): [number, number] => {
      const q = toLatLon(origin, p[0], p[1]);
      return [q.lat, q.lon];
    };
    setBusy(true);
    try {
      await api('PUT', '/geofence', {
        inclusion: inc.map(ll),
        exclusions: exc.map(x => x.map(ll)),
        max_altitude_m: maxAlt,
        min_cruise_altitude_m: cruiseFloor,
        rtl_return_alt_m: rtlAlt,
        rally_points: spots.map(sp => {
          const [lat, lon] = ll(sp.at);
          return { name: sp.name, lat, lon, alt_m: sp.alt_m };
        }),
      });
      onNotify('Geofence saved and queued for PX4 onboard sync.', true);
      setEditing(false);
      setDirty(false);
      setPlacingSpot(false);
      setOrigin(null);
      onReloadFence();
      [2000, 5000, 9000].forEach(ms => setTimeout(onReloadFence, ms));
    } catch (e: any) {
      onNotify(String(e?.message || e), false);
    }
    setBusy(false);
  };

  const syncFenceToDrones = async () => {
    setBusy(true);
    try {
      await api('POST', '/geofence/sync');
      onNotify('Triggered onboard geofence sync across fleet.', true);
      onReloadFence();
      [2000, 5000].forEach(ms => setTimeout(onReloadFence, ms));
    } catch (e: any) {
      onNotify(String(e?.message || e), false);
    }
    setBusy(false);
  };

  const deleteFence = async () => {
    if (!window.confirm("Remove the property geofence? Drones keep only PX4's default cylinder.")) return;
    setBusy(true);
    try {
      await api('DELETE', '/geofence');
      onNotify('Property geofence removed.', true);
      cancelEditing();
      onReloadFence();
    } catch (e: any) {
      onNotify(String(e?.message || e), false);
    }
    setBusy(false);
  };

  const editOverlays: Shape[] = editing
    ? [
        { type: 'route', id: 'inc', points: inc, editable: true, closed: true, color: 'var(--status-warn-solid)' },
        ...exc.map((x, i) => ({
          type: 'route' as const,
          id: 'exc' + i,
          points: x,
          editable: true,
          closed: true,
          color: 'var(--status-danger-solid)',
        })),
        ...spots.map((sp, i) => ({
          type: 'route' as const,
          id: 'rally' + i,
          points: [sp.at],
          labels: [sp.name],
          editable: true,
          closed: false,
          kind: 'active' as const,
          color: 'var(--status-ok-solid)',
        })),
      ]
    : [];

  const handleFenceShape = (
    sh: Shape,
    ev: { kind: 'click' } | { kind: 'edit'; points: Array<[number, number]> }
  ) => {
    if (ev.kind !== 'edit') return;
    setDirty(true);
    if (sh.id === 'inc') {
      setInc(ev.points);
    } else if (sh.id?.startsWith('exc')) {
      const idx = Number(sh.id.slice(3));
      setExc(xs => xs.map((x, k) => (k === idx ? ev.points : x)).filter(x => x.length >= 3));
    } else if (sh.id?.startsWith('rally')) {
      const idx = Number(sh.id.slice(5));
      setSpots(xs =>
        ev.points.length
          ? xs.map((x, k) => (k === idx ? { ...x, at: ev.points[0] } : x))
          : xs.filter((_, k) => k !== idx)
      );
    }
  };

  const handleMapClick = (ll: LatLon) => {
    if (!editing || !placingSpot || !origin) return;
    const q = toLocal(origin, ll);
    setSpots(xs => [...xs, { name: nextSpotName(xs), at: [r1(q.north), r1(q.east)], alt_m: 0 }]);
    setPlacingSpot(false);
    setDirty(true);
  };

  const appliesDrones = Object.entries(fenceInfo?.drones || {})
    .filter(([, s]) => s.applies)
    .map(([n]) => n);

  // What PX4 does at the fence (live GF_ACTION per drone); one line when every drone agrees.
  const fenceActionDrones = appliesDrones.length ? appliesDrones : selected ? [selected] : [];
  const fenceActions = fenceActionDrones.map(n => ({ n, text: px4Failsafe(fleet.drones[n], 'geofence').text }));
  // Site ceiling bound: the lowest live PX4 GF_MAX_VER_DIST among those drones; DroneOS's bound when none reports one
  const pxCeilings = fenceActionDrones
    .map(n => ceilingOf(fleet.drones[n], null))
    .filter((v): v is number => v != null);
  const maxAltBound = pxCeilings.length
    ? { m: Math.min(...pxCeilings), source: 'PX4 ceiling (GF_MAX_VER_DIST)' }
    : { m: DRONEOS_MAX_ALT_M, source: 'DroneOS bound' };
  const maxAltError =
    !Number.isFinite(maxAlt) || maxAlt < 5
      ? 'Max altitude must be at least 5 m'
      : maxAlt > maxAltBound.m
      ? `${maxAlt} m is above the ${maxAltBound.m} m ${maxAltBound.source}`
      : undefined;
  const fenceActionText = !fenceActions.length
    ? PX4_PARAM_NOT_REPORTED
    : new Set(fenceActions.map(a => a.text)).size === 1
    ? fenceActions[0].text
    : fenceActions.map(a => `${a.n}: ${a.text}`).join('; ');

  const staticFence: MapFence | null =
    !editing && f ? { polygon: f.inclusion, exclusions: f.exclusions } : null;

  return (
    <div className="v1-screen">
      {/* Full-bleed Satellite Map */}
      <FleetMap
        drones={fleet.drones}
        names={fleet.names}
        hideDroneMarkers={section === 'sites'}
        readinessMap={readinessMap}
        selected={selected}
        onSelect={onSelect}
        onMapClick={section === 'sites' ? handleMapClick : undefined}
        clickHint={
          section === 'sites' && editing
            ? placingSpot
              ? 'Click clear ground inside the geofence to add a backup landing spot (Rally Point)'
              : 'Drag amber corners to edit property boundary · drag + to insert corner · right-click to remove'
            : null
        }
        fence={staticFence}
        overlays={section === 'sites' ? editOverlays : []}
        onShape={handleFenceShape}
        origin={origin}
        defaultFollow={false}
        homeLabel={section === 'sites' ? 'Home' : null}
        hideTools={section !== 'sites'}
        toolsClassName="fm-tools--settings"
      />

      {/* G1: Left Floating Settings Navigation */}
      <Glass float role="navigation" aria-label="Settings Sections" className="v1-settings-nav">
        <Section className="v1-settings-nav-heading">Settings</Section>

        <NavItem
          icon={<MapPinned className="ui-icon" />}
          active={section === 'sites'}
          onClick={() => setSection('sites')}
        >
          Sites and geofences
        </NavItem>
        <NavItem
          icon={<Plane className="ui-icon" />}
          active={section === 'drones'}
          onClick={() => setSection('drones')}
        >
          Drones
        </NavItem>
        <NavItem
          icon={<Users className="ui-icon" />}
          active={section === 'people'}
          onClick={() => setSection('people')}
        >
          People and roles
        </NavItem>
        <NavItem
          icon={<Puzzle className="ui-icon" />}
          active={section === 'plugins'}
          onClick={() => setSection('plugins')}
        >
          Plugins
        </NavItem>
        <NavItem
          icon={<Activity className="ui-icon" />}
          active={section === 'diagnostics'}
          onClick={() => setSection('diagnostics')}
        >
          Diagnostics
        </NavItem>

        <div className="v1-settings-nav-foot">
          Admins only. Every change is logged with your name ({operator}).
        </div>
      </Glass>

      {/* Section 1: Sites & Geofences (06-settings layout) */}
      {section === 'sites' && (
        <>
          {/* G2: Floating Sites Card */}
          <Glass float role="region" aria-label="Sites" className="v1-sites-panel">
            <div className="v1-rail-head">
              <Section className="v1-rail-heading">
                Sites (<span className="mono">{f ? 1 : 0}</span>)
              </Section>
              <Button
                size="sm"
                disabled
                disabledReason="Multi-site management is not in the Fleet API yet (—)"
              >
                <Plus className="ui-icon--sm" />
                New site
              </Button>
            </div>

            <Card
              selected
              title="Property geofence"
              status={<StatusBadge state={f ? 'ok' : 'stale'} label={f ? 'ACTIVE' : 'NONE'} />}
              sub={
                f ? (
                  <>
                    <span className="mono">{f.inclusion.length}</span> corners · ceiling{' '}
                    <span className="mono">{f.max_altitude_m} m</span> ·{' '}
                    <span className="mono">{appliesDrones.length}</span>{' '}
                    {appliesDrones.length === 1 ? 'drone' : 'drones'}
                  </>
                ) : (
                  'No polygon geofence saved (PX4 default cylinder active)'
                )
              }
            >
              {Object.entries(fenceInfo?.drones || {}).some(([, st]) => st.applies) && (
                <div className="v1-sites-sync-pills">
                  {Object.entries(fenceInfo?.drones || {}).map(([n, st]) => {
                    if (!st.applies) return null;
                    if (st.onboard) {
                      return <StatusBadge key={n} state="ok" label={`${n} · SYNCED`} />;
                    }
                    if (st.onboard_error) {
                      return (
                        <StatusBadge
                          key={n}
                          state="crit"
                          label={`${n} · ERROR`}
                          title={st.onboard_error}
                        />
                      );
                    }
                    return <StatusBadge key={n} state="warn" label={`${n} · SYNCING`} />;
                  })}
                </div>
              )}
            </Card>

            {!f && !editing && (
              <div className="v1-sites-origin">
                <label className="v1-field-cap">Initial origin (optional lat, lon)</label>
                <input
                  type="text"
                  className="ui-input mono"
                  placeholder="blank = selected drone Home"
                  value={whereText}
                  onChange={e => setWhereText(e.target.value)}
                />
              </div>
            )}
          </Glass>

          {/* G3: Top-Right Floating Geofence Drawbar */}
          <ToolBar float className="v1-settings-drawbar" aria-label="Geofence tools">
            {!editing ? (
              <>
                <Button size="sm" variant="accent" onClick={startEditingFence}>
                  {f ? 'Edit corners' : 'Draw geofence'}
                </Button>
                <Button size="sm" variant="ghost" onClick={syncFenceToDrones} disabled={!f || busy}>
                  Sync to drones
                </Button>
                <Button size="sm" variant="ghost" onClick={deleteFence} disabled={!f || busy}>
                  <Eraser className="ui-icon--sm" />
                  Clear
                </Button>
              </>
            ) : (
              <>
                <Button size="sm" variant="accent">
                  Edit corners
                </Button>
                <Button
                  size="sm"
                  variant="ghost"
                  onClick={() => {
                    setExc(xs => [
                      ...xs,
                      [
                        [10, -10],
                        [10, 10],
                        [-10, 10],
                        [-10, -10],
                      ],
                    ]);
                    setDirty(true);
                  }}
                >
                  <Plus className="ui-icon--sm" />
                  No-fly area
                </Button>
                <Button
                  size="sm"
                  variant={placingSpot ? 'accent' : 'ghost'}
                  disabled={spots.length >= 5}
                  onClick={() => setPlacingSpot(p => !p)}
                >
                  {placingSpot ? 'Click map…' : '+ Backup spot'}
                </Button>
                {f && (
                  <Button size="sm" variant="ghost" onClick={deleteFence} disabled={busy}>
                    <Eraser className="ui-icon--sm" />
                    Clear
                  </Button>
                )}
              </>
            )}
          </ToolBar>

          {/* G4 + G5: Bottom-Right Floating Site Rules Panel */}
          <Glass float role="region" aria-label="Site Rules" className="v1-sites-rules">
            <div className="v1-rail-head">
              <Section className="v1-rail-heading">Property site · rules</Section>
              {editing && dirty && <StatusBadge state="warn" label="UNSAVED CHANGES" />}
            </div>

            <div className="v1-rules-grid">
              <div className="v1-rule-cell">
                <label className="v1-field-cap">Site name</label>
                <input
                  type="text"
                  className="ui-input"
                  value="—"
                  disabled
                  title="Named sites are not stored in the Fleet API yet"
                />
              </div>

              <div className="v1-rule-cell">
                <label className="v1-field-cap">Max altitude</label>
                <UnitInput
                  type="number"
                  min={5}
                  max={maxAltBound.m}
                  unit="m above Home"
                  disabled={!editing}
                  value={maxAlt}
                  aria-label="Max altitude"
                  aria-invalid={!!maxAltError}
                  title={`Max ${maxAltBound.m} m above Home (${maxAltBound.source})`}
                  onChange={e => {
                    setMaxAlt(Number(e.target.value) || 0);
                    setDirty(true);
                  }}
                />
                {editing && maxAltError && (
                  <small className="v1-field-error" role="alert" data-testid="max-alt-error">
                    {maxAltError}
                  </small>
                )}
              </div>

              <div className="v1-rule-cell">
                <label className="v1-field-cap">Min cruise floor · warn dist (—)</label>
                <UnitInput
                  type="number"
                  min={0}
                  max={Math.max(0, maxAlt - 1)}
                  unit="m"
                  disabled={!editing}
                  value={cruiseFloor}
                  onChange={e => {
                    setCruiseFloor(Math.max(0, Math.min(maxAlt - 1, Number(e.target.value) || 0)));
                    setDirty(true);
                  }}
                />
              </div>

              <div className="v1-rule-cell">
                <label className="v1-field-cap">If the fence is crossed</label>
                <input
                  type="text"
                  className="ui-input"
                  value={fenceActionText}
                  title={fenceActionText}
                  aria-label="If the fence is crossed"
                  disabled
                />
              </div>

              <div className="v1-rule-cell">
                <label className="v1-field-cap">Return-home altitude</label>
                <UnitInput
                  type="number"
                  min={2}
                  max={maxAlt}
                  unit="m above Home"
                  disabled={!editing}
                  value={rtlAlt}
                  onChange={e => {
                    setRtlAlt(Math.max(2, Math.min(maxAlt, Number(e.target.value) || 30)));
                    setDirty(true);
                  }}
                />
              </div>

              <div className="v1-rule-cell">
                <label className="v1-field-cap">Drones allowed here</label>
                <input
                  type="text"
                  className="ui-input mono"
                  value={appliesDrones.length ? appliesDrones.join(', ') : '—'}
                  disabled
                />
              </div>
            </div>

            <div className="v1-rules-footer">
              <span className="v1-muted">
                Drones already flying keep the old fence until they land.
              </span>
              <div className="v1-spacer" />
              {editing ? (
                <>
                  <Button onClick={cancelEditing} disabled={busy}>
                    Cancel
                  </Button>
                  <Button
                    variant="primary"
                    disabled={busy || inc.length < 3 || rtlAlt < cruiseFloor || !!maxAltError}
                    disabledReason={
                      maxAltError
                        ? maxAltError
                        : inc.length < 3
                        ? 'Need at least 3 corners'
                        : rtlAlt < cruiseFloor
                        ? 'Return-home altitude must be >= cruise floor'
                        : undefined
                    }
                    onClick={saveFence}
                  >
                    <Save className="ui-icon" />
                    Save site
                  </Button>
                </>
              ) : (
                <Button variant="primary" onClick={startEditingFence}>
                  <Save className="ui-icon" />
                  {f ? 'Edit site' : 'Create site'}
                </Button>
              )}
            </div>
          </Glass>
        </>
      )}

      {/* Section 2: Drones & BVLOS Gate */}
      {section === 'drones' && (
        <Glass float role="region" aria-label="Drones and BVLOS" className="v1-settings-modal">
          <Section>BVLOS waiver gate &amp; release freeze</Section>
          <div className="v1-settings-bar-row">
            <StatusBadge
              state={bvlosInfo?.enabled ? 'info' : 'stale'}
              label={bvlosInfo?.enabled ? 'BVLOS MODE ON' : 'BVLOS MODE OFF'}
            />
            <StatusBadge
              state={bvlosInfo?.frozen ? 'ok' : 'warn'}
              label={bvlosInfo?.frozen ? `FROZEN · ${bvlosInfo?.manifest?.release}` : 'UNFROZEN'}
            />
            <Button
              size="sm"
              variant="accent"
              onClick={async () => {
                try {
                  const st = await api('POST', '/bvlos', { enabled: !bvlosInfo?.enabled });
                  setBvlosInfo((prev: any) => ({ ...prev, enabled: st.enabled }));
                  onNotify(`BVLOS Mode ${st.enabled ? 'ON' : 'off'}`, true);
                } catch (e: any) {
                  onNotify(String(e.message || e), false);
                }
              }}
            >
              {bvlosInfo?.enabled ? 'Turn BVLOS Mode OFF' : 'Turn BVLOS Mode ON'}
            </Button>
            <Button
              size="sm"
              onClick={async () => {
                try {
                  const m = await api('POST', '/bvlos/freeze');
                  onNotify(`Froze release ${m.release}`, true);
                  api('GET', '/bvlos').then(setBvlosInfo).catch(() => {});
                } catch (e: any) {
                  onNotify(String(e.message || e), false);
                }
              }}
            >
              Freeze active software SHA
            </Button>
            {bvlosInfo?.frozen && (
              <Button
                size="sm"
                onClick={async () => {
                  await api('DELETE', '/bvlos/freeze');
                  onNotify('Unfroze release manifest', true);
                  api('GET', '/bvlos').then(setBvlosInfo).catch(() => {});
                }}
              >
                Unfreeze
              </Button>
            )}
          </div>

          <Section>Drones &amp; Remote ID attestation</Section>
          {fleet.names.length === 0 ? (
            <EmptyState title="No drones connected" />
          ) : (
            fleet.names.map(n => {
              const dr = fleet.drones[n];
              const pf = preflightByDrone[n];
              const rid = pf?.checks.find(c => c.id === 'remote_id');
              return (
                <div key={n} className="v1-drone-admin-row">
                  <div>
                    <strong className="mono">{n}</strong>{' '}
                    <StatusBadge
                      state={dr?.online ? 'ok' : 'stale'}
                      label={dr?.online ? 'ONLINE' : 'OFFLINE'}
                    />
                    <div className="v1-muted">
                      Build: <span className="mono">{dr?.capabilities?.drone_core_build || '—'}</span> · Modes:{' '}
                      {dr?.capabilities?.modes?.map(m => m.name).join(', ') || '—'}
                    </div>
                    <div className="v1-muted">Remote ID: {rid?.detail || '—'}</div>
                  </div>
                  <div className="v1-inline-pair">
                    <input
                      type="text"
                      className="ui-input"
                      placeholder="DoC Module"
                      value={ridMod}
                      onChange={e => setRidMod(e.target.value)}
                    />
                    <input
                      type="text"
                      className="ui-input mono"
                      placeholder="Serial"
                      value={ridSer}
                      onChange={e => setRidSer(e.target.value)}
                    />
                    <Button
                      size="sm"
                      variant="accent"
                      disabled={!ridMod.trim() || !ridSer.trim()}
                      onClick={async () => {
                        try {
                          await api('POST', `/bvlos/remote_id/${encodeURIComponent(n)}`, {
                            module: ridMod.trim(),
                            serial: ridSer.trim(),
                          });
                          onNotify(`Attested Remote ID on ${n}`, true);
                          onRefreshPreflight(n);
                        } catch (e: any) {
                          onNotify(String(e.message || e), false);
                        }
                      }}
                    >
                      Attest
                    </Button>
                  </div>
                </div>
              );
            })
          )}
        </Glass>
      )}

      {/* Section 3: People and Roles */}
      {section === 'people' && (
        <Glass float role="region" aria-label="People and Roles" className="v1-settings-modal">
          <OperatorAdmin me={operator} note={onNotify} />
        </Glass>
      )}

      {/* Section 4: Plugins */}
      {section === 'plugins' && (
        <Glass float role="region" aria-label="Plugins" className="v1-settings-modal">
          <PluginAdmin plugins={plugins} reload={onReloadPlugins} note={onNotify} />
        </Glass>
      )}

      {/* Section 5: Diagnostics */}
      {section === 'diagnostics' && (
        <Glass float role="region" aria-label="Diagnostics" className="v1-settings-modal">
          <div className="v1-settings-bar-row">
            <Section className="v1-rail-heading">Inspect drone</Section>
            <SelectField
              value={selected}
              onChange={e => onSelect(e.target.value)}
              wrapClassName="v1-select-inline"
              aria-label="Inspect drone"
            >
              {fleet.names.map(n => (
                <option key={n} value={n}>
                  {n}
                </option>
              ))}
            </SelectField>
          </div>
          <DevState
            drone={selected}
            d={fleet.drones[selected]}
            connected={fleet.connected}
            socket={fleet.socket}
          />
        </Glass>
      )}
    </div>
  );
};

export default SettingsScreen;
