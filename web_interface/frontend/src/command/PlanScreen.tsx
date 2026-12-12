// M2 Plan Screen: floating StepBar (P1), floating left Mission Type Tiles & Site/Drone/Saved (P2-P3),
// full-bleed satellite map with draggable geometry & live survey passes + floating drawbar (P4-P5),
// floating right Plugin Settings panel (P6), and floating bottom Check/CTA bar (P7-P8).
import React, { useEffect, useMemo, useState } from 'react';
import { api, FleetSnapshot } from '../api/fleet';
import {
  Button,
  Chip,
  EmptyState,
  FieldRow,
  Glass,
  Icons,
  KeyValue,
  Section,
  SelectField,
  SemanticState,
  StatusBadge,
  StepBar,
  Tile,
  ToolBar,
  UnitInput,
} from '../components/ui';
import { useRouter } from '../router';
import FleetMap, { MapFence } from './FleetMap';
import { cruiseCapOf, DroneReadiness, DRONEOS_MAX_ALT_M, sortDroneNames } from './status';
import { FenceInfo } from './GeofenceAdmin';
import { homeOf, LatLon, NO_HOME, toLocal } from './geo';
import type { AppCtx, JobType, MapHandlers, Shape } from './apps/registry';
import type { PluginInfo } from './apps/sandbox';
import {
  boxPolygon,
  checkPointsAgainstFence,
  NE,
  planSurveyPasses,
  polygonAreaM2,
  polygonEdgesCross,
} from './surveyPlan';

export interface PlannedMission {
  plugin: string;
  pluginName: string;
  title: string;
  site: string;
  altitude: number;
  args: Record<string, any>;
  summaryLabel: string;
  routeValid: boolean;
  fenceOk: boolean;
  altitudeOk: boolean;
  estMinutes: number | null;
}

type DrawTool = 'rectangle' | 'polygon' | 'circle' | 'route';

const CORE_TILES: Array<{ id: string; label: string; hint: string; defaultTool: DrawTool }> = [
  { id: 'inspect', label: 'Inspect', hint: 'Photo grid', defaultTool: 'rectangle' },
  { id: 'patrol', label: 'Patrol', hint: 'Loop a route', defaultTool: 'route' },
  { id: 'search', label: 'Search', hint: 'Expanding sweep', defaultTool: 'route' },
  { id: 'follow', label: 'Follow', hint: 'Track a target', defaultTool: 'circle' },
  { id: 'dispatch', label: 'Dispatch', hint: 'Incident response', defaultTool: 'circle' },
];

interface PlanScreenProps {
  fleet: FleetSnapshot;
  selected: string;
  onSelect: (name: string) => void;
  operator: string;
  role: string;
  readinessMap: Record<string, DroneReadiness>;
  plugins: PluginInfo[];
  externalJobs: JobType[];
  fenceInfo: FenceInfo | null;
  geofenceRadiusM: number | null;
  maxAltitudeConfigM: number | null;   // live PX4 ceiling (or its pin); null = none
  maxSpeedMps: number | null;          // the release's speed cap from GET /config
  busy: boolean;
  appCtx: AppCtx;
  plannedMission: PlannedMission | null;
  onSetPlannedMission: (m: PlannedMission | null) => void;
  onNotify: (msg: string, ok: boolean) => void;
}

const PlanScreen: React.FC<PlanScreenProps> = ({
  fleet,
  selected,
  onSelect,
  role,
  readinessMap,
  plugins,
  externalJobs,
  fenceInfo,
  geofenceRadiusM,
  maxAltitudeConfigM,
  maxSpeedMps,
  appCtx,
  onSetPlannedMission,
  onNotify,
}) => {
  const { navigate } = useRouter();
  const isViewer = role === 'viewer';

  const sortedNames = useMemo(
    () => sortDroneNames(fleet.names, readinessMap),
    [fleet.names, readinessMap]
  );

  const [missionPlugin, setMissionPlugin] = useState<string>('inspect');
  const [tool, setTool] = useState<DrawTool>('rectangle');
  const [showAdvanced, setShowAdvanced] = useState(false);

  const activeFence =
    fenceInfo?.fence && Boolean(selected && fenceInfo.drones[selected]?.applies)
      ? fenceInfo.fence
      : null;
  const fenceFloorM = activeFence
    ? activeFence.min_cruise_altitude_m && activeFence.min_cruise_altitude_m > 0
      ? activeFence.min_cruise_altitude_m
      : 2
    : null;
  const fenceCeilingM = activeFence ? activeFence.max_altitude_m : null;
  const fenceBandMaxM = fenceCeilingM != null ? fenceCeilingM - 5 : null;
  const fenceDefaultAltM =
    fenceFloorM != null && fenceBandMaxM != null
      ? fenceFloorM <= fenceBandMaxM
        ? Math.min(fenceBandMaxM, Math.max(fenceFloorM, 40))
        : fenceFloorM
      : 50;
  const fenceDefaultLookAltM =
    fenceFloorM != null && fenceBandMaxM != null
      ? fenceDefaultAltM - fenceFloorM >= 5
        ? Math.max(fenceFloorM, Math.min(30, fenceDefaultAltM - 5, fenceBandMaxM))
        : fenceDefaultAltM > fenceFloorM
        ? Math.round(((fenceFloorM + fenceDefaultAltM) / 2) * 10) / 10
        : fenceFloorM
      : 30;
  const bandKey = activeFence ? `fence:${fenceFloorM}:${fenceBandMaxM}` : 'nofence';

  // Inspect state
  const [rectCenter, setRectCenter] = useState<NE | null>([30, 0]);
  const [rectLen, setRectLen] = useState(60);
  const [rectWid, setRectWid] = useState(40);
  const [polyPts, setPolyPts] = useState<NE[]>([]);
  const [circleCenter, setCircleCenter] = useState<NE | null>(null);
  const [circleRadius, setCircleRadius] = useState(25);
  const [circleMinutes, setCircleMinutes] = useState(2);
  const [photoEveryM, setPhotoEveryM] = useState(15);
  const [photoEveryS, setPhotoEveryS] = useState(10);
  const [laneSpacing, setLaneSpacing] = useState<number>(0);
  const [altitude, setAltitude] = useState<number>(() => fenceDefaultAltM);
  const [speed, setSpeed] = useState(4);
  const [reportTitle, setReportTitle] = useState('');
  const [siteInput, setSiteInput] = useState('');

  // Patrol / Search route state
  const [routePts, setRoutePts] = useState<NE[]>([]);
  const [patrolLoops, setPatrolLoops] = useState(1);
  const [searchLookAlt, setSearchLookAlt] = useState<number>(() => fenceDefaultLookAltM);
  const [searchLooks, setSearchLooks] = useState(4);
  const [searchSecs, setSearchSecs] = useState(6);

  const prevBandKeyRef = React.useRef<string>(bandKey);
  useEffect(() => {
    if (prevBandKeyRef.current !== bandKey) {
      prevBandKeyRef.current = bandKey;
      setAltitude(fenceDefaultAltM);
      setSearchLookAlt(fenceDefaultLookAltM);
    }
  }, [bandKey, fenceDefaultAltM, fenceDefaultLookAltM]);

  // Follow state
  const [followPt, setFollowPt] = useState<NE | null>(null);
  const [followMinutes, setFollowMinutes] = useState(5);

  // Custom external plugin shapes
  const [extShapes, setExtShapes] = useState<Shape[]>([]);
  const [extHandlers, setExtHandlers] = useState<MapHandlers>({});

  const d = fleet.drones[selected];
  const rd = selected ? readinessMap[selected] : undefined;
  const home = homeOf(d);

  const {
    ScanSearch,
    Route: RouteIcon,
    Search: SearchIcon,
    Crosshair,
    Send,
    Puzzle,
    Eraser,
    ChevronRight,
    ChevronDown,
    Check,
    X,
    ShieldCheck,
    ArrowUpFromLine,
    Timer,
    BatteryMedium,
    Save,
    ArrowRight,
  } = Icons;

  // Load saved patrol route from patrol plugin if available when selecting Patrol. The plugin keeps one route per
  // drone, in N/E metres from that drone's Home: on a drone switch the previous drone's points must not carry over,
  // or launching flies them and saves them as this drone's route.
  const routeDroneRef = React.useRef<string | null>(null);
  useEffect(() => {
    if (missionPlugin !== 'patrol' || !selected) return;
    let alive = true;
    const switched = routeDroneRef.current !== null && routeDroneRef.current !== selected;
    routeDroneRef.current = selected;
    if (switched) setRoutePts([]);
    api<Record<string, { points?: NE[] }>>('GET', '/plugins/patrol/routes')
      .then(r => {
        const pts = r?.[selected]?.points;
        if (alive && Array.isArray(pts) && pts.length > 0) {
          setRoutePts(prev => (prev.length === 0 ? pts : prev));
        }
      })
      .catch(() => {});
    return () => {
      alive = false;
    };
  }, [missionPlugin, selected]);

  const savePatrolRoute = (pts: NE[]) => {
    setRoutePts(pts);
    if (missionPlugin === 'patrol' && selected && !isViewer) {
      api('PUT', `/plugins/patrol/drones/${encodeURIComponent(selected)}/route`, { points: pts }).catch(() => {});
    }
  };

  const selectPlugin = (id: string) => {
    setMissionPlugin(id);
    if (id === 'inspect') setTool('rectangle');
    else if (id === 'patrol' || id === 'search') setTool('route');
    else setTool('circle');
  };

  const tiles = useMemo(() => {
    const known = new Set(CORE_TILES.map(t => t.id));
    const extras = plugins
      .filter(p => !known.has(p.id))
      .map(p => ({ id: p.id, label: p.name || p.id, hint: 'Plugin mission', defaultTool: 'route' as DrawTool }));
    return [...CORE_TILES, ...extras];
  }, [plugins]);

  const isPluginInstalled = (id: string) =>
    plugins.length === 0 ? id === 'inspect' || id === 'patrol' : plugins.some(p => p.id === id);

  const isBuiltinEditor = ['inspect', 'patrol', 'search', 'follow'].includes(missionPlugin);
  const customJobType = !isBuiltinEditor ? externalJobs.find(j => j.id === missionPlugin) : undefined;

  const inspectPoly: NE[] = useMemo(() => {
    if (missionPlugin !== 'inspect') return [];
    if (tool === 'rectangle' && rectCenter) return boxPolygon(rectCenter, rectLen, rectWid);
    if (tool === 'polygon') return polyPts;
    return [];
  }, [missionPlugin, tool, rectCenter, rectLen, rectWid, polyPts]);

  const surveyLanes = useMemo(() => {
    if (missionPlugin !== 'inspect' || (tool !== 'rectangle' && tool !== 'polygon')) return [];
    if (inspectPoly.length < 3 || polygonEdgesCross(inspectPoly)) return [];
    return planSurveyPasses(inspectPoly, altitude, photoEveryM, laneSpacing > 0 ? laneSpacing : null);
  }, [missionPlugin, tool, inspectPoly, altitude, photoEveryM, laneSpacing]);

  const surveyPhotoCount = useMemo(
    () => surveyLanes.reduce((sum, ln) => sum + ln.stations.length, 0),
    [surveyLanes]
  );

  // Map shapes (P4)
  const mapShapes: Shape[] = useMemo(() => {
    if (!isBuiltinEditor) return extShapes;

    if (missionPlugin === 'inspect') {
      if (tool === 'circle') {
        return circleCenter
          ? [
              {
                type: 'circle',
                north: circleCenter[0],
                east: circleCenter[1],
                radius: circleRadius,
                color: 'var(--accent)',
                label: `Orbit r=${circleRadius} m`,
              },
            ]
          : [];
      }

      const shapes: Shape[] = [];
      if (inspectPoly.length >= 3) {
        shapes.push({
          type: 'route',
          id: 'inspect-poly',
          points: inspectPoly,
          editable: true,
          kind: 'active',
          closed: true,
          color: 'var(--accent)',
        });
      } else if (inspectPoly.length > 0) {
        shapes.push({
          type: 'route',
          id: 'inspect-poly',
          points: inspectPoly,
          editable: true,
          kind: 'draft',
          closed: false,
          color: 'var(--accent)',
        });
      }

      // Draw continuous boustrophedon pass polyline + photo stations
      const allTargets: NE[] = [];
      surveyLanes.forEach((ln, idx) => {
        const pts = ln.stations.map(s => s.target);
        if (idx % 2 === 1) pts.reverse();
        pts.forEach(t => allTargets.push(t));
      });
      if (allTargets.length > 1) {
        shapes.push({
          type: 'line',
          id: 'survey-passes',
          points: allTargets,
          dashed: true,
          color: 'var(--text-primary)',
        });
      }
      allTargets.slice(0, 60).forEach((pt, idx) => {
        shapes.push({
          type: 'marker',
          id: `shot-${idx}`,
          north: pt[0],
          east: pt[1],
          color: 'var(--status-ok-solid)',
          label: `Planned photo ${idx + 1}`,
        });
      });
      return shapes;
    }

    if (missionPlugin === 'patrol' || missionPlugin === 'search') {
      return routePts.length
        ? [
            {
              type: 'route',
              id: 'plan-route',
              points: routePts,
              editable: true,
              kind: 'active',
              closed: missionPlugin === 'patrol',
              color: 'var(--accent)',
            },
          ]
        : [];
    }

    if (missionPlugin === 'follow') {
      return followPt
        ? [
            {
              type: 'marker',
              id: 'follow-pt',
              north: followPt[0],
              east: followPt[1],
              color: 'var(--accent)',
              label: `Follow target N${followPt[0]} E${followPt[1]}`,
            },
          ]
        : [];
    }

    return [];
  }, [
    isBuiltinEditor,
    extShapes,
    missionPlugin,
    tool,
    circleCenter,
    circleRadius,
    inspectPoly,
    surveyLanes,
    routePts,
    followPt,
  ]);

  const handleMapClick = (ll: LatLon) => {
    if (!home) {
      onNotify(selected ? `${NO_HOME}: points are placed in meters from it.` : 'Select a drone first', false);
      return;
    }
    const local = toLocal(home, ll);
    const pt: NE = [Math.round(local.north * 10) / 10, Math.round(local.east * 10) / 10];

    if (!isBuiltinEditor) {
      extHandlers.onClick?.({ north: pt[0], east: pt[1] });
      return;
    }

    if (missionPlugin === 'inspect') {
      if (tool === 'rectangle') {
        setRectCenter(pt);
      } else if (tool === 'polygon') {
        setPolyPts(prev => [...prev, pt]);
      } else if (tool === 'circle') {
        setCircleCenter(pt);
      }
    } else if (missionPlugin === 'patrol') {
      savePatrolRoute([...routePts, pt]);
    } else if (missionPlugin === 'search') {
      setRoutePts(prev => [...prev, pt]);
    } else if (missionPlugin === 'follow') {
      setFollowPt(pt);
    }
  };

  const handleShapeEvent = (
    sh: Shape,
    ev: { kind: 'click' } | { kind: 'edit'; points: Array<[number, number]> }
  ) => {
    if (!isBuiltinEditor) {
      extHandlers.onShape?.(sh, ev);
      return;
    }
    if (ev.kind !== 'edit') return;
    if (sh.id === 'inspect-poly') {
      if (tool === 'rectangle') {
        setTool('polygon');
      }
      setPolyPts(ev.points);
    } else if (sh.id === 'plan-route') {
      if (missionPlugin === 'patrol') savePatrolRoute(ev.points);
      else setRoutePts(ev.points);
    }
  };

  const clearDrawing = () => {
    if (missionPlugin === 'inspect') {
      setRectCenter(null);
      setPolyPts([]);
      setCircleCenter(null);
    } else if (missionPlugin === 'patrol') {
      savePatrolRoute([]);
    } else if (missionPlugin === 'search') {
      setRoutePts([]);
    } else if (missionPlugin === 'follow') {
      setFollowPt(null);
    }
  };

  // Live map summary banner (P4)
  const mapSummaryBanner = useMemo(() => {
    if (missionPlugin === 'inspect') {
      if (tool === 'rectangle' && rectCenter) {
        return `${rectLen} × ${rectWid} m · ${surveyLanes.length} passes · ~${surveyPhotoCount} photos`;
      }
      if (tool === 'polygon' && polyPts.length >= 3) {
        return `${polyPts.length} corners · ${Math.round(polygonAreaM2(polyPts))} m² · ${surveyLanes.length} passes · ~${surveyPhotoCount} photos`;
      }
      if (tool === 'circle' && circleCenter) {
        const shots = Math.max(1, Math.floor((circleMinutes * 60) / Math.max(3, photoEveryS)));
        return `Orbit r=${circleRadius} m · ${circleMinutes} min · ~${shots} photos`;
      }
      return 'Click the map to place the inspection area';
    }
    if (missionPlugin === 'patrol') {
      let dist = 0;
      for (let i = 0; routePts.length > 1 && i < routePts.length; i++) {
        const a = routePts[i];
        const b = routePts[(i + 1) % routePts.length];
        dist += Math.hypot(a[0] - b[0], a[1] - b[1]);
      }
      return routePts.length >= 2
        ? `${routePts.length} waypoints · ${Math.round(dist * patrolLoops)} m (${patrolLoops}×)`
        : 'Click the map to add patrol waypoints (need 2+)';
    }
    if (missionPlugin === 'search') {
      return routePts.length > 0
        ? `${routePts.length} look points · scan at ${searchLookAlt} m`
        : 'Click the map to add search look points';
    }
    if (missionPlugin === 'follow') {
      return followPt
        ? `Target N${followPt[0]} E${followPt[1]} · ${followMinutes} min at ${altitude} m`
        : 'Click the map (or select a detected person) to set follow target';
    }
    return null;
  }, [
    missionPlugin,
    tool,
    rectCenter,
    rectLen,
    rectWid,
    polyPts,
    surveyLanes.length,
    surveyPhotoCount,
    circleCenter,
    circleRadius,
    circleMinutes,
    photoEveryS,
    routePts,
    patrolLoops,
    searchLookAlt,
    followPt,
    followMinutes,
    altitude,
  ]);

  // P7 Live Check Strip computation
  const checks = useMemo(() => {
    const maxAlt = activeFence ? fenceBandMaxM! : maxAltitudeConfigM ?? DRONEOS_MAX_ALT_M;
    const minAllowedAlt = activeFence ? fenceFloorM! : missionPlugin === 'inspect' ? 45 : 5;

    let routeOk = false;
    let routeText = 'Draw mission on map';
    let checkPts: NE[] = [];
    let estMinutes: number | null = null;
    let args: Record<string, any> = {};
    let title = reportTitle.trim() || missionPlugin.toUpperCase();

    if (missionPlugin === 'inspect') {
      const common: Record<string, any> = { altitude, speed };
      if (reportTitle.trim()) common.title = reportTitle.trim();
      if (siteInput.trim()) common.site = siteInput.trim();
      if (laneSpacing > 0) common.lane_spacing = laneSpacing;

      if (tool === 'circle') {
        if (circleCenter) {
          routeOk = true;
          routeText = 'Orbit valid';
          checkPts = [
            [circleCenter[0] + circleRadius, circleCenter[1]],
            [circleCenter[0] - circleRadius, circleCenter[1]],
            [circleCenter[0], circleCenter[1] + circleRadius],
            [circleCenter[0], circleCenter[1] - circleRadius],
          ];
          estMinutes = Math.max(1, Math.ceil(circleMinutes + 1));
          args = {
            ...common,
            mode: 'circle',
            north: circleCenter[0],
            east: circleCenter[1],
            radius: circleRadius,
            minutes: circleMinutes,
            photo_every: photoEveryS,
          };
          title = reportTitle.trim() || 'Orbit Inspection';
        }
      } else {
        const poly = tool === 'rectangle' ? inspectPoly : polyPts;
        if (poly.length < 3) {
          routeOk = false;
          routeText = 'Need 3+ corners';
        } else if (polygonEdgesCross(poly)) {
          routeOk = false;
          routeText = 'Outline edges cross';
        } else if (polygonAreaM2(poly) < 25) {
          routeOk = false;
          routeText = 'Area under 25 m²';
        } else if (surveyLanes.length === 0) {
          routeOk = false;
          routeText = 'No passes generated';
        } else {
          routeOk = true;
          routeText = 'Route valid';
          checkPts = [
            ...poly,
            ...surveyLanes.flatMap(l => l.stations.map(s => s.drone)),
          ];
          const stPts = surveyLanes.flatMap(l => l.stations.map(s => s.drone));
          let dist = stPts.length ? Math.hypot(stPts[0][0], stPts[0][1]) : 0;
          for (let i = 1; i < stPts.length; i++) {
            dist += Math.hypot(stPts[i][0] - stPts[i - 1][0], stPts[i][1] - stPts[i - 1][1]);
          }
          if (stPts.length) dist += Math.hypot(stPts[stPts.length - 1][0], stPts[stPts.length - 1][1]);
          estMinutes = Math.max(1, Math.ceil((dist / Math.max(1, speed) + surveyPhotoCount * 2.5 + 40) / 60));
          args =
            tool === 'rectangle' && rectCenter
              ? {
                  ...common,
                  mode: 'survey',
                  north: rectCenter[0],
                  east: rectCenter[1],
                  size: [rectLen, rectWid],
                  photo_every_m: photoEveryM,
                }
              : {
                  ...common,
                  mode: 'survey',
                  outline: poly,
                  photo_every_m: photoEveryM,
                };
          title = reportTitle.trim() || 'Survey Block';
        }
      }
    } else if (missionPlugin === 'patrol') {
      if (routePts.length >= 2) {
        routeOk = true;
        routeText = 'Route valid';
        checkPts = routePts;
        let dist = 0;
        for (let i = 0; i < routePts.length; i++) {
          const a = routePts[i];
          const b = routePts[(i + 1) % routePts.length];
          dist += Math.hypot(a[0] - b[0], a[1] - b[1]);
        }
        estMinutes = Math.max(1, Math.ceil(((dist * patrolLoops) / Math.max(1, speed) + 30) / 60));
        args = { route: routePts, altitude, loops: patrolLoops, speed };
        title = `Patrol (${routePts.length} pts)`;
      } else {
        routeText = 'Need 2+ waypoints';
      }
    } else if (missionPlugin === 'search') {
      if (routePts.length >= 1 && searchLookAlt < altitude) {
        routeOk = true;
        routeText = 'Route valid';
        checkPts = routePts;
        let dist = 0;
        let cur: NE = [0, 0];
        routePts.forEach(p => {
          dist += Math.hypot(p[0] - cur[0], p[1] - cur[1]);
          cur = p;
        });
        dist += Math.hypot(cur[0], cur[1]);
        estMinutes = Math.max(
          1,
          Math.ceil((dist / 5 + routePts.length * (altitude - searchLookAlt + searchLooks * (searchSecs + 4)) + 30) / 60)
        );
        args = {
          points: routePts,
          look_altitude: searchLookAlt,
          altitude,
          looks: searchLooks,
          look_seconds: searchSecs,
        };
        title = `Search (${routePts.length} spots)`;
      } else {
        routeText = searchLookAlt >= altitude ? 'Look alt >= transit alt' : 'Pick 1+ look points';
      }
    } else if (missionPlugin === 'follow') {
      if (followPt) {
        routeOk = true;
        routeText = 'Target valid';
        checkPts = [followPt];
        estMinutes = Math.ceil(followMinutes);
        args = { north: followPt[0], east: followPt[1], altitude, minutes: followMinutes };
        title = 'Follow Target';
      } else {
        routeText = 'Pick follow target';
      }
    }

    const fenceRes = checkPointsAgainstFence(checkPts, home, selected, fenceInfo, geofenceRadiusM);
    const cleanFenceText = fenceRes.label;

    let altState: SemanticState = 'ok';
    let altOk = true;
    let altText = '';

    if (activeFence) {
      const hasExplicitFloor = Boolean(
        activeFence.min_cruise_altitude_m && activeFence.min_cruise_altitude_m > 0
      );
      const floorDesc = hasExplicitFloor
        ? `${minAllowedAlt} m cruise floor`
        : `${minAllowedAlt} m minimum altitude`;
      if (minAllowedAlt > maxAlt) {
        altState = 'crit';
        altOk = false;
        altText = `Fence floor ${minAllowedAlt} m exceeds ${maxAlt} m max (${fenceCeilingM} m ceiling − 5 m margin)`;
      } else if (!Number.isFinite(altitude) || altitude < minAllowedAlt) {
        altState = 'crit';
        altOk = false;
        altText = `${altitude} m is below the ${floorDesc}`;
      } else if (altitude > maxAlt) {
        altState = 'crit';
        altOk = false;
        altText = `${altitude} m exceeds ${maxAlt} m max (${fenceCeilingM} m ceiling − 5 m margin)`;
      } else if (missionPlugin === 'search') {
        if (!Number.isFinite(searchLookAlt) || searchLookAlt < minAllowedAlt) {
          altState = 'crit';
          altOk = false;
          altText = `Look height ${searchLookAlt} m is below the ${floorDesc}`;
        } else if (searchLookAlt > maxAlt) {
          altState = 'crit';
          altOk = false;
          altText = `Look height ${searchLookAlt} m exceeds ${maxAlt} m max (${fenceCeilingM} m ceiling − 5 m margin)`;
        }
      }
    } else if (!Number.isFinite(altitude) || altitude > maxAlt || altitude < minAllowedAlt) {
      altState = 'crit';
      altOk = false;
      altText = `${altitude} m outside ${minAllowedAlt}–${maxAlt} m allowed range${maxAltitudeConfigM == null ? ' (DroneOS bound)' : ''}`;
    } else if (missionPlugin === 'search' && (!Number.isFinite(searchLookAlt) || searchLookAlt < 2 || searchLookAlt > maxAlt)) {
      altState = 'crit';
      altOk = false;
      altText = `Look height ${searchLookAlt} m outside 2–${maxAlt} m allowed range`;
    }

    // Mission speed: inspect up to the release's cap; patrol also up to PX4's cruise speed (MPC_XY_CRUISE)
    const usesSpeed = missionPlugin === 'inspect' || missionPlugin === 'patrol';
    const maxSpeed = missionPlugin === 'patrol' ? cruiseCapOf(d, maxSpeedMps) : maxSpeedMps;
    const maxSpeedSource =
      missionPlugin === 'patrol' && maxSpeed != null && maxSpeed === d?.limits?.mpc_xy_cruise
        ? 'PX4 cruise speed (MPC_XY_CRUISE)'
        : 'release speed limit';
    const speedText = !usesSpeed
      ? ''
      : !Number.isFinite(speed) || speed < 1
      ? `Speed ${speed} m/s is below the 1 m/s minimum`
      : maxSpeed != null && speed > maxSpeed
      ? `Speed ${speed} m/s is above the ${maxSpeed} m/s ${maxSpeedSource}`
      : '';

    return {
      routeOk,
      routeText,
      speedOk: speedText === '',
      speedText,
      maxSpeed,
      fenceOk: fenceRes.ok,
      fenceState: fenceRes.state,
      fenceText: cleanFenceText,
      altOk,
      altState,
      altText,
      maxAlt,
      minAllowedAlt,
      estMinutes,
      args,
      title,
    };
  }, [
    activeFence,
    fenceFloorM,
    fenceCeilingM,
    fenceBandMaxM,
    fenceInfo,
    selected,
    maxAltitudeConfigM,
    maxSpeedMps,
    d,
    reportTitle,
    missionPlugin,
    altitude,
    speed,
    siteInput,
    laneSpacing,
    tool,
    circleCenter,
    circleRadius,
    circleMinutes,
    photoEveryS,
    inspectPoly,
    polyPts,
    surveyLanes,
    surveyPhotoCount,
    rectCenter,
    rectLen,
    rectWid,
    photoEveryM,
    routePts,
    patrolLoops,
    searchLookAlt,
    searchLooks,
    searchSecs,
    followPt,
    followMinutes,
    home,
    geofenceRadiusM,
  ]);

  const hasRedCheck =
    !checks.routeOk || !checks.fenceOk || !checks.altOk || !checks.speedOk || !isPluginInstalled(missionPlugin);

  const continueToPreflight = () => {
    const plugInfo = plugins.find(p => p.id === missionPlugin);
    const planned: PlannedMission = {
      plugin: missionPlugin,
      pluginName: plugInfo?.name || missionPlugin,
      title: checks.title,
      site: siteInput.trim(),
      altitude,
      args: checks.args,
      summaryLabel: `${plugInfo?.name || missionPlugin} “${checks.title}”`,
      routeValid: checks.routeOk,
      fenceOk: checks.fenceOk,
      altitudeOk: checks.altOk,
      estMinutes: checks.estMinutes,
    };
    onSetPlannedMission(planned);
    navigate('/plan/preflight');
  };

  const polyFence =
    fenceInfo?.fence && (fenceInfo.drones[selected]?.applies || !selected)
      ? fenceInfo.fence
      : fenceInfo?.fence || null;
  const mapFence: MapFence | null = polyFence
    ? { polygon: polyFence.inclusion, exclusions: polyFence.exclusions }
    : home && geofenceRadiusM
    ? { center: home, radius: geofenceRadiusM }
    : null;

  const detectedPeople = (d?.detections?.tracks || []).filter(t => t.label === 'person' && t.ground);

  const customPluginCtx: AppCtx = useMemo(
    () => ({
      ...appCtx,
      map: {
        ...appCtx.map,
        draw: (shapes, handlers) => {
          setExtShapes(Array.isArray(shapes) ? shapes : []);
          setExtHandlers(handlers || {});
        },
      },
    }),
    [appCtx]
  );

  const iconForTile = (id: string) => {
    switch (id) {
      case 'inspect':
        return <ScanSearch className="ui-icon" />;
      case 'patrol':
        return <RouteIcon className="ui-icon" />;
      case 'search':
        return <SearchIcon className="ui-icon" />;
      case 'follow':
        return <Crosshair className="ui-icon" />;
      case 'dispatch':
        return <Send className="ui-icon" />;
      default:
        return <Puzzle className="ui-icon" />;
    }
  };

  const pluginTitle = missionPlugin[0].toUpperCase() + missionPlugin.slice(1);

  return (
    <div className="v1-screen">
      {/* P4: Full-bleed Planning Map */}
      <FleetMap
        drones={fleet.drones}
        names={fleet.names}
        readinessMap={readinessMap}
        selected={selected}
        onSelect={onSelect}
        onMapClick={handleMapClick}
        clickHint={!isBuiltinEditor ? extHandlers.clickHint || null : null}
        fence={mapFence}
        overlays={mapShapes}
        onShape={handleShapeEvent}
        defaultFollow={false}
        initialMaxZoom={18}
        homeLabel="Home"
        toolsClassName="fm-tools--plan"
      />

      {/* P1: Center Floating StepBar */}
      <Glass float className="v1-stepbar-float">
        <StepBar
          current={0}
          clickableSteps={[1]}
          onStepClick={idx => idx === 1 && navigate('/plan/preflight')}
        />
      </Glass>

      {/* P5: Floating Map Drawbar */}
      {isBuiltinEditor && (
        <ToolBar float className="v1-plan-drawbar" aria-label="Drawing tools">
          {missionPlugin === 'inspect' && (
            <>
              <Button
                size="sm"
                variant={tool === 'rectangle' ? 'accent' : 'ghost'}
                onClick={() => setTool('rectangle')}
              >
                Rectangle
              </Button>
              <Button
                size="sm"
                variant={tool === 'polygon' ? 'accent' : 'ghost'}
                onClick={() => setTool('polygon')}
              >
                Polygon
              </Button>
              <Button
                size="sm"
                variant={tool === 'circle' ? 'accent' : 'ghost'}
                onClick={() => setTool('circle')}
              >
                Circle
              </Button>
            </>
          )}
          {(missionPlugin === 'patrol' || missionPlugin === 'search') && (
            <Button size="sm" variant="accent">
              Route
            </Button>
          )}
          {missionPlugin === 'follow' && (
            <Button size="sm" variant="accent">
              Target point
            </Button>
          )}
          <Button size="sm" variant="ghost" onClick={clearDrawing}>
            <Eraser className="ui-icon--sm" />
            Clear
          </Button>
        </ToolBar>
      )}

      {/* P4: Live Summary Pill over Map */}
      {mapSummaryBanner && (
        <Glass float className="v1-map-summary-pill">
          {mapSummaryBanner}
        </Glass>
      )}

      {/* P2 + P3: Left Floating Mission Type / Site & Drone / Saved Missions Panel */}
      <Glass float role="region" aria-label="Mission Type and Drone" className="v1-plan-left">
        <Section>Mission type</Section>
        <div className="v1-tile-grid">
          {tiles.map(t => {
            const available = isPluginInstalled(t.id);
            const active = missionPlugin === t.id;
            return (
              <Tile
                key={t.id}
                icon={iconForTile(t.id)}
                label={t.label}
                hint={available ? t.hint : 'Not installed'}
                selected={active}
                disabled={!available}
                title={available ? `Plan ${t.label} mission` : `${t.label} plugin is not installed`}
                onClick={() => selectPlugin(t.id)}
              />
            );
          })}
        </div>

        <Section>Site &amp; drone</Section>
        <div className="v1-stack-sm">
          <SelectField
            disabled
            value="active"
            aria-label="Site"
            title="Named multi-site management is not in the Fleet API yet"
          >
            <option value="active">— (Active geofence)</option>
          </SelectField>

          <SelectField
            value={selected}
            onChange={e => onSelect(e.target.value)}
            aria-label="Drone"
            badge={rd ? <StatusBadge state={rd.badgeState} label={rd.badgeText} /> : undefined}
          >
            {sortedNames.length === 0 && <option value="">No drones connected</option>}
            {sortedNames.map(n => (
              <option key={n} value={n}>
                {n}
              </option>
            ))}
          </SelectField>
        </div>

        <Section>Saved missions</Section>
        <KeyValue label="Templates" value={<span className="mono">—</span>} />
        <div className="v1-panel-note">Saved missions are not in the Fleet API yet.</div>
      </Glass>

      {/* P6: Right Floating Settings Panel */}
      <Glass float role="region" aria-label="Mission Settings" className="v1-plan-right">
        <Section>{pluginTitle} settings</Section>

        {missionPlugin === 'inspect' && (
          <div>
            {tool === 'rectangle' && (
              <FieldRow label="Area">
                <div className="v1-inline-pair">
                  <UnitInput
                    type="number"
                    min={10}
                    max={400}
                    step={5}
                    value={rectLen}
                    onChange={e => setRectLen(Math.max(10, Math.min(400, Number(e.target.value) || 10)))}
                    wrapClassName="v1-unit-compact"
                    aria-label="Rectangle length (m)"
                  />
                  <span className="v1-muted">×</span>
                  <UnitInput
                    type="number"
                    min={10}
                    max={400}
                    step={5}
                    unit="m"
                    value={rectWid}
                    onChange={e => setRectWid(Math.max(10, Math.min(400, Number(e.target.value) || 10)))}
                    wrapClassName="v1-unit-compact"
                    aria-label="Rectangle width (m)"
                  />
                </div>
              </FieldRow>
            )}

            {tool === 'polygon' && (
              <FieldRow label="Area outline">
                <div className="v1-inline-pair">
                  <span className="mono">{polyPts.length}</span>
                  <span className="v1-muted">corners</span>
                  {polyPts.length > 0 && (
                    <Button size="sm" onClick={() => setPolyPts(pts => pts.slice(0, -1))}>
                      Undo
                    </Button>
                  )}
                </div>
              </FieldRow>
            )}

            {tool === 'circle' ? (
              <>
                <FieldRow label="Orbit radius">
                  <UnitInput
                    type="number"
                    min={5}
                    max={100}
                    unit="m"
                    value={circleRadius}
                    onChange={e => setCircleRadius(Math.max(5, Math.min(100, Number(e.target.value) || 5)))}
                  />
                </FieldRow>
                <FieldRow label="Duration">
                  <UnitInput
                    type="number"
                    min={0.5}
                    max={30}
                    step={0.5}
                    unit="min"
                    value={circleMinutes}
                    onChange={e => setCircleMinutes(Math.max(0.5, Math.min(30, Number(e.target.value) || 1)))}
                  />
                </FieldRow>
                <FieldRow label="Photo every">
                  <UnitInput
                    type="number"
                    min={3}
                    max={120}
                    unit="s"
                    value={photoEveryS}
                    onChange={e => setPhotoEveryS(Math.max(3, Math.min(120, Number(e.target.value) || 10)))}
                  />
                </FieldRow>
              </>
            ) : (
              <FieldRow label="Photo every">
                <UnitInput
                  type="number"
                  min={3}
                  max={100}
                  unit="m"
                  value={photoEveryM}
                  onChange={e => setPhotoEveryM(Math.max(3, Math.min(100, Number(e.target.value) || 15)))}
                />
              </FieldRow>
            )}

            <FieldRow label="Altitude">
              <UnitInput
                type="number"
                min={checks.minAllowedAlt}
                max={checks.maxAlt}
                unit="m above Home"
                value={altitude}
                onChange={e => {
                  const v = Number(e.target.value);
                  setAltitude(Number.isFinite(v) ? v : 0);
                }}
              />
            </FieldRow>

            <FieldRow label="Speed">
              <UnitInput
                type="number"
                min={1}
                max={checks.maxSpeed ?? undefined}
                step={0.5}
                unit="m/s"
                value={speed}
                onChange={e => setSpeed(Number(e.target.value) || 0)}
                aria-label="Speed (m/s)"
              />
            </FieldRow>

            <FieldRow label="Camera">
              <span className="v1-readonly-field">
                <span className="mono">45°</span> down
              </span>
            </FieldRow>

            <FieldRow label="Report title">
              <input
                type="text"
                className="ui-input v1-field-input"
                placeholder="Survey Block"
                value={reportTitle}
                onChange={e => setReportTitle(e.target.value)}
              />
            </FieldRow>

            <button
              type="button"
              className="v1-adv-toggle"
              onClick={() => setShowAdvanced(v => !v)}
              aria-expanded={showAdvanced}
            >
              {showAdvanced ? <ChevronDown className="ui-icon--sm" /> : <ChevronRight className="ui-icon--sm" />}
              <span>Advanced: lane spacing, site label, return action</span>
            </button>

            {showAdvanced && (
              <div className="v1-adv-box">
                <FieldRow label="Lane spacing">
                  <UnitInput
                    type="number"
                    min={0}
                    max={120}
                    placeholder="Auto"
                    unit="m"
                    value={laneSpacing || ''}
                    onChange={e => setLaneSpacing(Math.max(0, Math.min(120, Number(e.target.value) || 0)))}
                  />
                </FieldRow>
                <FieldRow label="Site label">
                  <input
                    type="text"
                    className="ui-input v1-field-input"
                    placeholder="Optional site note"
                    value={siteInput}
                    onChange={e => setSiteInput(e.target.value)}
                  />
                </FieldRow>
                <FieldRow label="Return action">
                  <span className="v1-muted">Return home &amp; land</span>
                </FieldRow>
              </div>
            )}
          </div>
        )}

        {missionPlugin === 'patrol' && (
          <div>
            <FieldRow label="Waypoints">
              <div className="v1-inline-pair">
                <span className="mono">{routePts.length}</span>
                <span className="v1-muted">pts</span>
                {routePts.length > 0 && (
                  <Button size="sm" onClick={() => savePatrolRoute(routePts.slice(0, -1))}>
                    Undo
                  </Button>
                )}
              </div>
            </FieldRow>
            <FieldRow label="Altitude">
              <UnitInput
                type="number"
                min={checks.minAllowedAlt}
                max={checks.maxAlt}
                unit="m above Home"
                value={altitude}
                onChange={e => {
                  const v = Number(e.target.value);
                  setAltitude(Number.isFinite(v) ? v : 0);
                }}
              />
            </FieldRow>
            <FieldRow label="Speed">
              <UnitInput
                type="number"
                min={1}
                max={checks.maxSpeed ?? undefined}
                step={0.5}
                unit="m/s"
                value={speed}
                onChange={e => setSpeed(Number(e.target.value) || 0)}
                aria-label="Speed (m/s)"
              />
            </FieldRow>
            <FieldRow label="Loops">
              <UnitInput
                type="number"
                min={1}
                max={20}
                unit="×"
                value={patrolLoops}
                onChange={e => setPatrolLoops(Math.max(1, Math.min(20, Number(e.target.value) || 1)))}
              />
            </FieldRow>
          </div>
        )}

        {missionPlugin === 'search' && (
          <div>
            <FieldRow label="Look points">
              <div className="v1-inline-pair">
                <span className="mono">{routePts.length}</span>
                <span className="v1-muted">pts</span>
                {routePts.length > 0 && (
                  <Button size="sm" onClick={() => setRoutePts(pts => pts.slice(0, -1))}>
                    Undo
                  </Button>
                )}
              </div>
            </FieldRow>
            <FieldRow label="Look height">
              <UnitInput
                type="number"
                min={activeFence ? checks.minAllowedAlt : 20}
                max={activeFence ? checks.maxAlt : 45}
                unit="m above Home"
                value={searchLookAlt}
                onChange={e => {
                  const v = Number(e.target.value);
                  setSearchLookAlt(Number.isFinite(v) ? v : 0);
                }}
              />
            </FieldRow>
            <FieldRow label="Transit height">
              <UnitInput
                type="number"
                min={activeFence ? checks.minAllowedAlt : 45}
                max={checks.maxAlt}
                unit="m above Home"
                value={altitude}
                onChange={e => {
                  const v = Number(e.target.value);
                  setAltitude(Number.isFinite(v) ? v : 0);
                }}
              />
            </FieldRow>
            <FieldRow label="Turns × hold">
              <div className="v1-inline-pair">
                <UnitInput
                  type="number"
                  min={1}
                  max={8}
                  value={searchLooks}
                  onChange={e => setSearchLooks(Math.max(1, Math.min(8, Number(e.target.value) || 4)))}
                  wrapClassName="v1-unit-compact"
                />
                <span className="v1-muted">×</span>
                <UnitInput
                  type="number"
                  min={3}
                  max={30}
                  unit="s"
                  value={searchSecs}
                  onChange={e => setSearchSecs(Math.max(3, Math.min(30, Number(e.target.value) || 6)))}
                  wrapClassName="v1-unit-compact"
                />
              </div>
            </FieldRow>
          </div>
        )}

        {missionPlugin === 'follow' && (
          <div>
            <FieldRow label="Target spot">
              <span className="mono">
                {followPt ? `N${followPt[0]} E${followPt[1]} m` : 'Click map'}
              </span>
            </FieldRow>
            {detectedPeople.length > 0 && (
              <div className="v1-detected-picks">
                {detectedPeople.slice(0, 3).map(t => (
                  <Button
                    key={t.id}
                    size="sm"
                    onClick={() => setFollowPt([t.ground!.north, t.ground!.east])}
                  >
                    Person <span className="mono">N{t.ground!.north.toFixed(0)} E{t.ground!.east.toFixed(0)}</span>
                  </Button>
                ))}
              </div>
            )}
            <FieldRow label="Height">
              <UnitInput
                type="number"
                min={activeFence ? checks.minAllowedAlt : 20}
                max={activeFence ? checks.maxAlt : 60}
                unit="m above Home"
                value={altitude}
                onChange={e => {
                  const v = Number(e.target.value);
                  setAltitude(Number.isFinite(v) ? v : 0);
                }}
              />
            </FieldRow>
            <FieldRow label="Duration">
              <UnitInput
                type="number"
                min={0.5}
                max={30}
                step={0.5}
                unit="min"
                value={followMinutes}
                onChange={e => setFollowMinutes(Math.max(0.5, Math.min(30, Number(e.target.value) || 5)))}
              />
            </FieldRow>
          </div>
        )}

        {!isBuiltinEditor && customJobType && (
          <div>
            <customJobType.Planner ctx={customPluginCtx} />
          </div>
        )}
        {!isBuiltinEditor && !customJobType && (
          <EmptyState
            title={`${pluginTitle} service offline`}
            detail="This plugin's service is not currently reachable from the Fleet API."
          />
        )}
      </Glass>

      {/* P7 + P8: Floating Bottom Validation & CTA Bar */}
      <Glass float role="region" aria-label="Plan Validation and Actions" className="v1-bottom-bar">
        <div className="v1-check-strip">
          <Chip
            tone={checks.routeOk ? 'ok' : 'crit'}
            icon={checks.routeOk ? <Check className="ui-icon--sm" /> : <X className="ui-icon--sm" />}
          >
            {checks.routeText}
          </Chip>

          <Chip
            tone={checks.fenceState === 'ok' ? 'ok' : checks.fenceState === 'warn' ? 'warn' : 'crit'}
            icon={<ShieldCheck className="ui-icon--sm" />}
          >
            {checks.fenceText}
          </Chip>

          <Chip
            tone={checks.altOk ? 'ok' : 'crit'}
            icon={checks.altOk ? <ArrowUpFromLine className="ui-icon--sm" /> : <X className="ui-icon--sm" />}
          >
            {checks.altOk ? (
              activeFence ? (
                <>
                  <span className="mono">{altitude} m</span> · band{' '}
                  <span className="mono">
                    {checks.minAllowedAlt}–{checks.maxAlt} m
                  </span>
                </>
              ) : (
                <>
                  <span className="mono">{altitude} m</span> above Home
                  {maxAltitudeConfigM != null && (
                    <>
                      {' '}· ceiling <span className="mono">{checks.maxAlt} m</span>
                    </>
                  )}
                </>
              )
            ) : (
              checks.altText
            )}
          </Chip>

          {!checks.speedOk && (
            <Chip tone="crit" icon={<X className="ui-icon--sm" />}>
              {checks.speedText}
            </Chip>
          )}

          <Chip
            tone={checks.estMinutes != null ? 'active' : 'neutral'}
            icon={<Timer className="ui-icon--sm" />}
          >
            {checks.estMinutes != null ? (
              <>
                About <span className="mono">{checks.estMinutes} min</span>
              </>
            ) : (
              <>
                Time <span className="mono">—</span>
              </>
            )}
          </Chip>

          <Chip
            tone="neutral"
            icon={<BatteryMedium className="ui-icon--sm" />}
            title="Estimated battery at landing is not provided by the Fleet API yet"
          >
            Est. landing <span className="mono">—</span>
          </Chip>
        </div>

        <div className="v1-spacer" />

        <div className="v1-bottom-bar-actions">
          <Button
            disabled
            disabledReason="Saved missions endpoint is not available in the Fleet API yet (—)"
          >
            <Save className="ui-icon" />
            Save mission
          </Button>
          <Button
            variant="primary"
            disabled={hasRedCheck || isViewer || !selected || !home}
            disabledReason={
              isViewer
                ? 'Viewer role: read-only'
                : !selected
                ? 'Select a drone first'
                : !home
                ? NO_HOME
                : hasRedCheck
                ? 'Fix failing (red) plan checks before continuing to preflight'
                : undefined
            }
            onClick={continueToPreflight}
          >
            Continue to preflight
            <ArrowRight className="ui-icon" />
          </Button>
        </div>
      </Glass>
    </div>
  );
};

export default PlanScreen;
