// Inspect plugin UI: area/roof survey (polygon outline or center + size) and point orbit.
// Served by the plugin (manifest "ui": "/ui/job.js") and loaded dynamically by Command Center.
const { React, h, api, blobUrl } = window.DroneOS;
const { useState, useEffect, useMemo } = React;

const num = (v, set, min, max, step) => h('input', {
  type: 'number', value: v, min, max, step: step || 1,
  onChange: e => set(Math.max(min, Math.min(max, Number(e.target.value) || min))),
});
const row = (label, ...kids) => h('div', { className: 'cc-row' }, h('label', null, label), ...kids);

const drafts = {};   // per-drone polygon corners kept while switching tabs
const CEILING_MARGIN_M = 5;      // headroom below fence ceiling (matches fleet_api/geofence.py RTL_CEILING_MARGIN_M)
const MIN_NO_FLOOR_ALT_M = 2;    // minimum altitude when no fence cruise floor is configured
const DEFAULT_ALT_CAP_M = 40;    // preferred default altitude before clamping into [min, max]

function bandFromGeofence(g, cfg, drone) {
  const dInfo = g && g.drones && g.drones[drone];
  const f = g && g.fence;
  const fa = f && f.flight_area;
  const applies = !!(f && dInfo && dInfo.applies);
  const floor = applies && Number(f.min_cruise_altitude_m) > 0 ? Number(f.min_cruise_altitude_m) : 0;
  const min = floor > 0 ? floor : MIN_NO_FLOOR_ALT_M;
  const cfgMax = cfg && cfg.geofence && Number(cfg.geofence.max_altitude_m) > 0 ? Number(cfg.geofence.max_altitude_m) : 120;
  const faCeil = fa && Number(fa.max_altitude_m) > 0 ? Number(fa.max_altitude_m) : (f && Number(f.max_altitude_m) > 0 ? Number(f.max_altitude_m) : 0);
  const ceil = applies && faCeil > 0 ? faCeil : cfgMax;
  const max = Math.max(min, ceil - CEILING_MARGIN_M);
  const def = Math.max(min, Math.min(DEFAULT_ALT_CAP_M, max));
  return { min, max, def };
}

function boxPoly(pt, len, wid) {
  if (!pt) return [];
  const hl = len / 2, hw = wid / 2;
  return [
    [pt.north - hl, pt.east - hw],
    [pt.north + hl, pt.east - hw],
    [pt.north + hl, pt.east + hw],
    [pt.north - hl, pt.east + hw],
  ];
}

function Planner({ ctx }) {
  const [kind, setKind] = useState('box');   // 'box' | 'outline' | 'circle'
  const [pt, setPt] = useState(null);
  const [, tick] = useState(0);
  const outline = drafts[ctx.drone] || [];
  const setOutline = pts => { drafts[ctx.drone] = pts; tick(t => t + 1); };
  const [adding, setAdding] = useState(false);

  const [length, setLength] = useState(60);
  const [width, setWidth] = useState(40);
  const [stepM, setStepM] = useState(15);
  const [radius, setRadius] = useState(25);
  const [minutes, setMinutes] = useState(1);
  const [everyS, setEveryS] = useState(10);
  const [speed, setSpeed] = useState(4);
  const [band, setBand] = useState({ min: MIN_NO_FLOOR_ALT_M, max: 120 - CEILING_MARGIN_M, def: DEFAULT_ALT_CAP_M });
  const [alt, setAlt] = useState(DEFAULT_ALT_CAP_M);
  const [altCustom, setAltCustom] = useState(false);
  const [title, setTitle] = useState('');
  const [site, setSite] = useState('');

  useEffect(() => { setAltCustom(false); }, [ctx.drone]);
  useEffect(() => {
    let alive = true;
    const loadBand = () => Promise.all([
      api('GET', '/geofence'),
      api('GET', '/config').catch(() => null),
    ]).then(([g, cfg]) => {
      if (!alive) return;
      const b = bandFromGeofence(g, cfg, ctx.drone);
      setBand(b);
      setAlt(prev => altCustom ? Math.max(b.min, Math.min(b.max, prev)) : b.def);
    }).catch(() => {});
    loadBand();
    const t = setInterval(loadBand, 5000);
    return () => { alive = false; clearInterval(t); };
  }, [ctx.drone, altCustom]);

  useEffect(() => {
    if (kind === 'circle') {
      ctx.map.draw(pt ? [{ type: 'circle', north: pt.north, east: pt.east, radius, color: '#d29922', label: 'inspect here' }] : []);
      return;
    }
    if (kind === 'box') {
      const poly = boxPoly(pt, length, width);
      ctx.map.draw(poly.length ? [
        { type: 'line', points: poly, closed: true, dashed: true, color: '#d29922' },
        { type: 'marker', north: pt.north, east: pt.east, color: '#d29922', label: `${length}×${width} m survey` },
      ] : []);
      return;
    }
    ctx.map.draw(outline.length ? [{ type: 'route', id: 'inspect-outline', points: outline, editable: true, kind: 'draft', closed: true }] : [], {
      onShape: (sh, ev) => { if (ev.kind === 'edit') setOutline(ev.points); },
      onClick: adding ? p => setOutline([...(drafts[ctx.drone] || []), [Math.round(p.north * 10) / 10, Math.round(p.east * 10) / 10]]) : undefined,
      clickHint: 'Click the map to add roof/area corners (' + outline.length + ' so far, need 3+). Drag corners to adjust.',
    });
  }, [kind, pt && pt.north, pt && pt.east, length, width, radius, JSON.stringify(outline), adding, ctx.drone]);

  const pickCenter = async () => {
    const msg = kind === 'circle'
      ? 'Click the point to circle with the camera on it'
      : 'Click the center of the roof or area to survey';
    const p = await ctx.map.pick(msg);
    if (p) setPt(p);
  };

  const canStart = !ctx.busy && (kind === 'outline' ? outline.length >= 3 : !!pt);

  const start = () => {
    const common = { altitude: alt, speed };
    if (title.trim()) common.title = title.trim();
    if (site.trim()) common.site = site.trim();
    let args;
    if (kind === 'circle') {
      args = { ...common, mode: 'circle', north: pt.north, east: pt.east, radius, minutes, photo_every: everyS };
    } else if (kind === 'box') {
      args = { ...common, mode: 'survey', north: pt.north, east: pt.east, size: [length, width], photo_every_m: stepM };
    } else {
      args = { ...common, mode: 'survey', outline, photo_every_m: stepM };
    }
    return ctx.run('Inspect', () => api('POST', '/drones/' + ctx.drone + '/job', { plugin: 'inspect', args })
      .then(j => { setAdding(false); return { message: j.text || 'started' }; }));
  };

  return h('div', { className: 'mn-block' },
    h('div', { className: 'mn-seg' },
      [['box', 'Center + Size'], ['outline', 'Polygon Outline'], ['circle', 'Circle Point']].map(([id, label]) =>
        h('button', { key: id, type: 'button', className: kind === id ? 'sel' : '', onClick: () => { setKind(id); setAdding(false); } }, label))),
    kind === 'outline'
      ? h(React.Fragment, null,
          h('div', { className: 'mn-title' }, 'Area outline', h('span', { className: 'cc-sub' }, outline.length ? outline.length + ' corners' : 'need 3+ corners')),
          h('div', { className: 'cc-buttons' },
            h('button', { className: adding ? 'armed' : '', onClick: () => setAdding(!adding), disabled: !ctx.home }, adding ? 'Done drawing' : outline.length ? 'Add corners' : 'Draw on map'),
            h('button', { onClick: () => setOutline(outline.slice(0, -1)), disabled: !outline.length }, 'Undo'),
            h('button', { onClick: () => { setOutline([]); setAdding(false); }, disabled: !outline.length }, 'Clear')))
      : h(React.Fragment, null,
          h('div', { className: 'mn-title' }, kind === 'box' ? 'Area center' : 'Point',
            h('span', { className: 'cc-sub' }, pt ? 'N ' + pt.north.toFixed(0) + ' E ' + pt.east.toFixed(0) + ' m' : 'not picked yet')),
          h('div', { className: 'cc-buttons' }, h('button', { onClick: pickCenter, disabled: !ctx.home }, pt ? 'Pick again' : 'Pick on map'))),
    kind === 'box' ? row('Size (N×E)', num(length, setLength, 10, 400, 5), ' × ', num(width, setWidth, 10, 400, 5), ' m') : null,
    kind === 'circle'
      ? h(React.Fragment, null,
          row('Radius', num(radius, setRadius, 5, 100), ' m'),
          row('Minutes', num(minutes, setMinutes, 0.2, 30, 0.5), ' photo every ', num(everyS, setEveryS, 3, 120), ' s'))
      : row('Photo every', num(stepM, setStepM, 3, 100, 1), ' m'),
    row('Altitude', num(alt, v => { setAltCustom(true); setAlt(v); }, band.min, band.max),
      ' m (' + band.min + '–' + band.max + ' m)', ' · Speed ', num(speed, setSpeed, 1, 8, 0.5), ' m/s'),
    row('Report title', h('input', { type: 'text', placeholder: 'e.g. Roof survey', value: title, onChange: e => setTitle(e.target.value), style: { flex: 1, minWidth: 120 } })),
    row('Site', h('input', { type: 'text', placeholder: 'e.g. Bldg A / address', value: site, onChange: e => setSite(e.target.value), style: { flex: 1, minWidth: 120 } })),
    h('button', { className: 'go wide', onClick: start, disabled: !canStart },
      kind === 'circle' ? 'Start orbit inspection' : 'Start area survey'),
    h('div', { className: 'cc-hint' },
      kind === 'circle'
        ? 'Circles the point with PX4 orbit within the fence band (' + band.min + '–' + band.max + ' m) and records GPS-tagged photos.'
        : 'Flies parallel lawnmower passes within the fence band (' + band.min + '–' + band.max + ' m), offset for the 45°-down camera.'));
}

function useReports(ctx, limit) {
  const [list, setList] = useState([]);
  useEffect(() => {
    let alive = true;
    const load = () => api('GET', '/plugins/inspect/reports?drone=' + ctx.drone + '&limit=' + limit).then(l => alive && setList(l)).catch(() => {});
    load();
    const t = setInterval(load, 3000);
    return () => { alive = false; clearInterval(t); };
  }, [ctx.drone]);
  return list;
}

function Photo({ rid, n }) {
  const [src, setSrc] = useState('');
  useEffect(() => {
    let alive = true;
    blobUrl('/plugins/inspect/reports/' + rid + '/photos/' + n + '.jpg')
      .then(u => alive && setSrc(u)).catch(() => {});
    return () => { alive = false; };
  }, [rid, n]);
  return src ? h('img', { src, className: 'pr-thumb' }) : h('div', { className: 'pr-thumb empty' }, '…');
}

function Live({ ctx }) {
  const rep = useReports(ctx, 3).find(r => r.id === (ctx.job && ctx.job.id));
  const shots = rep ? rep.photos : [];
  return h('div', { className: 'mn-block' },
    h('div', { className: 'mn-title' }, 'Inspecting', h('span', { className: 'cc-sub' }, (ctx.job && ctx.job.text) || '')),
    h('div', { className: 'cc-hint' }, shots.length + ' photos so far. Land, Return home or taking control ends it.'),
    h('div', { className: 'pr-grid' }, shots.slice(-6).map(p => h(Photo, { key: p.n, rid: rep.id, n: p.n }))));
}

function Report({ ctx, job }) {
  const rid = (job.links && job.links.report) || job.id;
  const rep = useReports(ctx, 20).find(r => r.id === rid);
  useEffect(() => {
    if (!rep) return;
    const shapes = [];
    if (Array.isArray(rep.outline) && rep.outline.length >= 3) {
      shapes.push({ type: 'line', points: rep.outline, closed: true, color: '#d29922' });
    }
    (rep.photos || []).forEach(p => {
      if (p.lat != null && p.lon != null) shapes.push({ type: 'photo', id: 'p' + p.n, n: p.n, lat: p.lat, lon: p.lon });
      else if (p.north != null && p.east != null) shapes.push({ type: 'photo', id: 'p' + p.n, n: p.n, north: p.north, east: p.east });
    });
    if (shapes.length) ctx.map.draw(shapes);
  }, [rep && rep.id, rep && rep.photos && rep.photos.length]);
  if (!rep) return h('div', { className: 'cc-hint' }, 'No photos saved for this inspection.');
  return rep.photos.length ? h('div', { className: 'pr-grid' }, rep.photos.map(p => h(Photo, { key: p.n, rid: rep.id, n: p.n })))
    : h('div', { className: 'cc-hint' }, 'No photos.');
}

function overlay(ctx) {
  const a = (ctx.job && ctx.job.args) || {};
  if (Array.isArray(a.outline) && a.outline.length >= 3) {
    return [{ type: 'line', points: a.outline, closed: true, color: '#d29922', label: 'surveying' }];
  }
  if (a.size != null || a.length != null || a.width != null) {
    const s = Array.isArray(a.size) ? a.size : (typeof a.size === 'number' ? [a.size, a.size] : [a.length || a.width || 40, a.width || a.length || 40]);
    if (a.north != null && a.east != null) {
      return [{ type: 'line', points: boxPoly({ north: a.north, east: a.east }, Number(s[0]) || 40, Number(s[1]) || 40), closed: true, color: '#d29922', label: 'surveying' }];
    }
  }
  return a.north == null ? [] : [{ type: 'circle', north: a.north, east: a.east, radius: a.radius || 20, label: 'inspecting' }];
}

function status(ctx) {
  return (ctx.job && ctx.job.text) || 'inspecting';
}

export default { Planner, Live, Report, overlay, status };
