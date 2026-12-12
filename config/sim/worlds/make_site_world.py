#!/usr/bin/env python3
"""Build a Gazebo (gz-sim 8) world of a real site from USGS 3DEP lidar (classified LAZ) + an orthophoto.

Generic: the location comes only from the arguments. Keep the outputs (world, imagery, coordinates) out of git.

  make_site_world.py --home LAT LON --center LAT LON --size 400 --laz a.laz b.laz \
      --ortho ortho.jpg --ortho-bbox W,S,E,N --name home --out DIR [--tree-min 4]

World frame: ENU, origin = home on the ground, <spherical_coordinates> at home with elevation = lidar ground at
home (orthometric, NAVD88). Ground = flat plane at z = 0 textured with the orthophoto (site must be nearly flat;
the script prints the relief). Lidar ASPRS classes: 2 ground, 3/4/5 vegetation, 6 building.
Trees: local maxima of the canopy height model (1 m grid, vegetation max z - ground), crown radius from the canopy
cells nearest to each top; trunk cylinder + ellipsoid crown visuals, cylinder collision, all in ONE static model.
Buildings: connected class-6 cells -> oriented box (PCA), height = 90th percentile above ground.
Writes DIR/<name>.sdf and DIR/<name>_site.json (trees, buildings, ground; N/E metres from home).
"""
import argparse, json, math, os, sys
import numpy as np
import laspy
from pyproj import CRS, Transformer
from scipy import ndimage
from scipy.spatial import cKDTree

ap = argparse.ArgumentParser()
ap.add_argument('--home', nargs=2, type=float, required=True)
ap.add_argument('--center', nargs=2, type=float, required=True)
ap.add_argument('--size', type=float, default=400.0)
ap.add_argument('--laz', nargs='+', required=True)
ap.add_argument('--ortho', required=True)
ap.add_argument('--ortho-bbox', required=True, help='W,S,E,N (EPSG:4326) of the orthophoto')
ap.add_argument('--name', default='site')
ap.add_argument('--out', required=True)
ap.add_argument('--tree-min', type=float, default=4.0, help='min tree height (m)')
ap.add_argument('--max-trees', type=int, default=4000)
a = ap.parse_args()

crs = laspy.open(a.laz[0]).header.parse_crs()
hcrs = crs.sub_crs_list[0] if crs.is_compound else crs
to_utm = Transformer.from_crs(CRS.from_epsg(4326), hcrs, always_xy=True)
hx, hy = to_utm.transform(a.home[1], a.home[0])
# Gazebo's world frame is ENU about true north at home; UTM grid north differs by the meridian convergence (~1 deg
# at 1.7 deg from the central meridian = 3 m at 200 m), so every position goes through a local aeqd projection.
LOC = CRS.from_proj4(f'+proj=aeqd +lat_0={a.home[0]} +lon_0={a.home[1]} +datum=WGS84 +units=m')
u2l = Transformer.from_crs(hcrs, LOC, always_xy=True)
g2l = Transformer.from_crs(CRS.from_epsg(4326), LOC, always_xy=True)
cx, cy = to_utm.transform(a.center[1], a.center[0])
H = a.size / 2 + 10
x0, y0 = cx - H, cy - H
G = 1.0
nx = ny = int(round(2 * H / G))

gmin = np.full((ny, nx), np.inf); vmax = np.full((ny, nx), -np.inf); bmax = np.full((ny, nx), -np.inf)
bcnt = np.zeros((ny, nx), np.int32)
for fn in a.laz:
    with laspy.open(fn) as f:
        for pts in f.chunk_iterator(2_000_000):
            x, y, z = np.asarray(pts.x), np.asarray(pts.y), np.asarray(pts.z)
            c = np.asarray(pts.classification)
            m = (x >= x0) & (x < x0 + 2 * H) & (y >= y0) & (y < y0 + 2 * H)
            if not m.any():
                continue
            x, y, z, c = x[m], y[m], z[m], c[m]
            i = ((y - y0) / G).astype(int); j = ((x - x0) / G).astype(int)
            g = c == 2; np.minimum.at(gmin, (i[g], j[g]), z[g])
            v = (c >= 3) & (c <= 5); np.maximum.at(vmax, (i[v], j[v]), z[v])
            b = c == 6; np.maximum.at(bmax, (i[b], j[b]), z[b]); np.add.at(bcnt, (i[b], j[b]), 1)

miss = ~np.isfinite(gmin)
if miss.all():
    sys.exit('no ground points in the box')
idx = ndimage.distance_transform_edt(miss, return_distances=False, return_indices=True)
ground = ndimage.median_filter(gmin[tuple(idx)], 5)
hi, hj = int((hy - y0) / G), int((hx - x0) / G)
z_home = float(ground[hi, hj])
rel = ground - z_home
print(f'ground at home {z_home:.2f} m (NAVD88); relief in box {rel.min():.1f} .. {rel.max():.1f} m '
      f'(p5 {np.percentile(rel, 5):.1f}, p95 {np.percentile(rel, 95):.1f}); within 60 m of home '
      f'{rel[hi-60:hi+60, hj-60:hj+60].min():.1f} .. {rel[hi-60:hi+60, hj-60:hj+60].max():.1f} m')

def to_ne(i, j):
    e, n = u2l.transform(x0 + (j + 0.5) * G, y0 + (i + 0.5) * G)
    return n, e

# ---- trees
chm = np.clip(np.where(np.isfinite(vmax), vmax - ground, 0.0), 0, 45)
np.save(os.path.join(a.out, f'{a.name}_chm.npy'), chm.astype(np.float32)) if os.path.isdir(a.out) else None
chm_s = ndimage.gaussian_filter(chm, 1.0)
peaks = (chm_s == ndimage.maximum_filter(chm_s, size=5)) & (chm_s >= a.tree_min)
pi, pj = np.nonzero(peaks)
tops = np.array([chm[max(0, i - 1):i + 2, max(0, j - 1):j + 2].max() for i, j in zip(pi, pj)])
keep = tops >= a.tree_min
pi, pj, tops = pi[keep], pj[keep], tops[keep]
canopy = np.argwhere(chm >= 2.0)
trees = []
if len(pi):
    d, k = cKDTree(np.c_[pi, pj]).query(canopy, distance_upper_bound=8.0)
    ok = np.isfinite(d)
    cnt = np.bincount(k[ok], minlength=len(pi))
    for n, (i, j, h) in enumerate(zip(pi, pj, tops)):
        r = min(max(math.sqrt(cnt[n] * G * G / math.pi), 1.0), 0.6 * h + 1.0, 8.0)
        N, E = to_ne(i, j)
        if abs(y0 + (i + 0.5) * G - cy) > a.size / 2 or abs(x0 + (j + 0.5) * G - cx) > a.size / 2:
            continue
        trees.append({'n': round(N, 1), 'e': round(E, 1), 'h': round(float(h), 1), 'r': round(r, 1)})
trees.sort(key=lambda t: t['n'] ** 2 + t['e'] ** 2)
trees = trees[:a.max_trees]
hs = np.array([t['h'] for t in trees]) if trees else np.zeros(1)
print(f'trees: {len(trees)} (>= {a.tree_min} m), height p50 {np.median(hs):.1f} p90 {np.percentile(hs, 90):.1f} '
      f'max {hs.max():.1f} m')

# ---- buildings
bh = np.where(bcnt >= 2, bmax - ground, 0.0)
bm = ndimage.binary_opening(bh > 2.0, iterations=1)
lab, nlab = ndimage.label(bm)
blds = []
for L in range(1, nlab + 1):
    cells = np.argwhere(lab == L)
    if len(cells) < 12:
        continue
    hts = bh[cells[:, 0], cells[:, 1]]
    ne = np.array([to_ne(i, j) for i, j in cells])
    c = ne.mean(0)
    _, _, vt = np.linalg.svd(ne - c, full_matrices=False)
    p = (ne - c) @ vt.T
    lo, hi_ = p.min(0) - 0.5, p.max(0) + 0.5
    mid = c + ((lo + hi_) / 2) @ vt
    yaw_enu = math.atan2(vt[0][0], vt[0][1])
    blds.append({'n': round(float(mid[0]), 1), 'e': round(float(mid[1]), 1),
                 'len': round(float(hi_[0] - lo[0]), 1), 'wid': round(float(hi_[1] - lo[1]), 1),
                 'h': round(float(np.percentile(hts, 90)), 1), 'yaw_enu': round(yaw_enu, 3)})
blds.sort(key=lambda b: b['n'] ** 2 + b['e'] ** 2)
print(f'buildings: {len(blds)}; nearest: ' + '; '.join(
    f"N{b['n']} E{b['e']} {b['len']}x{b['wid']} m h{b['h']}" for b in blds[:4]))

# ---- ortho plane
W_, S_, E_, N_ = [float(v) for v in a.ortho_bbox.split(',')]
xw, ys = g2l.transform(W_, (S_ + N_) / 2)[0], g2l.transform((W_ + E_) / 2, S_)[1]
xe, yn = g2l.transform(E_, (S_ + N_) / 2)[0], g2l.transform((W_ + E_) / 2, N_)[1]
ox, oy = (xw + xe) / 2, (ys + yn) / 2
sx, sy = xe - xw, yn - ys
print(f'ortho plane: centre E {ox:.1f} N {oy:.1f}, {sx:.1f} x {sy:.1f} m')

os.makedirs(a.out, exist_ok=True)
json.dump({'home': a.home, 'ground_msl': z_home, 'trees': trees, 'buildings': blds,
           'ortho': {'e': ox, 'n': oy, 'sx': sx, 'sy': sy}}, open(os.path.join(a.out, f'{a.name}_site.json'), 'w'))
np.save(os.path.join(a.out, f'{a.name}_chm.npy'), chm.astype(np.float32))
json.dump({'x0': x0 - hx, 'y0': y0 - hy, 'G': G}, open(os.path.join(a.out, f'{a.name}_chm.json'), 'w'))

tex = os.path.abspath(a.ortho)
out = []
w = out.append
w(f'''<?xml version="1.0" ?>
<!-- generated by make_site_world.py; PRIVATE site data, do not commit -->
<sdf version="1.9">
  <world name="{a.name}">
    <physics type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate></physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-air-pressure-system" name="gz::sim::systems::AirPressure"/>
    <plugin filename="gz-sim-air-speed-system" name="gz::sim::systems::AirSpeed"/>
    <plugin filename="gz-sim-apply-link-wrench-system" name="gz::sim::systems::ApplyLinkWrench"/>
    <plugin filename="gz-sim-navsat-system" name="gz::sim::systems::NavSat"/>
    <plugin filename="gz-sim-magnetometer-system" name="gz::sim::systems::Magnetometer"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
    <scene><grid>false</grid><ambient>0.6 0.6 0.6 1</ambient><background>0.7 0.8 0.95 1</background>
      <shadows>false</shadows></scene>
    <light type="directional" name="sun"><cast_shadows>false</cast_shadows><pose>0 0 100 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.3 0.2 -0.9</direction></light>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>{a.home[0]}</latitude_deg>
      <longitude_deg>{a.home[1]}</longitude_deg>
      <elevation>{z_home:.1f}</elevation>
    </spherical_coordinates>
    <model name="ground"><static>true</static>
      <link name="link">
        <collision name="c"><geometry><plane><normal>0 0 1</normal><size>{2 * a.size} {2 * a.size}</size></plane></geometry>
          <surface><friction><ode><mu>1</mu><mu2>1</mu2></ode></friction></surface></collision>
        <visual name="under"><pose>0 0 -0.03 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>{2 * a.size} {2 * a.size}</size></plane></geometry>
          <material><ambient>0.45 0.42 0.3 1</ambient><diffuse>0.45 0.42 0.3 1</diffuse></material></visual>
        <visual name="ortho"><pose>{ox:.2f} {oy:.2f} 0 0 0 0</pose>
          <geometry><plane><normal>0 0 1</normal><size>{sx:.2f} {sy:.2f}</size></plane></geometry>
          <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular>
            <pbr><metal><albedo_map>{tex}</albedo_map><roughness>1</roughness><metalness>0</metalness></metal></pbr>
          </material></visual>
      </link></model>
''')
w('    <model name="buildings"><static>true</static><link name="link">\n')
for k, b in enumerate(blds):
    g = f"<box><size>{b['len']} {b['wid']} {b['h']}</size></box>"
    p = f"{b['e']} {b['n']} {b['h'] / 2:.2f} 0 0 {b['yaw_enu']}"
    w(f'      <collision name="b{k}"><pose>{p}</pose><geometry>{g}</geometry></collision>\n'
      f'      <visual name="b{k}"><pose>{p}</pose><geometry>{g}</geometry><material><ambient>0.75 0.75 0.72 1</ambient>'
      f'<diffuse>0.8 0.8 0.78 1</diffuse></material></visual>\n')
w('    </link></model>\n')
w('    <model name="trees"><static>true</static><link name="link">\n')
for k, t in enumerate(trees):
    h, r = t['h'], t['r']
    cb = max(1.0, 0.3 * h)
    ch = h - cb
    tr = max(0.12, 0.04 * h)
    w(f'      <visual name="t{k}"><pose>{t["e"]} {t["n"]} {cb / 2:.2f} 0 0 0</pose><geometry><cylinder><radius>{tr:.2f}'
      f'</radius><length>{cb:.2f}</length></cylinder></geometry><material><ambient>0.3 0.22 0.15 1</ambient>'
      f'<diffuse>0.35 0.25 0.15 1</diffuse></material></visual>\n'
      f'      <visual name="c{k}"><pose>{t["e"]} {t["n"]} {cb + ch / 2:.2f} 0 0 0</pose><geometry><ellipsoid><radii>'
      f'{r} {r} {ch / 2:.2f}</radii></ellipsoid></geometry><material><ambient>0.12 0.28 0.1 1</ambient>'
      f'<diffuse>0.15 0.35 0.12 1</diffuse></material></visual>\n'
      f'      <collision name="c{k}"><pose>{t["e"]} {t["n"]} {h / 2:.2f} 0 0 0</pose><geometry><cylinder><radius>'
      f'{0.8 * r:.2f}</radius><length>{h:.2f}</length></cylinder></geometry></collision>\n')
w('    </link></model>\n  </world>\n</sdf>\n')
open(os.path.join(a.out, f'{a.name}.sdf'), 'w').write(''.join(out))
print('wrote', os.path.join(a.out, f'{a.name}.sdf'))
