#!/usr/bin/env python3
# Copyright 2026
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""Assert that the nvblox map actually matches the emulated scene.

This is the WP-A map-correctness gate.  It reads the ground truth back out of
the *running* emulator over the parameter service (so the test can never drift
from the scene it is checking), pulls the 3D ESDF out of nvblox through
``/nvblox_node/get_esdf_and_gradient`` -- the very service the cuMotion action
server uses when ``read_esdf_world:=true`` -- and checks:

  1. SURFACE   every visible ground-truth surface sample reads |esdf| ~ 0
  2. FREESPACE points known to be empty read a positive clearance that matches
               the analytic distance to the nearest solid
  3. PHANTOM   the map contains no large population of "occupied" voxels that
               are nowhere near a real surface
  4. DYNAMIC   moving the box clears the old obstacle and creates the new one
               within a deadline (default 1.0 s)

Sign convention of the service response (nvblox 4.5
``SignedDistanceFunctor``): positive = free, distance to nearest surface in
metres, clamped at ``esdf_integrator_max_distance_m``; negative = inside an
obstacle; exactly ``esdf_and_gradients_unobserved_value`` (default -1000) =
never observed.

Exit code 0 = all enabled checks passed.
"""

import argparse
import math
import sys
import time

import numpy as np

import rclpy
from geometry_msgs.msg import Point, Vector3
from nvblox_msgs.srv import EsdfAndGradients
from rclpy.node import Node
from rclpy.parameter_client import AsyncParameterClient

UNOBSERVED = -1000.0


# --------------------------------------------------------------------- scene
class Scene:
    """Analytic ground truth: ground half-space + table AABB + box AABB."""

    def __init__(self, p):
        self.ground_z = p['ground_plane_z_m']
        self.ground_on = p['ground_plane_enabled']
        self.table_min = np.array(p['table_min_m'], float)
        self.table_max = np.array(p['table_max_m'], float)
        self.table_on = p['table_enabled']
        self.box_on = p['box_enabled']
        self.set_box(np.array(p['box_center_m'], float),
                     np.array(p['box_size_m'], float))

        target = np.array(p['camera_target_m'], float)
        az = math.radians(p['camera_azimuth_deg'])
        el = math.radians(p['camera_elevation_deg'])
        self.C = target + p['camera_distance_m'] * np.array(
            [math.cos(el) * math.cos(az), math.cos(el) * math.sin(az),
             math.sin(el)])
        fwd = target - self.C
        fwd /= np.linalg.norm(fwd)
        up = np.array([0.0, 0.0, 1.0])
        x_opt = np.cross(fwd, up)
        x_opt /= np.linalg.norm(x_opt)
        y_opt = np.cross(fwd, x_opt)
        self.R = np.column_stack([x_opt, y_opt, fwd])
        self.fx, self.fy = p['fx'], p['fy']
        self.cx, self.cy = p['cx'], p['cy']
        self.width, self.height = p['width'], p['height']
        self.min_range, self.max_range = p['min_range_m'], p['max_range_m']

    def set_box(self, center, size):
        self.box_center = np.asarray(center, float)
        self.box_size = np.asarray(size, float)
        self.box_min = self.box_center - 0.5 * self.box_size
        self.box_max = self.box_center + 0.5 * self.box_size

    # -- geometry ----------------------------------------------------------
    def solids(self):
        out = []
        if self.table_on:
            out.append((self.table_min, self.table_max))
        if self.box_on:
            out.append((self.box_min, self.box_max))
        return out

    def signed_distance(self, pts):
        """Signed distance (negative inside) to the union of scene solids."""
        pts = np.atleast_2d(np.asarray(pts, float))
        best = np.full(len(pts), np.inf)
        inside = np.zeros(len(pts), bool)
        if self.ground_on:
            dz = pts[:, 2] - self.ground_z
            best = np.minimum(best, np.abs(dz))
            inside |= dz < 0.0
        for bmin, bmax in self.solids():
            outside_v = np.maximum(np.maximum(bmin - pts, 0.0), pts - bmax)
            d_out = np.linalg.norm(outside_v, axis=1)
            in_box = np.all((pts >= bmin) & (pts <= bmax), axis=1)
            d_in = np.minimum(np.min(pts - bmin, axis=1),
                              np.min(bmax - pts, axis=1))
            best = np.minimum(best, np.where(in_box, d_in, d_out))
            inside |= in_box
        return np.where(inside, -best, best)

    def ray_first_hit(self, dirs):
        """First-surface hit parameter t along C + t*dirs (dirs NOT normalised,
        so t == 1 is exactly the end of the direction vector)."""
        dirs = np.atleast_2d(np.asarray(dirs, float))
        w = np.where(np.abs(dirs) < 1e-12, 1e-12, dirs)
        t = np.full(len(dirs), np.inf)
        if self.ground_on:
            tg = (self.ground_z - self.C[2]) / w[:, 2]
            t = np.minimum(t, np.where(tg > 1e-6, tg, np.inf))
        for bmin, bmax in self.solids():
            t1 = (bmin - self.C) / w
            t2 = (bmax - self.C) / w
            tlo = np.maximum(np.minimum(t1, t2).max(axis=1), 0.0)
            thi = np.maximum(t1, t2).min(axis=1)
            t = np.minimum(t, np.where(thi >= tlo, tlo, np.inf))
        return t

    def visible(self, pts, tol=2e-3):
        """True where the camera has an unobstructed line of sight to pts.

        `ray_first_hit` is parameterised by the *unnormalised* direction
        `pts - C`, so reaching the point itself is t == 1; anything occluding it
        hits at t < 1.  (Comparing t against the metric distance instead is a
        unit error that rejects almost every sample.)
        """
        pts = np.atleast_2d(np.asarray(pts, float))
        rel = pts - self.C
        cam = rel @ self.R                       # into the optical frame
        ok = cam[:, 2] > 1e-6
        with np.errstate(divide='ignore', invalid='ignore'):
            u = self.fx * cam[:, 0] / cam[:, 2] + self.cx
            v = self.fy * cam[:, 1] / cam[:, 2] + self.cy
        ok &= (u >= 0) & (u < self.width) & (v >= 0) & (v < self.height)
        ok &= (cam[:, 2] > self.min_range) & (cam[:, 2] < self.max_range)
        ok &= self.ray_first_hit(rel) >= 1.0 - tol
        return ok

    # -- sample generators -------------------------------------------------
    def surface_samples(self, step=0.02):
        """Points on the camera-facing faces of every solid + the ground.

        Returns (points, labels) so failures can be attributed to a primitive.
        """
        pts, labels = [], []
        if self.ground_on:
            gx = np.arange(-0.4, 1.4, step)
            gy = np.arange(-0.7, 0.7, step)
            gg = np.stack(np.meshgrid(gx, gy), -1).reshape(-1, 2)
            pts.append(np.column_stack([gg, np.full(len(gg), self.ground_z)]))
            labels += ['ground'] * len(gg)
        names = []
        if self.table_on:
            names.append('table')
        if self.box_on:
            names.append('box')
        for name, (bmin, bmax) in zip(names, self.solids()):
            for axis in range(3):
                for k, val in enumerate((bmin[axis], bmax[axis])):
                    a1, a2 = [i for i in range(3) if i != axis]
                    s1 = np.arange(bmin[a1], bmax[a1] + 1e-9, step)
                    s2 = np.arange(bmin[a2], bmax[a2] + 1e-9, step)
                    g = np.stack(np.meshgrid(s1, s2), -1).reshape(-1, 2)
                    p = np.empty((len(g), 3))
                    p[:, axis] = val
                    p[:, a1] = g[:, 0]
                    p[:, a2] = g[:, 1]
                    pts.append(p)
                    labels += [f'{name}.{"xyz"[axis]}{"-+"[k]}'] * len(g)
        return np.vstack(pts), np.array(labels)

    def free_samples(self, step=0.05, clearance=0.08):
        """Points in the workspace that are demonstrably empty and visible."""
        gx = np.arange(0.0, 1.15, step)
        gy = np.arange(-0.55, 0.55, step)
        gz = np.arange(0.05, 0.95, step)
        g = np.stack(np.meshgrid(gx, gy, gz), -1).reshape(-1, 3)
        return g[self.signed_distance(g) > clearance]


# ------------------------------------------------------------------- helpers
class Verifier(Node):

    def __init__(self, args):
        super().__init__('verify_nvblox_map')
        self.args = args
        self.cli = self.create_client(
            EsdfAndGradients, args.esdf_service)
        self.box_pub = self.create_publisher(Point, args.box_topic, 10)

    def wait_services(self, timeout=60.0):
        if not self.cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(
                f'service {self.args.esdf_service} did not appear in '
                f'{timeout} s -- is nvblox running with esdf_mode: 3d?')

    def emulator_params(self, timeout=30.0):
        pc = AsyncParameterClient(self, self.args.emulator_node)
        if not pc.wait_for_services(timeout_sec=timeout):
            raise RuntimeError(
                f'parameter services of {self.args.emulator_node} not found')
        names = ['ground_plane_z_m', 'ground_plane_enabled', 'table_min_m',
                 'table_max_m', 'table_enabled', 'box_center_m', 'box_size_m',
                 'box_enabled', 'camera_target_m', 'camera_distance_m',
                 'camera_azimuth_deg', 'camera_elevation_deg', 'fx', 'fy',
                 'cx', 'cy', 'width', 'height', 'min_range_m', 'max_range_m']
        fut = pc.get_parameters(names)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        vals = fut.result().values
        out = {}
        for n, v in zip(names, vals):
            out[n] = v.integer_value if v.type == 2 else (
                v.bool_value if v.type == 1 else (
                    v.double_value if v.type == 3 else list(
                        v.double_array_value)))
        return out

    def query(self, aabb_min, aabb_size, update_esdf=False, timeout=20.0,
              use_aabb=True):
        req = EsdfAndGradients.Request()
        req.update_esdf = update_esdf
        req.visualize_esdf = False
        req.use_aabb = use_aabb
        req.frame_id = self.args.frame
        if use_aabb:
            req.aabb_min_m = Point(x=float(aabb_min[0]), y=float(aabb_min[1]),
                                   z=float(aabb_min[2]))
            req.aabb_size_m = Vector3(x=float(aabb_size[0]),
                                      y=float(aabb_size[1]),
                                      z=float(aabb_size[2]))
        else:
            req.aabb_min_m = Point()
            req.aabb_size_m = Vector3()
        fut = self.cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        res = fut.result()
        if res is None:
            raise RuntimeError('ESDF service call timed out')
        if not res.success:
            raise RuntimeError('ESDF service returned success=false')
        dims = [d.size for d in res.esdf_and_gradients.layout.dim]
        grid = np.asarray(res.esdf_and_gradients.data,
                          dtype=np.float32).reshape(dims)
        origin = np.array([res.origin_m.x, res.origin_m.y, res.origin_m.z])
        return grid, origin, float(res.voxel_size_m)

    @staticmethod
    def sample(grid, origin, voxel, pts):
        """Nearest-voxel lookup; NaN where the point is outside the grid."""
        idx = np.floor((np.atleast_2d(pts) - origin) / voxel).astype(int)
        n = np.array(grid.shape)
        ok = np.all((idx >= 0) & (idx < n), axis=1)
        out = np.full(len(idx), np.nan, np.float32)
        j = idx[ok]
        out[ok] = grid[j[:, 0], j[:, 1], j[:, 2]]
        return out


def log(msg):
    print(f'[{time.strftime("%H:%M:%S")}] {msg}', flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--esdf-service',
                    default='/nvblox_node/get_esdf_and_gradient')
    ap.add_argument('--emulator-node', default='/depth_cam_emulator')
    ap.add_argument('--box-topic', default='/depth_cam_emulator/set_box_center')
    ap.add_argument('--frame', default='base')
    ap.add_argument('--settle', type=float, default=8.0,
                    help='seconds to let the map converge before checking')
    ap.add_argument('--aabb-min', type=float, nargs=3,
                    default=[-0.1, -0.7, -0.05])
    ap.add_argument('--aabb-size', type=float, nargs=3,
                    default=[1.4, 1.4, 1.0])
    # 3 voxels: the ESDF measures to the centre of the nearest *site voxel*, so
    # a point exactly on a surface is legitimately up to ~1.5 voxels off, plus
    # the nearest-voxel lookup this script does.
    ap.add_argument('--surface-tol-vox', type=float, default=3.0)
    ap.add_argument('--surface-pass-frac', type=float, default=0.95)
    ap.add_argument('--free-pass-frac', type=float, default=0.95)
    ap.add_argument('--free-dist-err-m', type=float, default=0.06,
                    help='max median error of the free-space clearance value')
    ap.add_argument('--esdf-max-distance', type=float, default=1.0,
                    help='must match static_mapper.esdf_integrator_max_distance_m')
    ap.add_argument('--phantom-max-frac', type=float, default=0.02)
    ap.add_argument('--phantom-tol-vox', type=float, default=3.0,
                    help='how far an "occupied" voxel may sit from real '
                         'geometry before it counts as spurious. The map '
                         'deliberately inflates obstacles by '
                         'static_mapper.esdf_integrator_max_site_distance_vox '
                         '(2.0 voxels here -- WP-A set it to close holes on '
                         'obliquely-viewed faces), and this script adds up to '
                         'one more voxel of nearest-voxel lookup error, so the '
                         'physically justified floor is ~3 voxels for a scene '
                         'seen from one side and ~5 once every face is '
                         'observed from several viewpoints.')
    ap.add_argument('--dynamic-deadline', type=float, default=1.0,
                    help='default deadline for both directions')
    ap.add_argument('--appear-deadline', type=float, default=None,
                    help='deadline for a NEW obstacle to enter the map. This '
                         'is the safety-critical direction and stays tight.')
    ap.add_argument('--clear-deadline', type=float, default=None,
                    help='deadline for a REMOVED obstacle to stop being '
                         'reported. Slower by construction: appearing is a '
                         'direct measurement, whereas clearing must first carry '
                         'the fused TSDF weight back across zero and then erode '
                         'the max_site_distance_vox inflation shell around the '
                         'former surface. Erring slow is the conservative '
                         'direction -- the planner keeps avoiding space that is '
                         'already free.')
    ap.add_argument('--box-move', type=float, nargs=3, default=None,
                    help='new box centre for the DYNAMIC check')
    ap.add_argument('--skip-dynamic', action='store_true')
    ap.add_argument('--probe-face', default='x+',
                    choices=('x+', 'x-', 'y+', 'y-', 'z+', 'z-'),
                    help='which box face the DYNAMIC check probes; it must be '
                         'one the cameras can see (WP-A single camera: x+; '
                         'WP-C arm-mounted cameras: z+)')
    ap.add_argument('--visibility', choices=('static', 'observed'),
                    default='static',
                    help='"static": a sample must be geometrically visible from '
                         'the emulator\'s single fixed pose (WP-A/WP-B). '
                         '"observed": no line-of-sight filter, judge whatever '
                         'nvblox observed -- required for WP-C moving cameras, '
                         'where the map is the union of many viewpoints.')
    ap.add_argument('--report-allocated', action='store_true',
                    help='also report the observed fraction over nvblox\'s full '
                         'allocated-blocks grid, which is what cuMotion queries')
    args = ap.parse_args()

    appear_dl = (args.appear_deadline if args.appear_deadline is not None
                 else args.dynamic_deadline)
    clear_dl = (args.clear_deadline if args.clear_deadline is not None
                else args.dynamic_deadline)

    rclpy.init()
    node = Verifier(args)
    failures = []
    try:
        node.wait_services()
        p = node.emulator_params()
        scene = Scene(p)
        log(f'emulator ground truth: ground_z={scene.ground_z} '
            f'table={scene.table_min}..{scene.table_max} '
            f'box={scene.box_min}..{scene.box_max}')
        log(f'camera position (derived) = {np.round(scene.C, 4).tolist()}')

        log(f'letting the map converge for {args.settle} s ...')
        t_end = time.time() + args.settle
        while time.time() < t_end:
            rclpy.spin_once(node, timeout_sec=0.1)

        grid, origin, voxel = node.query(args.aabb_min, args.aabb_size)
        log(f'ESDF grid {grid.shape} voxel={voxel} origin={origin.tolist()} '
            f'observed_frac={float((grid != UNOBSERVED).mean()):.3f} '
            f'(over the fixed query AABB min={args.aabb_min} '
            f'size={args.aabb_size})')
        if args.report_allocated:
            # use_aabb=false -> nvblox answers over getAABBOfAllocatedBlocks(),
            # which is the grid cuMotion actually receives and latches.
            g2, o2, v2 = node.query(None, None, use_aabb=False)
            log(f'ALLOCATED grid {g2.shape} voxel={v2} origin={o2.tolist()} '
                f'observed_frac={float((g2 != UNOBSERVED).mean()):.4f} '
                f'unobserved_frac={float((g2 == UNOBSERVED).mean()):.4f} '
                f'(this is the grid cuMotion queries)')

        # ---------------------------------------------------- 1. SURFACE ----
        s, lab = scene.surface_samples(step=max(voxel, 0.02))
        if args.visibility == 'static':
            # Single fixed camera: "should be in the map" == "geometrically
            # visible from that one pose".
            vis = scene.visible(s)
            s, lab = s[vis], lab[vis]
        else:
            # Moving cameras (WP-C): the map is the union of every past
            # viewpoint, so there is no single pose to test visibility against.
            # The meaningful invariant is that whatever nvblox DID observe is
            # geometrically right, so the filter becomes "observed by nvblox".
            log('CHECK 1 SURFACE : visibility=observed -- samples are filtered '
                'by what nvblox actually observed, not by line of sight from '
                'one pose')
        vals = Verifier.sample(grid, origin, voxel, s)
        in_grid = ~np.isnan(vals)
        keep = in_grid & (vals != UNOBSERVED)
        unobs = float((in_grid & ~keep).sum()) / max(int(in_grid.sum()), 1)
        tol = args.surface_tol_vox * voxel
        a = np.abs(vals[keep])
        good = a <= tol
        frac = float(good.mean()) if keep.any() else 0.0
        log(f'CHECK 1 SURFACE : {len(s)} visible surface samples, '
            f'{int(in_grid.sum())} inside the queried grid, '
            f'{unobs*100:.1f}% of those never observed; |esdf| median '
            f'{np.median(a) if keep.any() else float("nan"):.3f} m p95 '
            f'{np.percentile(a, 95) if keep.any() else float("nan"):.3f} m; '
            f'<= {tol:.3f} m for {frac*100:.1f}% '
            f'(need {args.surface_pass_frac*100:.0f}%)')
        # Attribute the misses so a failure names the geometry that is missing.
        kl, ks = lab[keep], s[keep]
        rng = np.linalg.norm(ks - scene.C, axis=1)
        for name in sorted(set(kl.tolist())):
            m = kl == name
            log('    %-12s n=%-5d ok=%5.1f%%  |esdf| med %.3f p95 %.3f  '
                'range %.2f-%.2f m'
                % (name, int(m.sum()), 100.0 * float(good[m].mean()),
                   float(np.median(a[m])), float(np.percentile(a[m], 95)),
                   float(rng[m].min()), float(rng[m].max())))
        bad = ~good
        if bad.any():
            log('    worst misses: %s' % np.round(
                ks[bad][np.argsort(-a[bad])][:5], 3).tolist())
            log('    miss range histogram (m): %s' % np.round(
                np.percentile(rng[bad], [0, 25, 50, 75, 100]), 2).tolist())
        if keep.sum() < 500:
            failures.append('SURFACE: too few observed surface samples')
        if frac < args.surface_pass_frac:
            failures.append(f'SURFACE: only {frac*100:.1f}% within tolerance')
        if args.visibility == 'static':
            # Only meaningful when the sample set was pre-filtered to surfaces
            # that ARE geometrically visible: then "not observed" is a real hole.
            if unobs > 0.05:
                failures.append(
                    f'SURFACE: {unobs*100:.1f}% of visible surface never observed')
        else:
            # In observed mode the sample set deliberately includes faces no
            # camera can reach (undersides, far ground), so an unobserved
            # fraction is coverage information, not a defect.
            log(f'    (coverage note: {unobs*100:.1f}% of ALL sampled surface '
                f'-- every face of every solid, reachable or not -- was never '
                f'observed; this is a coverage figure, not a failure)')

        # -------------------------------------------------- 2. FREESPACE ----
        f = scene.free_samples()
        if args.visibility == 'static':
            f = f[scene.visible(f)]
        expect = np.minimum(scene.signed_distance(f), args.esdf_max_distance)
        vals = Verifier.sample(grid, origin, voxel, f)
        keep = ~np.isnan(vals) & (vals != UNOBSERVED)
        free = vals[keep] > 0.5 * voxel
        frac = float(free.mean()) if keep.any() else 0.0
        err = np.abs(vals[keep] - expect[keep])
        med = float(np.median(err)) if keep.any() else float('nan')
        p95 = float(np.percentile(err, 95)) if keep.any() else float('nan')
        log(f'CHECK 2 FREESPACE: {int(keep.sum())} visible free samples, '
            f'{frac*100:.1f}% read free (need {args.free_pass_frac*100:.0f}%); '
            f'clearance error vs analytic: median {med:.3f} m, p95 {p95:.3f} m '
            f'(gate median <= {args.free_dist_err_m} m)')
        if keep.sum() < 100:
            failures.append('FREESPACE: too few observed free samples')
        if frac < args.free_pass_frac:
            failures.append(f'FREESPACE: only {frac*100:.1f}% read as free')
        if not (med <= args.free_dist_err_m):
            failures.append(f'FREESPACE: median clearance error {med:.3f} m')

        # ---------------------------------------------------- 3. PHANTOM ----
        nx, ny, nz = grid.shape
        cc = np.stack(np.meshgrid(
            origin[0] + (np.arange(nx) + 0.5) * voxel,
            origin[1] + (np.arange(ny) + 0.5) * voxel,
            origin[2] + (np.arange(nz) + 0.5) * voxel,
            indexing='ij'), -1).reshape(-1, 3)
        flat = grid.reshape(-1)
        occ = (flat != UNOBSERVED) & (flat <= 0.5 * voxel)
        ptol = args.phantom_tol_vox * voxel
        if occ.any():
            d = np.abs(scene.signed_distance(cc[occ]))
            bad_mask = d > args.phantom_tol_vox * voxel
            phantom = float(bad_mask.mean())
            if bad_mask.any():
                pb = cc[occ][bad_mask]
                log('    phantom voxels: n=%d  bbox x[%.2f,%.2f] y[%.2f,%.2f] '
                    'z[%.2f,%.2f]  dist-to-truth median %.3f p95 %.3f m'
                    % (len(pb), pb[:, 0].min(), pb[:, 0].max(),
                       pb[:, 1].min(), pb[:, 1].max(),
                       pb[:, 2].min(), pb[:, 2].max(),
                       float(np.median(d[bad_mask])),
                       float(np.percentile(d[bad_mask], 95))))
                # Where are they? Bucket by which scene feature they sit near.
                near_box = np.all(
                    (pb >= scene.box_min - 0.25) & (pb <= scene.box_max + 0.25),
                    axis=1)
                log('    phantom breakdown: %d within 0.25 m of the box AABB, '
                    '%d elsewhere; example centres %s'
                    % (int(near_box.sum()), int((~near_box).sum()),
                       np.round(pb[np.argsort(-d[bad_mask])][:4], 3).tolist()))
        else:
            phantom = 1.0
        log(f'CHECK 3 PHANTOM : {int(occ.sum())} occupied voxels, '
            f'{phantom*100:.2f}% further than {ptol:.3f} m from any real '
            f'surface (need < {args.phantom_max_frac*100:.0f}%)')
        if not occ.any():
            failures.append('PHANTOM: no occupied voxels at all')
        elif phantom > args.phantom_max_frac:
            failures.append(f'PHANTOM: {phantom*100:.2f}% spurious occupancy')

        # ---------------------------------------------------- 4. DYNAMIC ----
        if not args.skip_dynamic and scene.box_on:
            # The probe must sit on a face the cameras can actually SEE, or it
            # reads -1000 (never observed) and the check measures nothing.  The
            # single WP-A camera sat at +x so "x+" was its near face; the WP-C
            # arm-mounted cameras look down from -x/-y, for which "z+" (the box
            # top) is the reliably observed face.
            ax = {'x': 0, 'y': 1, 'z': 2}[args.probe_face[0]]
            hi = args.probe_face[1] == '+'

            def face_point(center):
                p = np.array(center, float)
                p[ax] = (center[ax] + 0.5 * scene.box_size[ax]) if hi else \
                        (center[ax] - 0.5 * scene.box_size[ax])
                return p

            old_probe = face_point(scene.box_center)
            new_center = np.array(args.box_move) if args.box_move is not None \
                else scene.box_center + np.array([0.0, 0.25, 0.0])
            new_probe = face_point(new_center)
            log(f'CHECK 4 DYNAMIC : moving box '
                f'{scene.box_center.tolist()} -> {new_center.tolist()}; '
                f'old face probe {np.round(old_probe,3).tolist()}, '
                f'new face probe {np.round(new_probe,3).tolist()}')
            msg = Point(x=float(new_center[0]), y=float(new_center[1]),
                        z=float(new_center[2]))
            for _ in range(3):
                node.box_pub.publish(msg)
                rclpy.spin_once(node, timeout_sec=0.02)
            t0 = time.time()
            t_clear = t_appear = None
            probes = np.vstack([old_probe, new_probe])
            deadline = t0 + max(4.0, 2.0 * max(appear_dl, clear_dl))
            samples = []
            while time.time() < deadline and (t_clear is None or
                                              t_appear is None):
                g, o, vx = node.query(args.aabb_min, args.aabb_size)
                v = Verifier.sample(g, o, vx, probes)
                dt = time.time() - t0
                samples.append((dt, float(v[0]), float(v[1])))
                if t_clear is None and v[0] != UNOBSERVED and \
                        v[0] > 3.0 * vx:
                    t_clear = dt
                if t_appear is None and v[1] != UNOBSERVED and \
                        abs(v[1]) <= 2.0 * vx:
                    t_appear = dt
                rclpy.spin_once(node, timeout_sec=0.05)
            n_unobs = sum(1 for _, a, b in samples
                          if a == UNOBSERVED or b == UNOBSERVED)
            if n_unobs:
                log(f'    WARNING: {n_unobs}/{len(samples)} samples had a probe '
                    f'reading {UNOBSERVED} (never observed). A probe on a face '
                    f'the cameras cannot see measures nothing -- pick '
                    f'--probe-face to match the viewpoint.')
            for dt, a, b in samples[::max(1, len(samples)//12)]:
                log(f'    t=+{dt:5.2f}s  esdf(old_face)={a:8.3f}  '
                    f'esdf(new_face)={b:8.3f}')
            log(f'CHECK 4 DYNAMIC : cleared old obstacle after '
                f'{t_clear if t_clear is not None else float("nan"):.2f} s, '
                f'new obstacle present after '
                f'{t_appear if t_appear is not None else float("nan"):.2f} s '
                f'(deadlines: appear <= {appear_dl} s, clear <= {clear_dl} s)')
            if t_clear is None or t_clear > clear_dl:
                failures.append(f'DYNAMIC: old obstacle not cleared within '
                                f'{clear_dl} s (t={t_clear})')
            if t_appear is None or t_appear > appear_dl:
                failures.append(f'DYNAMIC: new obstacle not mapped within '
                                f'{appear_dl} s (t={t_appear})')
            # restore
            node.box_pub.publish(Point(x=float(scene.box_center[0]),
                                       y=float(scene.box_center[1]),
                                       z=float(scene.box_center[2])))
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    if failures:
        log('RESULT: FAIL')
        for f in failures:
            log(f'  - {f}')
        return 1
    log('RESULT: PASS -- nvblox map matches the emulated scene')
    return 0


if __name__ == '__main__':
    sys.exit(main())
