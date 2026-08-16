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
"""Block until nvblox's allocated-block grid has stopped growing.

This is the Phase-1 gate of the two-phase bringup (setup_nvblox.md section 2.10a).

cuMotion 4.5 latches the ESDF grid shape from its FIRST service response
(WorldManagerImpl::ProcessEsdfResponse sets config_.grid_shape once and never
resets it) and permanently rejects every later response with a different shape:

    ESDF grid shape mismatch: expected [137, 129, 57], got [137, 129, 65]
    World update failed

after which every planning request returns COLLISION_CHECKING_UNAVAILABLE for
the rest of the session.  With robot-mounted cameras the allocated set GROWS as
the arm shows them new space, so the latch goes stale mid-session.  The
mitigation is to let the map saturate BEFORE anything asks cuMotion for a world
update, which means nvblox has to be up, and planning has to be off or absent,
while this script waits.

It queries exactly the way the compiled cuMotion 4.5 client does --
use_aabb = FALSE, frame_id = the robot base frame -- so the shape it reports is
the shape cuMotion would latch.

Exit 0 = stable (and equal to --expect-shape if that was given).
Exit 1 = never stabilised, or stabilised at a shape other than --expect-shape.
"""

import argparse
import sys
import time

import numpy as np

import rclpy
from geometry_msgs.msg import Point, Vector3
from nvblox_msgs.srv import EsdfAndGradients
from rclpy.node import Node


def log(msg):
    print(f'[{time.strftime("%H:%M:%S")}] {msg}', flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--service', default='/nvblox_node/get_esdf_and_gradient')
    ap.add_argument('--frame', default='base',
                    help='must equal nvblox global_frame AND the URDF root; '
                         'nvblox rejects any other frame')
    ap.add_argument('--stable-probes', type=int, default=8,
                    help='consecutive identical shapes required')
    ap.add_argument('--period', type=float, default=4.0)
    ap.add_argument('--deadline', type=float, default=300.0)
    ap.add_argument('--expect-shape', default='',
                    help='hard assert, e.g. "137,129,65". Empty accepts '
                         'whatever it stabilises at.')
    ap.add_argument('--min-observed', type=float, default=0.0,
                    help='also require this observed fraction of the grid, so '
                         'a grid that is merely not growing YET does not pass')
    args = ap.parse_args()

    expect = None
    if args.expect_shape:
        expect = tuple(int(v) for v in args.expect_shape.replace(
            '(', '').replace(')', '').split(','))

    rclpy.init()
    node = Node('wait_esdf_grid_stable')
    cli = node.create_client(EsdfAndGradients, args.service)
    if not cli.wait_for_service(timeout_sec=120.0):
        log(f'FAIL: {args.service} never appeared')
        return 1

    def probe():
        req = EsdfAndGradients.Request()
        req.update_esdf = True
        req.visualize_esdf = True
        req.use_aabb = False          # exactly what cuMotion 4.5 sends
        req.frame_id = args.frame
        req.aabb_min_m = Point()
        req.aabb_size_m = Vector3()
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=30.0)
        res = fut.result()
        if res is None or not res.success:
            return None, None, None
        grid = np.asarray(res.esdf_and_gradients.data, dtype=np.float32)
        shape = tuple(d.size for d in res.esdf_and_gradients.layout.dim)
        origin = (round(res.origin_m.x, 4), round(res.origin_m.y, 4),
                  round(res.origin_m.z, 4))
        return shape, origin, float((grid > -999.9).mean())

    t0 = time.time()
    last, runs, best_obs = None, 0, 0.0
    try:
        while time.time() - t0 < args.deadline:
            shape, origin, observed = probe()
            if shape is None:
                log('  probe failed (service returned success=false); retrying')
                runs, last = 0, None
                time.sleep(args.period)
                continue
            best_obs = max(best_obs, observed)
            runs = runs + 1 if shape == last else 1
            last = shape
            ok_obs = observed >= args.min_observed
            log(f'  shape={shape} origin={origin} observed={observed:.4f} '
                f'stable={runs}/{args.stable_probes} '
                f'observed_ok={ok_obs} t=+{time.time()-t0:.0f}s')
            if runs >= args.stable_probes and ok_obs:
                if expect is not None and shape != expect:
                    log(f'FAIL: grid stabilised at {shape} but --expect-shape '
                        f'is {expect}. cuMotion would latch {shape}; if that is '
                        f'genuinely the saturated shape for this rig, update '
                        f'the expectation, do NOT relax the assert.')
                    return 1
                log(f'GRID_STABLE shape={shape} origin={origin} '
                    f'observed={observed:.4f} after {time.time()-t0:.0f}s')
                return 0
            time.sleep(args.period)
        log(f'FAIL: grid never stabilised within {args.deadline}s '
            f'(last={last}, best observed={best_obs:.4f})')
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
