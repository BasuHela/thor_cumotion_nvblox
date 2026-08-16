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
"""Synthetic depth-camera emulator for nvblox bring-up on the FR3 workspace.

There is no physical depth camera on this machine.  This node stands in for one:
it renders an analytic scene (ground plane + table + one movable box obstacle)
from a fixed camera pose and publishes it on the exact topic/QoS/encoding
contract that ``nvblox_ros`` 4.5 expects, so a RealSense/ZED can later be
dropped in unchanged.

Contract (verified against nvblox_ros 4.5.0 sources and a live ``ros2 node
info``):

* ``camera_0/depth/image``       sensor_msgs/Image, encoding ``32FC1`` (metres)
  or ``16UC1`` (millimetres).  Both are accepted by
  ``nvblox::conversions::depthImageFromRosMessageAsync``.  Depth ``0`` means
  "no return" and is skipped by the TSDF integrator.
* ``camera_0/depth/camera_info`` sensor_msgs/CameraInfo.  nvblox reads the
  intrinsics from ``k[0], k[4], k[2], k[5]`` (fx, fy, cx, cy).
* nvblox synchronises the two with an **ExactTime** policy, therefore both
  messages carry a bit-identical ``header.stamp``.
* TF ``base -> camera_depth_optical_frame`` is published as a *static*
  transform by this node, from the very same pose used for rendering, so the
  render and the transform can never disagree.

Scene (all in the FR3 planning frame ``base``, z up, x forward):

* ground plane at ``ground_plane_z_m`` (default 0.0 = robot mounting plane),
* an axis-aligned table slab (``table_min_m`` .. ``table_max_m``),
* one axis-aligned box obstacle (``box_center_m`` / ``box_size_m``), whose pose
  can be changed at runtime -- either with ``ros2 param set`` or by publishing a
  ``geometry_msgs/Point`` on ``~/set_box_center`` -- to prove that the nvblox
  map updates dynamically.

Two pose modes (``pose_source``)
-------------------------------
``static`` (default, WP-A/WP-B)
    The pose comes from ``camera_target_m`` / ``camera_distance_m`` /
    ``camera_azimuth_deg`` / ``camera_elevation_deg``, this node publishes the
    ``base -> camera`` static TF itself, and everything except the movable box
    is pre-rendered once: ~1.9 ms per frame.

``tf`` (WP-C robot-mounted cameras)
    The pose is looked up from TF **every frame**, so the view moves with the
    arm.  The mount transform (``fr3_link8``/``fr3_hand`` -> optical frame) is
    published by the launch file, not here.  Nothing about the scene can be
    cached, so all three primitives are re-rendered per frame: ~5.3 ms, ~16% of
    one core at 30 Hz.  The image is stamped with the **transform's own time**
    rather than ``now()``, because nvblox re-looks-up ``base -> optical`` at the
    image stamp and tf2 does not extrapolate.

Several instances can feed one nvblox node: ``camera_topic_ns`` selects the
``camera_<i>`` prefix nvblox 4.5 subscribes to, and ``scene_topic_ns`` gives all
instances a shared obstacle-control topic so one message moves the box in every
view at once.

The robot body is deliberately NOT rendered.  There is therefore no self-view
and the cuMotion robot segmenter stays out of scope (setup_nvblox.md §2.6); with
a real camera on a real arm the segmenter becomes mandatory.
"""

import math
import time

import numpy as np

import rclpy
from geometry_msgs.msg import Point, TransformStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
from rclpy.qos import qos_profile_sensor_data, qos_profile_system_default
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener
from tf2_ros import TransformException

INF = np.float32(np.inf)
EPS = np.float32(1e-9)


def _rot_from_quat(x, y, z, w):
    """(x, y, z, w) -> 3x3 rotation matrix."""
    n = math.sqrt(x*x + y*y + z*z + w*w)
    x, y, z, w = x/n, y/n, z/n, w/n
    return np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w),   2*(x*z+y*w)],
        [2*(x*y+z*w),   1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w),   2*(y*z+x*w),   1-2*(x*x+y*y)]])


def _qos(name: str) -> QoSProfile:
    """Map a QoS name onto the profile nvblox's ``input_qos`` param selects."""
    key = name.strip().upper()
    if key in ('SENSOR_DATA', 'SENSOR'):
        return qos_profile_sensor_data
    if key in ('SYSTEM_DEFAULT', 'DEFAULT'):
        return qos_profile_system_default
    if key == 'RELIABLE':
        return QoSProfile(reliability=QoSReliabilityPolicy.RELIABLE,
                          history=QoSHistoryPolicy.KEEP_LAST, depth=5)
    raise ValueError(
        f"Unknown qos '{name}'; use sensor_data, system_default or reliable")


def _quat_from_matrix(m: np.ndarray):
    """Rotation matrix -> (x, y, z, w).  Shepperd's method, numerically safe."""
    t = m[0, 0] + m[1, 1] + m[2, 2]
    if t > 0.0:
        s = math.sqrt(t + 1.0) * 2.0
        return ((m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s,
                (m[1, 0] - m[0, 1]) / s, 0.25 * s)
    if m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        return (0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s,
                (m[2, 1] - m[1, 2]) / s)
    if m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        return ((m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s,
                (m[0, 2] - m[2, 0]) / s)
    s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
    return ((m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s,
            (m[1, 0] - m[0, 1]) / s)


class DepthCamEmulator(Node):

    def __init__(self):
        super().__init__('depth_cam_emulator')

        d = self.declare_parameter
        # --- sensor model (RealSense D435-like, 640x480 depth) ---------------
        self.width = int(d('width', 640).value)
        self.height = int(d('height', 480).value)
        self.fps = float(d('fps', 30.0).value)
        self.fx = float(d('fx', 385.0).value)
        self.fy = float(d('fy', 385.0).value)
        self.cx = float(d('cx', 319.5).value)
        self.cy = float(d('cy', 239.5).value)
        self.min_range_m = float(d('min_range_m', 0.3).value)
        self.max_range_m = float(d('max_range_m', 5.0).value)
        self.encoding = str(d('depth_encoding', '32FC1').value).upper()
        self.qos_name = str(d('qos', 'sensor_data').value)
        self.noise_std = float(d('depth_noise_stddev_m', 0.0).value)

        # --- frames ----------------------------------------------------------
        self.base_frame = str(d('base_frame', 'base').value)
        self.camera_frame = str(
            d('camera_frame', 'camera_depth_optical_frame').value)
        self.publish_tf = bool(d('publish_tf', True).value)

        # --- how the camera pose is obtained ---------------------------------
        # "static": derived from camera_target/distance/azimuth/elevation below
        #           and published by this node as a static TF (WP-A/WP-B).
        # "tf":     looked up from TF every frame (WP-C robot-mounted cameras).
        #           The mount transform is published by the launch file; this
        #           node publishes no TF at all in this mode.
        self.pose_source = str(d('pose_source', 'static').value).lower()
        # Topic prefix, so several instances can feed one nvblox node.  nvblox
        # 4.5 subscribes to camera_<i>/depth/{image,camera_info} for
        # i < num_cameras (kDepthTopicBaseNames in nvblox_node.hpp).
        self.topic_ns = str(d('camera_topic_ns', 'camera_0').value).strip('/')
        # Shared scene-control topic: one Point moves the obstacle in EVERY
        # emulator instance at once, which is what the dual-camera dynamic
        # check needs.  The per-node ~/set_box_center still works too.
        self.scene_ns = str(d('scene_topic_ns', '/nvblox_scene').value)
        self.tf_warn_period_s = float(d('tf_warn_period_s', 5.0).value)

        # --- camera placement: looks at `camera_target_m` from `distance` at
        #     `elevation` above it and `azimuth` around it (0 deg = +x side) ---
        self.cam_target = np.array(
            d('camera_target_m', [0.45, 0.0, 0.20]).value, dtype=np.float64)
        self.cam_distance = float(d('camera_distance_m', 1.5).value)
        self.cam_azimuth = float(d('camera_azimuth_deg', 0.0).value)
        self.cam_elevation = float(d('camera_elevation_deg', 35.0).value)

        # --- scene -----------------------------------------------------------
        self.ground_z = float(d('ground_plane_z_m', 0.0).value)
        self.ground_enabled = bool(d('ground_plane_enabled', True).value)
        self.table_min = np.array(
            d('table_min_m', [0.35, -0.35, 0.0]).value, dtype=np.float64)
        self.table_max = np.array(
            d('table_max_m', [0.85, 0.35, 0.25]).value, dtype=np.float64)
        self.table_enabled = bool(d('table_enabled', True).value)
        self.box_center = np.array(
            d('box_center_m', [0.55, 0.0, 0.40]).value, dtype=np.float64)
        self.box_size = np.array(
            d('box_size_m', [0.15, 0.15, 0.30]).value, dtype=np.float64)
        self.box_enabled = bool(d('box_enabled', True).value)

        self.stats_period_s = float(d('stats_period_s', 10.0).value)

        if self.encoding not in ('32FC1', '16UC1'):
            raise ValueError(
                f"depth_encoding must be 32FC1 or 16UC1, got {self.encoding}")

        if self.pose_source not in ('static', 'tf'):
            raise ValueError(
                f"pose_source must be 'static' or 'tf', got {self.pose_source}")

        self._build_rays()
        self._tf_fail = 0
        self._tf_stall = 0
        self._last_stamp = None
        if self.pose_source == 'static':
            self._build_camera()            # sets R / C from target+distance
            self._set_pose(self.R, self.C)
        else:
            # Pose comes from TF; publishing our own base -> camera transform
            # would fight the mount transform the launch file publishes.
            self.publish_tf = False
            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, self)
            self._set_pose(np.eye(3), np.zeros(3))   # placeholder until TF
        self._build_static_scene()

        qos = _qos(self.qos_name)
        self.pub_img = self.create_publisher(
            Image, f'{self.topic_ns}/depth/image', qos)
        self.pub_info = self.create_publisher(
            CameraInfo, f'{self.topic_ns}/depth/camera_info', qos)
        self.pub_render_ms = self.create_publisher(Float32, '~/render_ms', 10)
        self.create_subscription(Point, '~/set_box_center',
                                 self._on_set_box_center, 10)
        if self.scene_ns:
            self.create_subscription(Point, f'{self.scene_ns}/set_box_center',
                                     self._on_set_box_center, 10)
        self.add_on_set_parameters_callback(self._on_params)

        self._info_msg = self._make_camera_info()
        self._img_msg = self._make_image_shell()

        if self.publish_tf:
            self._tf_bc = StaticTransformBroadcaster(self)
            self._tf_bc.sendTransform(self._make_tf())

        self._n = 0
        self._render_ms = []
        self._valid_frac = []
        self._t_last_stats = time.perf_counter()
        self._t_first = None
        self.create_timer(1.0 / self.fps, self._tick)

        self.get_logger().info(
            f'depth_cam_emulator up: {self.width}x{self.height} @ {self.fps} Hz, '
            f'{self.encoding}, qos={self.qos_name}, pose_source={self.pose_source}, '
            f'topics {self.topic_ns}/depth/*, '
            f'frames {self.base_frame} -> {self.camera_frame}')
        if self.pose_source == 'static':
            self.get_logger().info(
                'camera position in %s = [%.4f, %.4f, %.4f], '
                'look-at [%.3f, %.3f, %.3f]'
                % (self.base_frame, self.C[0], self.C[1], self.C[2],
                   self.cam_target[0], self.cam_target[1], self.cam_target[2]))
        else:
            self.get_logger().info(
                'camera pose is looked up from TF every frame; the image is '
                'stamped with the transform time so nvblox can resolve it')
        self.get_logger().info(self.scene_description())

    # ------------------------------------------------------------------ setup
    def _build_camera(self):
        az = math.radians(self.cam_azimuth)
        el = math.radians(self.cam_elevation)
        offset = self.cam_distance * np.array(
            [math.cos(el) * math.cos(az), math.cos(el) * math.sin(az),
             math.sin(el)])
        self.C = self.cam_target + offset
        fwd = self.cam_target - self.C
        fwd /= np.linalg.norm(fwd)
        world_up = np.array([0.0, 0.0, 1.0])
        if abs(float(fwd @ world_up)) > 0.999:      # degenerate: straight down
            world_up = np.array([1.0, 0.0, 0.0])
        x_opt = np.cross(fwd, world_up)
        x_opt /= np.linalg.norm(x_opt)
        y_opt = np.cross(fwd, x_opt)
        # Columns are the optical-frame axes (x right, y down, z forward)
        # expressed in the base frame.
        self.R = np.column_stack([x_opt, y_opt, fwd])
        self.Cf = self.C.astype(np.float32)

    def _build_rays(self):
        """Optical-frame ray directions. These never change: the intrinsics are
        fixed, so moving the camera only rotates them into the world."""
        uu, vv = np.meshgrid(np.arange(self.width, dtype=np.float64),
                             np.arange(self.height, dtype=np.float64))
        self.npix = self.width * self.height
        self._d = [
            np.ascontiguousarray(((uu - self.cx) / self.fx).reshape(-1)
                                 .astype(np.float32)),
            np.ascontiguousarray(((vv - self.cy) / self.fy).reshape(-1)
                                 .astype(np.float32)),
            np.ones(self.npix, np.float32)]
        # (3, N) row-contiguous so every per-axis op is a flat vector op.
        self.inv_w = np.empty((3, self.npix), np.float32)
        self._lo = np.empty((3, self.npix), np.float32)
        self._hi = np.empty((3, self.npix), np.float32)
        self._a = np.empty(self.npix, np.float32)
        self._b = np.empty(self.npix, np.float32)
        self._t = np.empty(self.npix, np.float32)
        self._scratch = np.empty(self.npix, np.float32)

    def _set_pose(self, R, C):
        """Point the camera: rotate the fixed rays into the base frame and cache
        their reciprocals, which is all the slab/plane tests need."""
        self.R = np.asarray(R, dtype=np.float64)
        self.C = np.asarray(C, dtype=np.float64)
        self.Cf = self.C.astype(np.float32)
        for row in range(3):
            w = self.inv_w[row]
            np.multiply(self._d[0], np.float32(self.R[row, 0]), out=w)
            np.multiply(self._d[1], np.float32(self.R[row, 1]), out=self._scratch)
            np.add(w, self._scratch, out=w)
            np.multiply(self._d[2], np.float32(self.R[row, 2]), out=self._scratch)
            np.add(w, self._scratch, out=w)
            # Guard against exact zeros so 0 * inf never produces a NaN later.
            np.copyto(w, EPS, where=(np.abs(w) < EPS))
            np.divide(np.float32(1.0), w, out=w)

    def _slab(self, bmin, bmax, out):
        """Ray/AABB slab test; `out` gets the entry distance or +inf on miss."""
        for i in range(3):
            np.multiply(self.inv_w[i], np.float32(bmin[i] - self.Cf[i]),
                        out=self._a)
            np.multiply(self.inv_w[i], np.float32(bmax[i] - self.Cf[i]),
                        out=self._b)
            np.minimum(self._a, self._b, out=self._lo[i])
            np.maximum(self._a, self._b, out=self._hi[i])
        np.maximum(self._lo[0], self._lo[1], out=out)
        np.maximum(out, self._lo[2], out=out)
        np.maximum(out, np.float32(0.0), out=out)
        np.minimum(self._hi[0], self._hi[1], out=self._a)
        np.minimum(self._a, self._hi[2], out=self._a)
        np.copyto(out, INF, where=(self._a < out))
        return out

    def _plane(self, z0, out):
        np.multiply(self.inv_w[2], np.float32(z0 - self.Cf[2]), out=out)
        np.copyto(out, INF, where=(out <= 0.0))
        return out

    def _build_static_scene(self):
        """Pre-render everything except the movable box. Only valid while the
        camera itself does not move, i.e. pose_source == "static"."""
        if self.pose_source != 'static':
            self._static_depth = None
            return
        static = np.full(self.npix, INF, np.float32)
        if self.ground_enabled:
            np.minimum(static, self._plane(self.ground_z, self._scratch),
                       out=static)
        if self.table_enabled:
            np.minimum(static,
                       self._slab(self.table_min.astype(np.float32),
                                  self.table_max.astype(np.float32),
                                  self._scratch), out=static)
        self._static_depth = static

    def _box_bounds(self):
        half = 0.5 * self.box_size
        return ((self.box_center - half).astype(np.float32),
                (self.box_center + half).astype(np.float32))

    def scene_description(self) -> str:
        bmin, bmax = self._box_bounds()
        return ('scene: ground_plane z=%.3f (%s) | table [%.3f,%.3f,%.3f]..'
                '[%.3f,%.3f,%.3f] (%s) | box [%.3f,%.3f,%.3f]..[%.3f,%.3f,%.3f] (%s)'
                % (self.ground_z, 'on' if self.ground_enabled else 'OFF',
                   self.table_min[0], self.table_min[1], self.table_min[2],
                   self.table_max[0], self.table_max[1], self.table_max[2],
                   'on' if self.table_enabled else 'OFF',
                   bmin[0], bmin[1], bmin[2], bmax[0], bmax[1], bmax[2],
                   'on' if self.box_enabled else 'OFF'))

    # ------------------------------------------------------------- ROS shells
    def _make_camera_info(self):
        info = CameraInfo()
        info.header.frame_id = self.camera_frame
        info.height = self.height
        info.width = self.width
        info.distortion_model = 'plumb_bob'
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        info.k = [self.fx, 0.0, self.cx,
                  0.0, self.fy, self.cy,
                  0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [self.fx, 0.0, self.cx, 0.0,
                  0.0, self.fy, self.cy, 0.0,
                  0.0, 0.0, 1.0, 0.0]
        return info

    def _make_image_shell(self):
        img = Image()
        img.header.frame_id = self.camera_frame
        img.height = self.height
        img.width = self.width
        img.encoding = self.encoding
        img.is_bigendian = 0
        img.step = self.width * (4 if self.encoding == '32FC1' else 2)
        return img

    def _make_tf(self):
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = self.base_frame
        tf.child_frame_id = self.camera_frame
        tf.transform.translation.x = float(self.C[0])
        tf.transform.translation.y = float(self.C[1])
        tf.transform.translation.z = float(self.C[2])
        qx, qy, qz, qw = _quat_from_matrix(self.R)
        tf.transform.rotation.x = float(qx)
        tf.transform.rotation.y = float(qy)
        tf.transform.rotation.z = float(qz)
        tf.transform.rotation.w = float(qw)
        return tf

    # -------------------------------------------------------------- rendering
    def render(self) -> np.ndarray:
        """Return an (npix,) float32 depth buffer in metres; 0 = no return.

        Assumes _set_pose() already ran for the pose being rendered.
        """
        out = self._t
        if self._static_depth is not None:
            # Static camera: everything but the box was pre-rendered once.
            if self.box_enabled:
                bmin, bmax = self._box_bounds()
                self._slab(bmin, bmax, out)
                np.minimum(out, self._static_depth, out=out)
            else:
                np.copyto(out, self._static_depth)
        else:
            # Moving camera: nothing can be cached, every primitive every frame.
            np.copyto(out, INF)
            if self.ground_enabled:
                np.minimum(out, self._plane(self.ground_z, self._scratch),
                           out=out)
            if self.table_enabled:
                np.minimum(out, self._slab(self.table_min.astype(np.float32),
                                           self.table_max.astype(np.float32),
                                           self._scratch), out=out)
            if self.box_enabled:
                bmin, bmax = self._box_bounds()
                np.minimum(out, self._slab(bmin, bmax, self._scratch), out=out)
        if self.noise_std > 0.0:
            out += np.random.normal(
                0.0, self.noise_std, self.npix).astype(np.float32)
        np.copyto(out, np.float32(0.0),
                  where=(out < self.min_range_m) | (out > self.max_range_m))
        return out

    def _lookup_pose(self):
        """Camera pose from TF. Returns (R, C, stamp) or None if unavailable.

        The image is stamped with the TRANSFORM's own time, not `now()`:
        nvblox re-looks-up base -> optical at the image stamp and tf2 does not
        extrapolate, so stamping with `now()` would make every frame
        untransformable and silently unintegrable.
        """
        try:
            tr = self._tf_buffer.lookup_transform(
                self.base_frame, self.camera_frame, Time())
        except TransformException as exc:
            self._tf_fail += 1
            self.get_logger().warn(
                f'TF {self.base_frame} -> {self.camera_frame} unavailable: '
                f'{exc}', throttle_duration_sec=self.tf_warn_period_s)
            return None
        t = tr.transform.translation
        q = tr.transform.rotation
        return (_rot_from_quat(q.x, q.y, q.z, q.w),
                np.array([t.x, t.y, t.z], dtype=np.float64),
                tr.header.stamp)

    # ------------------------------------------------------------------- loop
    def _tick(self):
        if self.pose_source == 'tf':
            pose = self._lookup_pose()
            if pose is None:
                return                      # no pose, no frame; nothing faked
            R, C, stamp = pose
            # A frame whose transform stamp equals the previous one is a frame
            # nvblox WILL discard: its per-camera gate needs
            # dt > 1/integrate_depth_rate_hz and dt is exactly zero here.  That
            # happens whenever TF advances more slowly than this node renders.
            # Publishing it anyway would quietly inflate the apparent input rate
            # while the integrated rate stayed low, so drop it here and count it
            # -- a non-zero counter means "speed up the TF source", and it is
            # the first thing to look at if the per-camera rate is short.
            key = (stamp.sec, stamp.nanosec)
            if key == self._last_stamp:
                self._tf_stall += 1
                return
            self._last_stamp = key
            self._set_pose(R, C)
        else:
            stamp = self.get_clock().now().to_msg()

        t0 = time.perf_counter()
        depth = self.render()
        if self.encoding == '32FC1':
            payload = depth.tobytes()
        else:
            payload = (depth * 1000.0).astype(np.uint16).tobytes()
        t1 = time.perf_counter()

        # ExactTime sync in nvblox: image and camera_info must share the stamp.
        self._img_msg.header.stamp = stamp
        self._img_msg.data = payload
        self._info_msg.header.stamp = stamp
        self.pub_info.publish(self._info_msg)
        self.pub_img.publish(self._img_msg)

        self._n += 1
        self._valid_frac.append(float((depth > 0.0).mean()))
        self._render_ms.append((t1 - t0) * 1e3)
        if self._t_first is None:
            self._t_first = t1
        now = time.perf_counter()
        if now - self._t_last_stats >= self.stats_period_s:
            r = np.asarray(self._render_ms)
            elapsed = now - self._t_last_stats
            if len(r):
                self.get_logger().info(
                    'emulator[%s]: %d frames in %.1f s -> %.2f Hz | '
                    'render+encode ms mean %.2f p99 %.2f max %.2f | '
                    'valid-pixel frac %.3f | tf_misses %d | tf_stall_skips %d' %
                    (self.topic_ns, len(r), elapsed, len(r) / elapsed, r.mean(),
                     np.percentile(r, 99), r.max(),
                     float(np.mean(self._valid_frac)), self._tf_fail,
                     self._tf_stall))
                msg = Float32()
                msg.data = float(r.mean())
                self.pub_render_ms.publish(msg)
            else:
                self.get_logger().warn(
                    'emulator[%s]: published NO frames in %.1f s '
                    '(tf_misses %d) -- is a TF source running?'
                    % (self.topic_ns, elapsed, self._tf_fail))
            self._render_ms = []
            self._valid_frac = []
            self._t_last_stats = now

    # ------------------------------------------------------- runtime mutation
    def _on_set_box_center(self, msg: Point):
        self.box_center = np.array([msg.x, msg.y, msg.z], dtype=np.float64)
        self.get_logger().info(
            'box moved via topic at ros_time %d.%09d -> center [%.3f, %.3f, %.3f]'
            % (self.get_clock().now().to_msg().sec,
               self.get_clock().now().to_msg().nanosec,
               msg.x, msg.y, msg.z))

    def _on_params(self, params):
        rebuild_static = False
        for p in params:
            if p.name == 'box_center_m':
                self.box_center = np.array(p.value, dtype=np.float64)
            elif p.name == 'box_size_m':
                self.box_size = np.array(p.value, dtype=np.float64)
            elif p.name == 'box_enabled':
                self.box_enabled = bool(p.value)
            elif p.name == 'table_enabled':
                self.table_enabled = bool(p.value)
                rebuild_static = True
            elif p.name == 'ground_plane_enabled':
                self.ground_enabled = bool(p.value)
                rebuild_static = True
            elif p.name == 'depth_noise_stddev_m':
                self.noise_std = float(p.value)
            else:
                continue
        if rebuild_static:
            self._build_static_scene()
        stamp = self.get_clock().now().to_msg()
        self.get_logger().info('params changed at ros_time %d.%09d | %s'
                               % (stamp.sec, stamp.nanosec,
                                  self.scene_description()))
        return SetParametersResult(successful=True)


def main():
    rclpy.init()
    node = DepthCamEmulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # A second SIGINT lands inside rclpy's own teardown and would otherwise
        # surface as a KeyboardInterrupt traceback and exit code -2 on every
        # normal Ctrl-C / `ros2 launch` shutdown.
        try:
            node.destroy_node()
        except (KeyboardInterrupt, Exception):
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except (KeyboardInterrupt, Exception):
            pass


if __name__ == '__main__':
    main()
