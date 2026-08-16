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
"""Bring up nvblox for the FR3 workspace against a depth source.

    ros2 launch fr3_nvblox_config fr3_nvblox.launch.py

Starts the ``nvblox_node`` from the installed ``ros-jazzy-nvblox-ros`` 4.5.0
debian (never built from source) plus, for ``camera:=synthetic`` (the default),
the depth-camera emulator, which also publishes the static
``base -> camera_depth_optical_frame`` transform.  ``camera:=realsense`` swaps
the emulator for the physical Intel RealSense D435(s) attached to this machine
(``realsense2_camera`` 4.58.1 from apt) -- see the REALSENSE section below.

This launch file touches no robot hardware: it starts no ros2_control node, no
controller manager and no MoveIt, and has no ``robot_ip`` argument.

Arguments (empty string = "leave the value in params/nvblox_fr3.yaml alone"):

  camera            synthetic (one static camera) | dual (two TF-driven D435s
                    on fr3_link8 + fr3_hand) | realsense (physical D435) |
                    zed (not installed)
  tf_source         none | sweep   (who publishes the robot TF for camera:=dual)
  params_file       nvblox parameter file
  voxel_size        override nvblox voxel_size, m
  esdf_rate_hz      override update_esdf_rate_hz
  depth_rate_hz     emulator frame rate, Hz (also the nvblox input rate)
  depth_encoding    32FC1 | 16UC1 (emulator only; camera:=realsense is always
                    16UC1, the D435's native Z16)
  input_qos         SENSOR_DATA | SYSTEM_DEFAULT (must match the emulator)
  weighting_mode    static_mapper.projective_integrator_weighting_mode
  visual_debug      true -> mesh + layer + debug-vis publishing on (benchmarks
                    must run with the default false)
  stats_period_ms   nvblox print_statistics_on_console_period_ms
  box_center        emulator box obstacle centre, "[x, y, z]"
  log_level         ROS log level for both nodes

REALSENSE (``camera:=realsense``, added 2026-08-06)
===================================================

  realsense_rig     ground (default) | wrist | dual
  ground_serial     serial of the GROUND D435 (mandatory pin: two are attached)
  wrist_serial      serial of the WRIST D435
  rs_depth_profile  "848,480,30"
  rs_enable_color   colour stream on/off (off: nvblox integrates depth only)
  rs_publish_tf     let the driver publish its own camera TF tree
  rs_wait_timeout_s fail instead of blocking forever when the camera is absent
  <rig>_cam_parent / _child / _xyz / _quat   the per-rig static extrinsic TF
  wrist_tf_calibrated  refuse the wrist rig until a hand-eye calibration exists

Three things this path exists to get right
------------------------------------------

1. **The Fast DDS large-image profile goes on the CAMERA process.**  It is a
   property of the WRITER's shared-memory segment: an 848x480 16UC1 frame is
   814 080 bytes and does not fit the stock 512 KiB segment / 512 KiB
   maxMessageSize.  Measured 2026-08-06 (session 20,
   log/2026-08-06_realsense_dds_middleware_verdict.log), one D435 at 30 Hz:

       profile on the publisher only   10/10 streams flat 30.0 Hz
       profile on both sides           10/10 streams flat 30.0 Hz
       profile on the SUBSCRIBER only   0/6  streams  (ramps to 14 s, dips to
                                                       1 msg/s -- a null fix)
       no profile at all                2/10 streams  (F22, a per-launch lottery)

   So ``additional_env=extra_env`` is applied to the driver node exactly as it
   already is to nvblox and the emulators, and ``dds_profile:=''`` opts out.

2. **Serial pinning is mandatory.**  Two D435s are on this bus; an unpinned
   driver opens whichever it enumerates first, which is a coin flip.

3. **The ground-camera extrinsic is CALIBRATED (world-eye, 2026-08-09).**  See
   the ``GROUND_CAM_*`` block below for the two-placement ChArUco provenance and
   its ~48 mm residual.  The WRIST camera still has no calibration.

Out of scope on this path, deliberately: the cuMotion robot segmenter.  The
FR3 stands in the ground camera's field of view, so the arm is integrated into
the map as part of the static scene.  That is acceptable for a pipeline
validation with an idle arm and is NOT acceptable once the arm moves -- the
robot would map itself as an obstacle (setup_nvblox.md section 2, decision 6).
"""

import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
import numpy as np
import yaml

# ---------------------------------------------------------------------------
# WP-C robot-mounted cameras.
#
# `fwd` is the optical +z (view direction) and `up` the roll reference, both
# expressed in the MOUNT LINK frame; the quaternion below is derived from them
# with the same construction the emulator uses, so the two can never disagree
# about what "optical frame" means (x right, y down, z forward).
#
# fr3_link8 -> fr3_hand is a FIXED joint (a -45 deg rotation about z), so the
# two cameras are rigidly related and move together; what makes their views
# genuinely different is these offsets and tilts, not independent articulation.
# ---------------------------------------------------------------------------
DUAL_MOUNTS = (
    dict(node='camera_wrist', ns='camera_0', parent='fr3_link8',
         frame='camera_wrist_depth_optical_frame',
         xyz=(0.055, -0.025, -0.030),
         fwd=(0.4226, 0.0, 0.9063), up=(-1.0, 0.0, 0.0)),
    dict(node='camera_hand', ns='camera_1', parent='fr3_hand',
         frame='camera_hand_depth_optical_frame',
         xyz=(-0.045, 0.050, 0.010),
         fwd=(-0.4200, 0.1800, 0.8894), up=(1.0, 0.0, 0.0)),
)


def _optical_quat(fwd, up):
    """(view direction, roll reference) -> (qx, qy, qz, qw) for the optical frame."""
    f = np.asarray(fwd, float); f /= np.linalg.norm(f)
    u = np.asarray(up, float); u /= np.linalg.norm(u)
    if abs(float(f @ u)) > 0.99:
        u = np.array([0.0, 0.0, 1.0])
    x = np.cross(f, u); x /= np.linalg.norm(x)
    m = np.column_stack([x, np.cross(f, x), f])
    t = m[0, 0] + m[1, 1] + m[2, 2]
    if t > 0.0:
        s = math.sqrt(t + 1.0) * 2.0
        q = ((m[2, 1]-m[1, 2])/s, (m[0, 2]-m[2, 0])/s, (m[1, 0]-m[0, 1])/s, 0.25*s)
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        q = (0.25*s, (m[0, 1]+m[1, 0])/s, (m[0, 2]+m[2, 0])/s, (m[2, 1]-m[1, 2])/s)
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        q = ((m[0, 1]+m[1, 0])/s, 0.25*s, (m[1, 2]+m[2, 1])/s, (m[0, 2]-m[2, 0])/s)
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        q = ((m[0, 2]+m[2, 0])/s, (m[1, 2]+m[2, 1])/s, 0.25*s, (m[1, 0]-m[0, 1])/s)
    return q


def _parse_vec(text, n, what):
    """"[a, b, c]" -> [float, ...], with a message that names the argument."""
    try:
        vals = yaml.safe_load(text)
    except Exception as exc:                                  # noqa: BLE001
        raise ValueError(f'{what} is not parseable YAML: {text!r} ({exc})')
    if not isinstance(vals, (list, tuple)) or len(vals) != n:
        raise ValueError(
            f'{what} must be a list of {n} numbers, e.g. '
            f'"[{", ".join("0.0" for _ in range(n))}]"; got {text!r}')
    return [float(v) for v in vals]


# ---------------------------------------------------------------------------
# camera:=realsense -- the two PHYSICAL Intel RealSense D435s on this machine.
#
# Both run firmware 5.17.0.10 on a USB 3.2 link (setup_realsense.md):
#
#   GROUND  050122072489   statically mounted, looking down and back at the FR3
#                          work table.  The one this path was validated with.
#   WRIST   349522071365   NOT mounted on the arm yet and with NO hand-eye
#                          calibration, therefore NO usable transform.  The
#                          plumbing below is complete for it, and
#                          realsense_rig:=wrist|dual refuses to start until
#                          wrist_tf_calibrated:=true says a calibration exists.
#
# `slot` is the nvblox input the camera is remapped onto: nvblox 4.5 subscribes
# to camera_<i>/depth/{image,camera_info} for i < num_cameras
# (kDepthTopicBaseNames, nvblox_node.hpp), so the driver publishes straight into
# the SAME topic names the emulator uses and nothing downstream -- nvblox, the
# bench script, the runbooks -- can tell the difference.
# ---------------------------------------------------------------------------
REALSENSE_CAMERAS = {
    'ground': dict(name='ground', serial_arg='ground_serial', prefix='ground_cam'),
    'wrist': dict(name='wrist', serial_arg='wrist_serial', prefix='wrist_cam'),
}
REALSENSE_RIGS = {
    'ground': ('ground',),
    'wrist': ('wrist',),
    'dual': ('ground', 'wrist'),
}

# ---------------------------------------------------------------------------
# GROUND-CAMERA EXTRINSIC -- CALIBRATED (world-eye), 2026-08-09
#
# base -> ground_depth_optical_frame, measured by the two-placement ChArUco
# protocol (reproduce/realsense_2026-08-06/ground_cam_extrinsic.py):
#
#   method   a ChArUco board's pose in `base` is fixed by touching two printed
#            corners with the FR3 tip under gravity compensation (two_touch_yaw.py:
#            the (0,0) origin, then a point down +X); the ground D435 then solves
#            its own pose from the board it sees.  Run once per placement; the
#            value below is the AVERAGE of the two independent solutions.
#   board    the kept A3 print at 97.5% scale -> physical 48.75 mm squares /
#            37.05 mm markers (NOT nominal 50/38; the calib tool prints a banner).
#            Scale refined 2026-08-11 from 0.96: the printed +X arrow measures
#            195 mm origin->tip vs 200 mm nominal.  The raw 0.96 solves below were
#            analytically rescaled x48.75/48.0 on the camera->board vector
#            (rotation is scale-invariant, so the quats are unchanged).
#   place B  DICT_5X5_50 at (x,y)=(0.2821, 0.1508) m, yaw  0 deg; RMS 0.31 px
#            -> cam xyz [1.178396, 0.104598, 0.863792]   (0.96-solve was
#               [1.164607, 0.105309, 0.850401])
#               cam quat [0.638616, 0.635728, -0.313691, -0.299361]
#   place A  DICT_4X4_50 at (x,y)=(0.2903, 0.2072) m, yaw 91 deg; RMS 0.40 px
#            -> cam xyz [1.152189, 0.139308, 0.842516]   (0.96-solve was
#               [1.138929, 0.140352, 0.829473])
#               cam quat [0.624199, 0.646292, -0.316863, -0.303776]
#   check    the two independent camera solutions agree to 48.4 mm / 2.14 deg
#            (gate 50 mm / 5 deg).  The boards are ~90 deg apart, so this rules
#            out a yaw/origin blunder (that would land them tens of cm apart).
#            The ~48 mm spread IS the residual uncertainty: oblique ~52 deg view
#            + D435 noise, depth cross-check disabled (fr3cam ground has no
#            aligned depth).  Tighten with aligned depth + more placements if a
#            task needs sub-cm.
#
# Quaternion is (x, y, z, w); the optical convention is the ROS one: +z out of
# the lens, +x image-right, +y image-down.  Override per-run with
# ground_cam_xyz / ground_cam_quat -- no code edit is needed.
# ---------------------------------------------------------------------------
GROUND_CAM_XYZ = '[1.165292, 0.121953, 0.853154]'
GROUND_CAM_QUAT = '[0.631435, 0.641038, -0.315291, -0.301582]'

ARGS = (
    ('camera', 'synthetic',
     'Depth source: synthetic (one static camera, WP-A/WP-B) | dual (two '
     'TF-driven D435s on fr3_link8 and fr3_hand, WP-C) | realsense (the '
     'physical D435s, see realsense_rig) | zed.'),
    ('params_file', '', 'nvblox parameter file (default: params/nvblox_fr3.yaml).'),
    ('voxel_size', '', 'Override nvblox voxel_size in metres.'),
    ('esdf_rate_hz', '', 'Override nvblox update_esdf_rate_hz.'),
    ('depth_rate_hz', '30.0', 'Synthetic depth frame rate in Hz.'),
    ('depth_encoding', '',
     'Depth image encoding of the SYNTHETIC emulator: 32FC1 (metres, the '
     'default when empty) or 16UC1 (millimetres). camera:=realsense ignores '
     'it -- the D435 publishes Z16, which reaches ROS as 16UC1, and there is '
     'no converter on that path.'),
    ('input_qos', '', 'nvblox input_qos; the emulator publishes to match.'),
    ('weighting_mode', '', 'Override the TSDF projective weighting mode.'),
    ('visual_debug', 'false', 'Enable mesh/layer/debug-vis publishing.'),
    ('stats_period_ms', '', 'nvblox print_statistics_on_console_period_ms.'),
    ('nvblox_extra_params', '',
     'Extra nvblox parameter overrides as a flat YAML mapping, e.g. '
     '"{static_mapper.esdf_integrator_max_site_distance_vox: 2.0}". Used by '
     'the WP-A tuning matrix; the committed values live in params/.'),
    ('box_center', '', 'Emulator box obstacle centre as "[x, y, z]".'),
    ('tf_source', 'none',
     'Who provides the robot TF that camera:=dual needs. "none" (default): '
     'nobody here -- some other launch already publishes it, which is the case '
     'under fr3_cumotion_nvblox_fake.launch.py. "sweep": start a private '
     'robot_state_publisher plus joint_state_sweeper.py, the lightweight TF '
     'source used for the WP-C benchmark. Never starts a controller.'),
    ('sweep_period_s', '24.0', 'Period of the tf_source:=sweep trajectory.'),
    ('sweep_hold', 'false',
     'tf_source:=sweep holds the start pose instead of sweeping -- the '
     'static-viewpoint control run for the moving-camera benchmark.'),
    ('dds_profile', 'default',
     'Fast DDS XML profile for the launched processes: "default" uses '
     'config/fastdds_large_image.xml (required for a lossless 30 Hz depth '
     'stream), "" leaves FASTRTPS_DEFAULT_PROFILES_FILE untouched, or give a '
     'path. It is applied per-process with additional_env and, for '
     'camera:=realsense, the process that matters is the CAMERA DRIVER: the '
     'fix is writer-side (10/10 vs 0/6 streams, see the module docstring).'),
    ('log_level', 'info', 'ROS logging level for the launched nodes.'),

    # ---- camera:=realsense ------------------------------------------------
    ('realsense_rig', 'ground',
     'Which physical D435(s) camera:=realsense starts. "ground" (default): the '
     'statically mounted camera overlooking the FR3 work table -- the only rig '
     'with a calibrated transform and the one this path was validated with. '
     '"wrist": the arm camera alone. "dual": both, ground on camera_0 and '
     'wrist on camera_1. wrist and dual REFUSE TO START unless '
     'wrist_tf_calibrated:=true, because the wrist camera has no hand-eye '
     'calibration and therefore no transform into the map frame.'),
    ('ground_serial', '050122072489',
     'Serial number of the GROUND D435. Serial pinning is MANDATORY: two D435s '
     'are attached to this machine and an unpinned driver opens whichever one '
     'it enumerates first. A leading underscore is added if missing -- that is '
     'rs_launch.py\'s convention for keeping the serial a string.'),
    ('wrist_serial', '349522071365', 'Serial number of the WRIST D435.'),
    ('rs_depth_profile', '848,480,30',
     'D435 depth stream profile "width,height,fps". 848x480x30 is the D435\'s '
     'native depth mode; nvblox reads the intrinsics from camera_info, so this '
     'needs no other change.'),
    ('rs_enable_color', 'false',
     'Enable the colour stream. Off by default: nvblox runs use_color:=false, '
     'and a second ~921 KB/frame stream costs USB bandwidth and DDS segment '
     'for nothing. Turn it on only to eyeball the scene.'),
    ('rs_publish_tf', 'false',
     'Let the driver publish its own camera_link -> depth_frame -> '
     'depth_optical_frame static tree. OFF by default because the calibrated '
     'transform below already OWNS <name>_depth_optical_frame, and a frame '
     'with two parents is a broken TF tree, not a redundant one. Turning it on '
     'is only correct together with <rig>_cam_child:=<name>_link (and values '
     'that mean the LINK pose); the launch refuses the contradictory '
     'combination rather than producing a silently wrong map.'),
    ('rs_wait_timeout_s', '15.0',
     'Seconds the driver waits for its serial to appear before giving up. The '
     'driver default is -1 = wait forever, which turns an unplugged camera '
     'into a silent hang instead of an error.'),
    ('ground_cam_parent', '',
     'Parent frame of the ground camera transform; "" = the nvblox '
     'global_frame from params (base).'),
    ('ground_cam_child', '',
     'Child frame; "" = <camera_name>_depth_optical_frame, which is what the '
     'driver stamps into the depth image header.'),
    ('ground_cam_xyz', GROUND_CAM_XYZ,
     'CALIBRATED ground-camera translation "[x, y, z]" in the parent frame '
     '(base). Two-placement ChArUco world-eye solve, 2026-08-09; the two '
     'placements agree to 48 mm. See the GROUND_CAM_* block for provenance.'),
    ('ground_cam_quat', GROUND_CAM_QUAT,
     'CALIBRATED ground-camera rotation "[qx, qy, qz, qw]" (ROS optical '
     'convention: +z out of the lens, +x image-right, +y image-down). '
     'Override to re-calibrate -- no code change is needed.'),
    ('wrist_cam_parent', '',
     'Parent frame of the wrist camera transform; "" = the nvblox '
     'global_frame. A real wrist mount would use fr3_link8 or fr3_hand, which '
     'also needs a robot TF source (see tf_source).'),
    ('wrist_cam_child', '',
     'Child frame; "" = <camera_name>_depth_optical_frame.'),
    ('wrist_cam_xyz', '',
     'Wrist-camera translation "[x, y, z]". Deliberately EMPTY: no hand-eye '
     'calibration exists, so there is no honest default to ship.'),
    ('wrist_cam_quat', '',
     'Wrist-camera rotation "[qx, qy, qz, qw]". Deliberately EMPTY.'),
    ('wrist_tf_calibrated', 'false',
     'Set true ONLY when a hand-eye calibration for the wrist D435 actually '
     'exists and wrist_cam_xyz / wrist_cam_quat carry its values. Until then '
     'realsense_rig:=wrist and :=dual refuse to start: a camera whose pose in '
     'the map frame is unknown does not produce a partially-correct map, it '
     'produces a confidently wrong one.'),
    ('robot_segmentation', 'false',
     'realsense only: insert the cuMotion robot segmenter so the FR3 body is '
     'removed from the depth BEFORE nvblox integrates it (else a moving arm '
     'self-maps as a ~0.49 m obstacle at its base). It reads /camera_0/depth/image, '
     'publishes the masked /cumotion/camera_0/world_depth, and nvblox is remapped '
     'onto that. Needs /joint_states and the FR3 URDF/XRDF from fr3_cumotion_config. '
     '*** SCAFFOLD 2026-08-11: NOT yet validated on the real arm (mask coverage / '
     'latency) -- see run_ycb_avoidance_demo.md §3. ***'),
)


def _realsense_source(arg, cams, log_level, extra_env, global_frame, input_qos):
    """Serial-pinned realsense2_camera driver node(s) + the extrinsic TF.

    Each camera is remapped straight onto the ``camera_<slot>/depth/*`` names
    nvblox already subscribes to, so nvblox itself needs no remap and the
    synthetic/dual paths are untouched.  The Fast DDS large-image profile is
    attached to the DRIVER process, because that is the writer whose
    shared-memory segment the 814 080-byte frames have to fit through.
    """
    profile = arg('rs_depth_profile') or '848,480,30'
    if len(profile.split(',')) != 3:
        raise ValueError(
            f'rs_depth_profile must be "width,height,fps", got {profile!r}')
    enable_color = arg('rs_enable_color').lower() in ('true', '1', 'yes')
    publish_tf = arg('rs_publish_tf').lower() in ('true', '1', 'yes')
    wait_timeout = float(arg('rs_wait_timeout_s') or -1.0)

    # The D435 depth stream is Z16 and reaches ROS as 16UC1 (millimetres),
    # which nvblox handles natively (image_conversions.cpp,
    # depthImageFromRosMessageAsync).  depth_encoding only ever configured the
    # EMULATOR; there is no converter on this path and nothing to choose.
    encoding_note = ''
    requested_encoding = arg('depth_encoding').upper()
    if requested_encoding and requested_encoding != '16UC1':
        encoding_note = (f' -- depth_encoding:={requested_encoding} does not '
                         f'apply here and is IGNORED')

    actions = [LogInfo(msg=(
        '\n'
        '================ camera:=realsense =================================\n'
        ' rig            : %s\n'
        ' depth profile  : %s, encoding 16UC1 (Z16, mm)%s\n'
        ' nvblox input   : camera_<slot>/depth/{image,camera_info}, '
        'input_qos %s\n'
        ' DDS profile    : %s\n'
        ' ground-camera extrinsic: CALIBRATED world-eye (2026-08-09),\n'
        ' base -> ground_depth_optical_frame, two-placement ChArUco solve; the\n'
        ' two placements agree to 48 mm / 2.1 deg (that IS the residual). The\n'
        ' WRIST extrinsic is still uncalibrated. Override any rig per-run with\n'
        ' <rig>_cam_xyz / <rig>_cam_quat.\n'
        '*** THE cuMOTION ROBOT SEGMENTER IS NOT RUNNING ***\n'
        ' The FR3 stands in this camera\'s field of view and is integrated as\n'
        ' part of the static scene. Fine for an idle arm; NOT fine once the\n'
        ' arm moves, when it would map itself as an obstacle.\n'
        '===================================================================='
        % (', '.join(cams), profile, encoding_note, input_qos,
           extra_env.get('FASTRTPS_DEFAULT_PROFILES_FILE', '(none)'))))]

    for slot, key in enumerate(cams):
        spec = REALSENSE_CAMERAS[key]
        name = spec['name']
        serial = arg(spec['serial_arg'])
        if not serial:
            raise RuntimeError(
                f'camera:=realsense needs {spec["serial_arg"]}: two D435s are '
                f'attached to this machine and an unpinned driver opens '
                f'whichever one it enumerates first.')
        # rs_launch.py's own convention -- the leading underscore is what keeps
        # the serial a string instead of an integer literal.
        if not serial.startswith('_'):
            serial = '_' + serial

        parent = arg(f'{spec["prefix"]}_parent') or global_frame
        child = arg(f'{spec["prefix"]}_child') or f'{name}_depth_optical_frame'
        xyz_txt = arg(f'{spec["prefix"]}_xyz')
        quat_txt = arg(f'{spec["prefix"]}_quat')
        if not xyz_txt or not quat_txt:
            raise RuntimeError(
                f'the {key} camera has no static transform: '
                f'{spec["prefix"]}_xyz / {spec["prefix"]}_quat are empty. '
                f'nvblox cannot integrate a camera it cannot place in '
                f'{parent!r}.')
        xyz = _parse_vec(xyz_txt, 3, f'{spec["prefix"]}_xyz')
        quat = _parse_vec(quat_txt, 4, f'{spec["prefix"]}_quat')
        norm = math.sqrt(sum(v * v for v in quat))
        if abs(norm - 1.0) > 1e-3:
            raise ValueError(
                f'{spec["prefix"]}_quat is not a unit quaternion '
                f'(|q| = {norm:.6f}); the order is (qx, qy, qz, qw).')
        quat = [v / norm for v in quat]
        if publish_tf and child.endswith('_depth_optical_frame'):
            raise RuntimeError(
                f'rs_publish_tf:=true together with '
                f'{spec["prefix"]}_child:={child!r} would give that frame TWO '
                f'parents -- the driver publishes '
                f'{name}_depth_frame -> {child}, and this launch would publish '
                f'{parent} -> {child}. tf2 keeps only one and the map silently '
                f'lands wherever the loser was. Either leave rs_publish_tf '
                f'false (this launch\'s extrinsic TF owns the optical frame), '
                f'or set '
                f'{spec["prefix"]}_child:={name}_link and give values that '
                f'mean the LINK pose.')

        slot_ns = f'camera_{slot}'
        base_topic = f'/{name}/{name}/depth'
        actions.append(Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            namespace=f'/{name}',
            name=name,
            output='screen',
            parameters=[{
                'camera_name': name,
                'serial_no': serial,
                'depth_module.depth_profile': profile,
                'depth_module.depth_format': 'Z16',
                'enable_depth': True,
                'enable_color': enable_color,
                'enable_infra': False,
                'enable_infra1': False,
                'enable_infra2': False,
                'enable_gyro': False,
                'enable_accel': False,
                'enable_sync': False,
                'pointcloud.enable': False,
                'align_depth.enable': False,
                'colorizer.enable': False,
                'publish_tf': publish_tf,
                'initial_reset': False,
                'wait_for_device_timeout': wait_timeout,
                'diagnostics_period': 0.0,
            }],
            # nvblox subscribes to camera_<i>/depth/{image,camera_info}; the
            # driver publishes <ns>/<name>/depth/{image_rect_raw,camera_info}.
            # Remapping the DRIVER (rather than nvblox) keeps every existing
            # tool, benchmark and runbook that names /camera_0/depth/image
            # working unchanged, and leaves the nvblox node byte-identical to
            # the synthetic and dual paths.
            remappings=[
                (f'{base_topic}/image_rect_raw', f'/{slot_ns}/depth/image'),
                (f'{base_topic}/camera_info', f'/{slot_ns}/depth/camera_info'),
            ],
            arguments=['--ros-args', '--log-level', log_level],
            # WRITER-SIDE, and this is the whole point: an 848x480 16UC1 frame
            # is 814 080 bytes and does not fit the stock 512 KiB Fast DDS
            # shared-memory segment.  Profile on the publisher = 10/10 streams
            # flat 30 Hz; profile on the subscriber only = 0/6 (2026-08-06).
            additional_env=extra_env,
        ))

        actions.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=f'{name}_cam_extrinsic_tf', output='log',
            arguments=['--x', f'{xyz[0]:.12f}', '--y', f'{xyz[1]:.12f}',
                       '--z', f'{xyz[2]:.12f}',
                       '--qx', f'{quat[0]:.12f}', '--qy', f'{quat[1]:.12f}',
                       '--qz', f'{quat[2]:.12f}', '--qw', f'{quat[3]:.12f}',
                       '--frame-id', parent, '--child-frame-id', child]))
        actions.append(LogInfo(msg=(
            '  [%s] serial %s -> %s/depth/{image,camera_info}; '
            'extrinsic TF %s -> %s xyz=%s quat=%s'
            % (name, serial, slot_ns, parent, child,
               [round(v, 4) for v in xyz], [round(v, 6) for v in quat]))))
    return actions


def _launch_setup(context, *_args, **_kwargs):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    share = get_package_share_directory('fr3_nvblox_config')
    params_file = arg('params_file') or os.path.join(
        share, 'params', 'nvblox_fr3.yaml')
    if not os.path.isfile(params_file):
        raise RuntimeError(f'nvblox params file not found: {params_file}')

    camera = arg('camera').lower()
    log_level = arg('log_level')

    # A 640x480 depth frame (1.23 MB as 32FC1) does not fit the stock Fast DDS
    # shared-memory segment, which silently costs ~40% of the frames before they
    # ever reach nvblox.  Scope the fix to the processes started here so the
    # commissioned robot stacks keep the stock DDS configuration.
    dds_profile = arg('dds_profile')
    if dds_profile == 'default':
        dds_profile = os.path.join(share, 'config', 'fastdds_large_image.xml')
    if dds_profile and not os.path.isfile(dds_profile):
        raise RuntimeError(f'dds_profile not found: {dds_profile}')
    extra_env = ({'FASTRTPS_DEFAULT_PROFILES_FILE': dds_profile}
                 if dds_profile else {})

    # ---- nvblox parameter overrides -------------------------------------
    overrides = {}
    if arg('voxel_size'):
        overrides['voxel_size'] = float(arg('voxel_size'))
    if arg('esdf_rate_hz'):
        overrides['update_esdf_rate_hz'] = float(arg('esdf_rate_hz'))
    if arg('input_qos'):
        overrides['input_qos'] = arg('input_qos')
    if arg('weighting_mode'):
        overrides['static_mapper.projective_integrator_weighting_mode'] = \
            arg('weighting_mode')
    if arg('stats_period_ms'):
        overrides['print_statistics_on_console_period_ms'] = \
            int(arg('stats_period_ms'))
    if arg('visual_debug').lower() in ('true', '1', 'yes'):
        # Debug/inspection only.  Mesh integration and layer streaming cost GPU
        # time and must be off for the 30 FPS acceptance runs.
        overrides['update_mesh_rate_hz'] = 2.0
        overrides['publish_layer_rate_hz'] = 2.0
        overrides['publish_debug_vis_rate_hz'] = 2.0
    if camera == 'dual':
        # nvblox 4.5 subscribes to camera_<i>/depth/{image,camera_info} for
        # i < num_cameras (kDepthTopicBaseNames, nvblox_node.hpp), so wiring the
        # second stream is exactly this one parameter plus a second publisher.
        overrides['num_cameras'] = len(DUAL_MOUNTS)

    # The realsense rig has to be resolved BEFORE the nvblox node is built:
    # num_cameras is an nvblox parameter, and a two-camera rig needs it set.
    realsense_cams = ()
    if camera == 'realsense':
        rig = arg('realsense_rig').lower() or 'ground'
        if rig not in REALSENSE_RIGS:
            raise ValueError(
                f'realsense_rig:={rig} is not one of '
                f'{" | ".join(sorted(REALSENSE_RIGS))}.')
        realsense_cams = REALSENSE_RIGS[rig]
        if 'wrist' in realsense_cams and \
                arg('wrist_tf_calibrated').lower() not in ('true', '1', 'yes'):
            # Fail here, loudly, rather than start a camera whose pose in the
            # map frame is a guess.  nvblox does not degrade gracefully on a
            # wrong extrinsic: it fuses the wrong geometry with full confidence.
            raise RuntimeError(
                f'realsense_rig:={rig} needs the WRIST D435 '
                f'({arg("wrist_serial")}), and that camera has NO usable '
                f'transform: it is not mounted on the arm and no hand-eye '
                f'calibration exists (setup_realsense.md). Integrating it would '
                f'fuse real depth at a guessed pose and silently corrupt the '
                f'map -- worse than not mapping at all.\n'
                f'  Use realsense_rig:=ground (the validated rig).\n'
                f'  When a calibration DOES exist, pass all three:\n'
                f'      wrist_tf_calibrated:=true \\\n'
                f'      wrist_cam_parent:=<fr3_link8|fr3_hand|base> \\\n'
                f'      wrist_cam_xyz:="[x, y, z]" '
                f'wrist_cam_quat:="[qx, qy, qz, qw]"\n'
                f'  A robot-mounted parent frame additionally needs a robot TF '
                f'source (see the tf_source argument) and, because the camera '
                f'would then see the arm, the cuMotion robot segmenter.')
        if len(realsense_cams) > 1:
            overrides['num_cameras'] = len(realsense_cams)

    if arg('nvblox_extra_params'):
        extra = yaml.safe_load(arg('nvblox_extra_params'))
        if not isinstance(extra, dict):
            raise ValueError('nvblox_extra_params must be a YAML mapping')
        overrides.update(extra)

    # --- optional cuMotion robot segmenter (realsense only) ------------------
    # When on, the FR3 body is masked out of the depth before nvblox sees it, so
    # nvblox integrates the segmenter's world_depth instead of the raw camera
    # depth.  Off by default -> the synthetic/dual/plain-realsense paths are
    # byte-identical.
    robot_seg = arg('robot_segmentation').lower() in ('true', '1', 'yes')
    WORLD_DEPTH = '/cumotion/camera_0/world_depth'
    nvblox_remaps = []
    if robot_seg:
        if camera != 'realsense':
            raise RuntimeError(
                f'robot_segmentation:=true requires camera:=realsense (there must '
                f'be a real robot in the depth to mask); got camera:={camera}.')
        nvblox_remaps = [('camera_0/depth/image', WORLD_DEPTH)]

    nvblox_node = Node(
        package='nvblox_ros',
        executable='nvblox_node',
        name='nvblox_node',
        output='screen',
        parameters=[params_file, overrides],
        remappings=nvblox_remaps,
        arguments=['--ros-args', '--log-level', log_level],
        additional_env=extra_env,
    )

    # ---- depth source ----------------------------------------------------
    with open(params_file, 'r') as handle:
        node_params = yaml.safe_load(handle)['/nvblox_node']['ros__parameters']

    def emulator_common():
        """Settings every emulator instance must share with nvblox itself."""
        p = {
            'fps': float(arg('depth_rate_hz')),
            'depth_encoding': arg('depth_encoding') or '32FC1',
            'qos': overrides.get('input_qos',
                                 node_params.get('input_qos', 'SENSOR_DATA')),
            'base_frame': node_params.get('global_frame', 'base'),
        }
        if arg('box_center'):
            p['box_center_m'] = [float(v)
                                 for v in yaml.safe_load(arg('box_center'))]
        return p

    if camera == 'dual':
        depth_source = []
        for m in DUAL_MOUNTS:
            qx, qy, qz, qw = _optical_quat(m['fwd'], m['up'])
            depth_source.append(Node(
                package='tf2_ros', executable='static_transform_publisher',
                name=f"{m['node']}_mount_tf", output='log',
                arguments=['--x', str(m['xyz'][0]), '--y', str(m['xyz'][1]),
                           '--z', str(m['xyz'][2]),
                           '--qx', f'{qx:.12f}', '--qy', f'{qy:.12f}',
                           '--qz', f'{qz:.12f}', '--qw', f'{qw:.12f}',
                           '--frame-id', m['parent'],
                           '--child-frame-id', m['frame']]))
            params = emulator_common()
            params.update({
                'pose_source': 'tf',
                'camera_topic_ns': m['ns'],
                'camera_frame': m['frame'],
                'publish_tf': False,
            })
            depth_source.append(Node(
                package='fr3_nvblox_config',
                executable='depth_cam_emulator.py',
                name=m['node'], output='screen', parameters=[params],
                arguments=['--ros-args', '--log-level', log_level],
                # BOTH streams are 1.23 MB at 30 Hz; without the large-segment
                # Fast DDS profile each of them loses ~40% of its frames.
                additional_env=extra_env))

        if arg('tf_source').lower() == 'sweep':
            urdf = os.path.join(
                get_package_share_directory('fr3_cumotion_config'),
                'urdf', 'fr3_hand.urdf')
            if not os.path.isfile(urdf):
                raise RuntimeError(
                    f'tf_source:=sweep needs the FR3 URDF at {urdf}; build '
                    f'fr3_cumotion_config first.')
            with open(urdf, 'r') as handle:
                robot_description = handle.read()
            sweep_args = ['--period', arg('sweep_period_s')]
            if arg('sweep_hold').lower() in ('true', '1', 'yes'):
                sweep_args.append('--hold')
            depth_source += [
                Node(package='robot_state_publisher',
                     executable='robot_state_publisher',
                     name='robot_state_publisher', output='log',
                     parameters=[{
                         'robot_description': robot_description,
                         # MUST be well above the camera frame rate.  The
                         # default is 20 Hz, which makes TF advance more slowly
                         # than the cameras render: consecutive frames then
                         # carry an IDENTICAL transform stamp and nvblox's
                         # per-camera gate (shouldProcess: dt > 1/rate) discards
                         # the duplicate, silently costing ~40% of every stream.
                         'publish_frequency': 200.0,
                     }]),
                Node(package='fr3_nvblox_config',
                     executable='joint_state_sweeper.py',
                     name='joint_state_sweeper', output='screen',
                     arguments=sweep_args + ['--ros-args', '--log-level',
                                             log_level]),
            ]
        return [nvblox_node] + depth_source

    if camera == 'synthetic':
        # The emulator must publish with the QoS nvblox subscribes with, and in
        # the frame nvblox maps in, or the ExactTime sync / TF lookup silently
        # yields zero integrated frames.
        depth_source = [Node(
            package='fr3_nvblox_config',
            executable='depth_cam_emulator.py',
            name='depth_cam_emulator',
            output='screen',
            parameters=[emulator_common()],
            arguments=['--ros-args', '--log-level', log_level],
            additional_env=extra_env,
        )]
    elif camera == 'realsense':
        depth_source = _realsense_source(
            arg, realsense_cams, log_level, extra_env,
            node_params.get('global_frame', 'base'),
            overrides.get('input_qos',
                          node_params.get('input_qos', 'SENSOR_DATA')))
        if robot_seg:
            fr3cm = get_package_share_directory('fr3_cumotion_config')
            urdf = os.path.join(fr3cm, 'urdf', 'fr3_hand.urdf')
            xrdf = os.path.join(fr3cm, 'xrdf', 'fr3_hand.xrdf')
            for f in (urdf, xrdf):
                if not os.path.isfile(f):
                    raise RuntimeError(
                        f'robot_segmentation:=true needs {f}; build '
                        f'fr3_cumotion_config first.')
            # Node param names are the RobotSegmenter plugin's own (not the
            # robot_segmenter.launch.py aliases): additional_buffer_distance is
            # grown around the robot surface to also swallow the bracket/cable.
            # 0.08 -> 0.15 (2026-08-12 real-arm validation): at 0.08, depth
            # edge noise at the arm silhouette (~1.3 m range) lands just OUTSIDE
            # the buffer and integrates as a voxel halo glued to the hand/elbow
            # surface; the halo put every demo waypoint in world collision
            # (PARK -0.022 m, PRE_GRASP -0.080 m at link4) and cuMotion refused
            # INVALID_INITIAL_CSPACE_POSITION. 0.15 swallows the edge noise;
            # the cost is a wider no-integrate/no-clear shadow around the arm.
            # Documented in params/robot_segmentation_fr3.yaml.
            segmenter = ComposableNode(
                package='isaac_ros_cumotion_robot_segmenter',
                plugin='nvidia::isaac_ros::manipulator::RobotSegmenter',
                name='robot_segmenter',
                parameters=[{
                    'input_qos': 'DEFAULT', 'output_qos': 'DEFAULT',
                    'input_qos_depth': 1, 'output_qos_depth': 1,
                    'enable_performance_logging': False,
                    'urdf_path': urdf, 'xrdf_path': xrdf,
                    'additional_buffer_distance': 0.15,
                    'reload_robot_description_topic':
                        '/cumotion/reload_robot_description',
                    'robot_description_service_name':
                        '/cumotion/get_robot_description',
                    'robot_base_frame': 'base',
                }],
                remappings=[
                    ('depth_image', '/camera_0/depth/image'),
                    ('camera_info_depth', '/camera_0/depth/camera_info'),
                    ('joint_states', '/joint_states'),
                    ('robot_mask', '/cumotion/camera_0/robot_mask'),
                    ('robot_depth', WORLD_DEPTH),
                ])
            depth_source = depth_source + [ComposableNodeContainer(
                name='robot_segmenter_container', namespace='',
                package='rclcpp_components', executable='component_container_mt',
                composable_node_descriptions=[segmenter], output='screen',
                additional_env=extra_env)]
    elif camera == 'zed':
        raise NotImplementedError(
            "camera:=zed is not implemented: no ZED is attached to this "
            "machine and the zed driver is not installed in the container. "
            "The two RealSense D435s ARE attached -- use camera:=realsense.")
    else:
        raise ValueError(
            f"Unknown camera:={camera}; expected synthetic, dual, realsense "
            f"or zed.")

    return [nvblox_node] + depth_source


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=h)
         for n, d, h in ARGS] + [OpaqueFunction(function=_launch_setup)])
