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
"""Publish a slow, repeatable FR3 joint sweep so the WP-C cameras keep moving.

THIS NODE CANNOT MOVE A ROBOT.  It publishes ``sensor_msgs/JointState`` on
``/joint_states``, which only ``robot_state_publisher`` consumes to produce TF.
It talks to no controller, loads no ros2_control hardware interface, and has no
robot IP.  It exists so the dual-camera benchmark has moving viewpoints without
starting MoveIt or a controller manager -- the lightest possible TF source.

Do not run it alongside the fake-hardware ros2_control stack: that stack already
publishes ``/joint_states`` from its mock hardware and two publishers on that
topic would fight.  ``fr3_nvblox.launch.py tf_source:=sweep`` starts this node
plus its own ``robot_state_publisher``; ``tf_source:=none`` (the default) leaves
TF entirely to whoever else is running, which is what
``fr3_cumotion_nvblox_fake.launch.py`` needs.

Trajectory: q(t) = q0 + A * sin(2*pi*t/T + phi), continuous in position and
velocity, exactly periodic in ``period`` seconds so any two runs of the same
length see the same viewpoints.

The default q0/A/phi were solved offline against the FR3 URDF, not guessed:
  * q0 places ``fr3_hand`` at (0.280, -0.373, 0.785) m with the tool axis
    pointing at the box centre -- an oblique view from the -y side.  Looking
    straight down at the box is not usable: the FR3 can only reach ~0.85 m and
    the box top is at 0.55 m, which leaves less than the 0.30 m D435 blind zone.
  * every joint stays inside its URDF limit across the whole sweep, with margin;
  * the closest approach of either camera to the table/box AABBs is 0.32 m,
    i.e. just outside the D435 minimum range, so the obstacle never dissolves
    into the blind zone;
  * both cameras keep ~92% of their pixels on scene geometry.
Re-derivation and the constraint check live in the WP-C evidence log.
"""

import argparse
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

ARM_JOINTS = [f'fr3_joint{i}' for i in range(1, 8)]
FINGER_JOINTS = ['fr3_finger_joint1', 'fr3_finger_joint2']

# Solved offline against the URDF; see the module docstring.
Q0 = [-0.319780, 0.012721, -0.863668, -1.211884, 0.963760, 0.929553, 0.785000]
AMP = [0.215234, 0.105225, 0.167404, 0.143489, 0.239148, 0.160255, 0.334808]
PHS = [0.000000, 1.050000, 2.100000, 3.140000, 4.190000, 5.240000, 0.520000]


class JointStateSweeper(Node):

    def __init__(self, args):
        super().__init__('joint_state_sweeper')
        self.period = float(self.declare_parameter(
            'period_s', args.period).value)
        self.rate = float(self.declare_parameter('rate_hz', args.rate).value)
        self.finger = float(self.declare_parameter(
            'finger_position_m', args.finger).value)
        self.hold = bool(self.declare_parameter('hold_still', args.hold).value)
        self.q0 = list(self.declare_parameter('q0', Q0).value)
        self.amp = list(self.declare_parameter('amplitude', AMP).value)
        self.phase = list(self.declare_parameter('phase', PHS).value)
        for name, v in (('q0', self.q0), ('amplitude', self.amp),
                        ('phase', self.phase)):
            if len(v) != 7:
                raise ValueError(f'{name} must have 7 entries, got {len(v)}')

        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.msg = JointState()
        self.msg.name = ARM_JOINTS + FINGER_JOINTS
        self.t0 = self.get_clock().now()
        self.create_timer(1.0 / self.rate, self._tick)
        self.get_logger().info(
            'joint_state_sweeper: %s, period %.1f s at %.0f Hz, fingers %.3f m'
            % ('HOLDING STILL' if self.hold else 'sweeping',
               self.period, self.rate, self.finger))
        self.get_logger().info(f'  q0        = {[round(v, 4) for v in self.q0]}')
        self.get_logger().info(f'  amplitude = {[round(v, 4) for v in self.amp]}')

    def _tick(self):
        now = self.get_clock().now()
        t = (now - self.t0).nanoseconds * 1e-9
        if self.hold:
            q = list(self.q0)
        else:
            w = 2.0 * math.pi * t / self.period
            q = [self.q0[i] + self.amp[i] * math.sin(w + self.phase[i])
                 for i in range(7)]
        self.msg.header.stamp = now.to_msg()
        self.msg.position = q + [self.finger, self.finger]
        self.pub.publish(self.msg)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--period', type=float, default=24.0)
    ap.add_argument('--rate', type=float, default=100.0,
                    help='JointState rate; keep well above the camera frame '
                         'rate so consecutive frames get distinct TF stamps')
    ap.add_argument('--finger', type=float, default=0.035)
    ap.add_argument('--hold', action='store_true',
                    help='publish q0 forever (static-viewpoint control run)')
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = JointStateSweeper(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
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
