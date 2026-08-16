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

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    config_share = get_package_share_directory('fr3_cumotion_config')
    cumotion_share = get_package_share_directory('isaac_ros_cumotion')

    urdf_path = os.path.join(config_share, 'urdf', 'fr3_hand.urdf')
    xrdf_path = os.path.join(config_share, 'xrdf', 'fr3_hand.xrdf')
    cumotion_launch = os.path.join(
        cumotion_share, 'launch', 'isaac_ros_cumotion.launch.py'
    )

    read_esdf_world = LaunchConfiguration('read_esdf_world')
    joint_states_topic = LaunchConfiguration('joint_states_topic')

    return LaunchDescription([
        DeclareLaunchArgument(
            'read_esdf_world',
            default_value='false',
            description='Read collision ESDF from nvblox.',
        ),
        DeclareLaunchArgument(
            'joint_states_topic',
            default_value='/joint_states',
            description='Joint-state input for cuMotion.',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(cumotion_launch),
            launch_arguments={
                'cumotion_action_server.urdf_file_path': urdf_path,
                'cumotion_action_server.xrdf_file_path': xrdf_path,
                'cumotion_action_server.joint_states_topic': joint_states_topic,
                'cumotion_action_server.read_esdf_world': read_esdf_world,
                'cumotion_action_server.update_esdf_on_request': read_esdf_world,
                'cumotion_action_server.publish_world_collision_spheres': 'true',
                'cumotion_action_server.publish_self_collision_spheres': 'true',
                'cumotion_action_server.add_ground_plane': 'false',
            }.items(),
        ),
    ])
