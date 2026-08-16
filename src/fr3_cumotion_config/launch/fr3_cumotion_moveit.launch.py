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

"""Run the pinned Franka FR3 MoveIt launch with cuMotion as its default planner.

The Franka launch remains responsible for robot_description, ros2_control,
controller spawning, fake/real hardware selection, gripper state, and RViz.
This wrapper follows NVIDIA's cuMotion Franka example: it augments the MoveIt
planning-pipeline dictionary and starts the FR3-specific cuMotion backend.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

import yaml


def augment_moveit_pipeline(pipeline_config):
    """Convert Franka's legacy single-pipeline dictionary to two pipelines."""
    config_path = os.path.join(
        get_package_share_directory('fr3_cumotion_config'),
        'config',
        'isaac_ros_cumotion_planning.yaml',
    )
    with open(config_path, encoding='utf-8') as config_file:
        cumotion_config = yaml.safe_load(config_file)

    ompl_config = pipeline_config.pop('move_group')
    pipeline_config.update({
        'planning_pipelines': ['isaac_ros_cumotion', 'ompl'],
        'default_planning_pipeline': 'isaac_ros_cumotion',
        'isaac_ros_cumotion': cumotion_config,
        'ompl': ompl_config,
    })


def generate_launch_description():
    base_launch_path = os.path.join(
        get_package_share_directory('franka_fr3_moveit_config'),
        'launch',
        'moveit.launch.py',
    )
    with open(base_launch_path, encoding='utf-8') as launch_file:
        launch_source = launch_file.read()

    launch_source = launch_source.replace(
        'generate_launch_description',
        'generate_fr3_base_launch_description',
    )
    marker = (
        "ompl_planning_pipeline_config['move_group'].update("
        'ompl_planning_yaml)'
    )
    replacement = marker + '\n    augment_moveit_pipeline(ompl_planning_pipeline_config)'
    if marker not in launch_source:
        raise RuntimeError(
            'Pinned Franka MoveIt launch no longer contains the expected '
            'planning-pipeline marker'
        )
    launch_source = launch_source.replace(marker, replacement, 1)
    rviz_marker = 'rviz_node = Node(\n'
    rviz_replacement = (
        rviz_marker
        + "        condition=IfCondition(LaunchConfiguration('launch_rviz')),\n"
    )
    if rviz_marker not in launch_source:
        raise RuntimeError(
            'Pinned Franka MoveIt launch no longer contains the expected '
            'RViz node marker'
        )
    launch_source = launch_source.replace(rviz_marker, rviz_replacement, 1)

    # Execute the pinned upstream launch after applying the same augmentation
    # pattern used by NVIDIA's Isaac ROS cuMotion Franka example.
    exec(compile(launch_source, base_launch_path, 'exec'), globals())
    base_launch_description = generate_fr3_base_launch_description()

    cumotion_launch_path = os.path.join(
        get_package_share_directory('fr3_cumotion_config'),
        'launch',
        'fr3_cumotion.launch.py',
    )
    cumotion_launch = (
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(cumotion_launch_path),
            launch_arguments={
                'read_esdf_world': LaunchConfiguration(
                    'read_esdf_world',
                    default='false',
                ),
                'joint_states_topic': '/joint_states',
            }.items(),
        )
    )
    return LaunchDescription([
        DeclareLaunchArgument(
            'launch_rviz',
            default_value='false',
            description='Start RViz; requires an authorized graphical display.',
        ),
        *base_launch_description.entities,
        cumotion_launch,
    ])
