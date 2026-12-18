"""Standalone launch for the Elegoo Neptune 4 MoveIt Planning Scene publisher."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory("drago_scene_pkg"),
        "config",
        "neptune4_cell.yaml",
    )

    params_arg = DeclareLaunchArgument(
        "params_file",
        default_value=default_params,
        description="YAML parameter file for the Neptune 4 scene publisher",
    )
    bed_y_arg = DeclareLaunchArgument(
        "bed_y_mm",
        default_value="225.0",
        description="Initial Klipper bed Y position in mm (225.0 = presented forward)",
    )
    toolhead_x_arg = DeclareLaunchArgument(
        "toolhead_x_mm",
        default_value="112.5",
        description="Initial Klipper toolhead X position in mm",
    )
    gantry_z_arg = DeclareLaunchArgument(
        "gantry_z_mm",
        default_value="160.0",
        description="Initial Klipper Z height in mm above the PEI bed",
    )
    sample_part_arg = DeclareLaunchArgument(
        "spawn_sample_part",
        default_value="true",
        description="Spawn an orange sample printed part on the PEI bed",
    )
    publish_tf_arg = DeclareLaunchArgument(
        "publish_tf",
        default_value="true",
        description="Broadcast static TF world->neptune4_base->base_link from this node",
    )

    scene_node = Node(
        package="drago_scene_pkg",
        executable="neptune4_scene_node",
        name="neptune4_scene_node",
        output="screen",
        parameters=[
            LaunchConfiguration("params_file"),
            {
                "bed_y_mm": ParameterValue(LaunchConfiguration("bed_y_mm"), value_type=float),
                "toolhead_x_mm": ParameterValue(LaunchConfiguration("toolhead_x_mm"), value_type=float),
                "gantry_z_mm": ParameterValue(LaunchConfiguration("gantry_z_mm"), value_type=float),
                "spawn_sample_part": ParameterValue(LaunchConfiguration("spawn_sample_part"), value_type=bool),
                "publish_tf": ParameterValue(LaunchConfiguration("publish_tf"), value_type=bool),
            },
        ],
    )

    return LaunchDescription(
        [
            params_arg,
            bed_y_arg,
            toolhead_x_arg,
            gantry_z_arg,
            sample_part_arg,
            publish_tf_arg,
            scene_node,
        ]
    )
