"""All-in-one MoveIt 2 + RViz + Elegoo Neptune 4 cell launch for Drago.

Reads TF placement parameters directly from config/neptune4_cell.yaml and injects
them into urdf/drago_neptune4_cell.urdf.xacro so that MoveIt's RobotModel root frame
is `world` (matching RViz Fixed Frame) while keeping the printer's feet at Z = 0.
"""

import math
import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def _load_cell_tf_mappings(yaml_path: str, drago_moveit_share: str) -> dict:
    with open(yaml_path, "r", encoding="utf-8") as f:
        data = yaml.safe_load(f) or {}
    params = data.get("neptune4_scene_node", {}).get("ros__parameters", {})
    return {
        "world_frame": str(params.get("world_frame", "world")),
        "printer_frame": str(params.get("printer_frame", "neptune4_base")),
        "printer_x": str(float(params.get("printer_x", 0.0))),
        "printer_y": str(float(params.get("printer_y", 0.0))),
        "printer_z": str(float(params.get("printer_z", 0.0))),
        "printer_yaw": str(math.radians(float(params.get("printer_yaw_deg", 0.0)))),
        "drago_x": str(float(params.get("drago_x", -0.181))),
        "drago_y": str(float(params.get("drago_y", -0.120))),
        "drago_z": str(float(params.get("drago_z", 0.062))),
        "drago_yaw": str(math.radians(float(params.get("drago_yaw_deg", -90.0)))),
        "initial_positions_file": os.path.join(
            drago_moveit_share, "config", "initial_positions.yaml"
        ),
    }


def generate_launch_description():
    drago_moveit_share = get_package_share_directory("drago_moveit_pkg")
    drago_scene_share = get_package_share_directory("drago_scene_pkg")
    cell_yaml_path = os.path.join(drago_scene_share, "config", "neptune4_cell.yaml")
    cell_xacro_path = os.path.join(drago_scene_share, "urdf", "drago_neptune4_cell.urdf.xacro")

    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Launch RViz with the Drago + Neptune 4 cell layout",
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

    tf_mappings = _load_cell_tf_mappings(cell_yaml_path, drago_moveit_share)

    moveit_config = (
        MoveItConfigsBuilder("Drago", package_name="drago_moveit_pkg")
        .planning_pipelines(pipelines=["ompl"])
        .robot_description(file_path=cell_xacro_path, mappings=tf_mappings)
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .to_moveit_configs()
    )

    # Give KDL a comfortable timeout (50 ms instead of 5 ms) for smooth interactive marker IK
    kinematics_override = {
        "robot_description_kinematics": {
            "arm": {
                "kinematics_solver": "kdl_kinematics_plugin/KDLKinematicsPlugin",
                "kinematics_solver_search_resolution": 0.005,
                "kinematics_solver_timeout": 0.05,
            }
        }
    }

    move_group_capabilities = {
        "capabilities": "move_group/ExecuteTaskSolutionCapability"
    }

    run_move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            kinematics_override,
            move_group_capabilities,
        ],
    )

    rviz_config_file = os.path.join(drago_scene_share, "config", "neptune4_cell.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            kinematics_override,
            moveit_config.planning_pipelines,
        ],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="both",
        parameters=[moveit_config.robot_description],
    )

    ros2_controllers_path = os.path.join(
        drago_moveit_share, "config", "ros2_controllers.yaml"
    )
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[moveit_config.robot_description, ros2_controllers_path],
        output="both",
    )

    arm_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller"],
        output="screen",
    )
    jsb_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
        output="screen",
    )

    # robot_state_publisher already publishes world -> neptune4_base -> base_link from the URDF
    neptune4_scene = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(drago_scene_share, "launch", "neptune4_scene.launch.py")
        ),
        launch_arguments={
            "params_file": cell_yaml_path,
            "bed_y_mm": LaunchConfiguration("bed_y_mm"),
            "toolhead_x_mm": LaunchConfiguration("toolhead_x_mm"),
            "gantry_z_mm": LaunchConfiguration("gantry_z_mm"),
            "spawn_sample_part": LaunchConfiguration("spawn_sample_part"),
            "publish_tf": "false",
        }.items(),
    )

    return LaunchDescription(
        [
            use_rviz_arg,
            bed_y_arg,
            toolhead_x_arg,
            gantry_z_arg,
            sample_part_arg,
            robot_state_publisher,
            ros2_control_node,
            jsb_spawner,
            arm_spawner,
            run_move_group_node,
            rviz_node,
            neptune4_scene,
        ]
    )
