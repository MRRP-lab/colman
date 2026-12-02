import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    gripper_type = LaunchConfiguration("gripper_type")
    use_camera = LaunchConfiguration("use_camera")

    moveit_py_yaml = os.path.join(
        get_package_share_directory("colman_moveit_config"),
        "config",
        "moveit_py.yaml",
    )

    moveit_config = (
        MoveItConfigsBuilder(robot_name="colman", package_name="colman_moveit_config")
        .robot_description(
            file_path="config/colman_moveit.urdf.xacro",
            mappings={"gripper_type": gripper_type, "use_camera": use_camera},
        )
        .robot_description_semantic(
            file_path="srdf/colman.srdf.xacro",
            mappings={"gripper_type": gripper_type, "use_camera": use_camera},
        )
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .planning_pipelines(pipelines=["ompl", "pilz_industrial_motion_planner"])
        .moveit_cpp(file_path=moveit_py_yaml)
        .to_moveit_configs()
    )

    motion_server_node = Node(
        package="colman_motion",
        executable="motion_server",
        output="both",
        sigterm_timeout="15",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": False},
            {"gripper_type": gripper_type},
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("gripper_type", default_value="suction"),
            DeclareLaunchArgument("use_camera", default_value="true"),
            motion_server_node,
        ]
    )
