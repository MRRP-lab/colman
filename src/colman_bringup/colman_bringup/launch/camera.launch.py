"""Run one camera, and show what it sees.

`camera:=wrist` (the default) or `camera:=overhead` picks the camera. The overhead
camera also gets its fixed base_link transform. `viewer:=false` skips the image window.
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# The colour image each camera publishes, which the viewer shows.
IMAGE_TOPICS = {"wrist": "/wrist/rgb/image", "overhead": "/overhead/rgb/image"}


def make_actions(context):
    camera = LaunchConfiguration("camera").perform(context)
    if camera not in IMAGE_TOPICS:
        raise RuntimeError(
            f"unknown camera '{camera}', use one of {list(IMAGE_TOPICS)}"
        )
    if camera == "wrist":
        publisher = Node(
            package="colman_perception",
            executable="camera_publisher",
            output="screen",
        )
    else:
        # The overhead camera, its base_link transform, and no detector here.
        publisher = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [FindPackageShare("colman_bringup"), "launch", "overhead.launch.py"]
                )
            ),
            launch_arguments={"apriltag": "false", "viewer": "false"}.items(),
        )
    actions = [publisher]
    if LaunchConfiguration("viewer").perform(context).lower() == "true":
        actions.append(
            Node(
                package="colman_perception",
                executable="camera_viewer",
                arguments=[IMAGE_TOPICS[camera]],
                output="screen",
            )
        )
    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "camera",
                default_value="wrist",
                description="Which camera to run: wrist or overhead",
            ),
            DeclareLaunchArgument(
                "viewer",
                default_value="true",
                description="Open an image window showing that camera",
            ),
            OpaqueFunction(function=make_actions),
        ]
    )
