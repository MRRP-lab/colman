"""Start everything for the voice-controlled cube stacking demo.

Arm driver, wrist and overhead cameras, AprilTag detectors, motion server, speech in,
LLM and speech out. Run with `pixi run stack`. Pass `dry:=true` for canned LLM tool
results (no arm moves) or `driver:=false` if the arm driver is already running.
`gripper:=plate` uses the Pico servo gripper (the robotic-gripper Pico sketch).
The microphone is found by name (`mic:=TONOR` by default); pass `mic:=<name or index>`
for another one, or `mic:=` for the system default. `python -m sounddevice` lists them.
When the stack exits (Ctrl+C), it deletes the Fast DDS shared-memory files that no
process still uses, so a killed run does not leave stale ones behind.
"""

import atexit
import glob
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def include(package, *path, **args):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            get_package_share_directory(package) + "/" + "/".join(path)
        ),
        launch_arguments=args.items(),
    )


def remove_unused_dds_shared_memory():
    """Delete /dev/shm/fastrtps_* files that no running process has mapped."""
    in_use = set()
    for maps in glob.glob("/proc/[0-9]*/maps"):
        try:
            with open(maps) as f:
                in_use.update(
                    line.split()[-1] for line in f if "/dev/shm/fastrtps_" in line
                )
        except OSError:
            pass
    for path in glob.glob("/dev/shm/fastrtps_*"):
        if path not in in_use:
            try:
                os.remove(path)
            except OSError:
                pass


def generate_launch_description():
    # Runs after launch has stopped every child, including on Ctrl+C.
    atexit.register(remove_unused_dds_shared_memory)
    dry_run = LaunchConfiguration("dry")
    driver = LaunchConfiguration("driver")
    robot_ip = LaunchConfiguration("robot_ip")
    mic = LaunchConfiguration("mic")
    gripper_type = LaunchConfiguration("gripper")

    return LaunchDescription(
        [
            DeclareLaunchArgument("dry", default_value="false"),
            DeclareLaunchArgument("driver", default_value="true"),
            DeclareLaunchArgument("robot_ip", default_value="192.168.56.101"),
            DeclareLaunchArgument("mic", default_value="TONOR"),
            # plate: the Pico servo gripper (also starts servo_gripper, which writes
            # to the serial port)
            DeclareLaunchArgument("gripper", default_value="suction"),
            Node(
                package="colman_motion",
                executable="servo_gripper",
                output="screen",
                condition=IfCondition(
                    PythonExpression(["'", gripper_type, "' == 'plate'"])
                ),
            ),
            # Arm
            Node(
                package="colman_bringup",
                executable="driver_supervisor",
                output="screen",
                parameters=[{"robot_ip": robot_ip}],
                condition=IfCondition(driver),
            ),
            # Perception
            Node(
                package="colman_perception",
                executable="camera_publisher",
                output="screen",
            ),
            include("colman_bringup", "launch", "apriltag.launch.py"),
            include("colman_bringup", "launch", "overhead.launch.py", viewer="false"),
            Node(
                package="colman_perception",
                executable="world_state",
                output="screen",
                parameters=[{"gripper_type": gripper_type}],
            ),
            # Motion server, after the driver has had time to come up
            TimerAction(
                period=10.0,
                actions=[
                    include(
                        "colman_motion",
                        "launch",
                        "motion_server.launch.py",
                        gripper_type=gripper_type,
                    )
                ],
            ),
            # Voice
            Node(
                package="colman_audio_output", executable="kokoro_tts", output="screen"
            ),
            Node(
                package="colman_audio_input",
                executable="speech_to_text",
                output="screen",
                # The TONOR USB mic, found by name: the built-in input does not
                # support 16 kHz, and a device's index differs between computers and
                # changes when USB audio devices are replugged.
                parameters=[{"input_device": mic}],
            ),
            Node(
                package="colman_llm",
                executable="llm_node",
                output="screen",
                parameters=[{"dry_run": dry_run}],
            ),
        ]
    )
