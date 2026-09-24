import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory("emg_hand_bridge"), "config", "bridge.yaml"
    )

    port = DeclareLaunchArgument(
        "port", default_value="/dev/ttyACM0", description="serial port of the Nucleo"
    )
    replay_file = DeclareLaunchArgument(
        "replay_file",
        default_value="",
        description="captured adc_res log to replay instead of reading the port",
    )

    bridge = Node(
        package="emg_hand_bridge",
        executable="bridge",
        name="emg_hand_bridge",
        output="screen",
        parameters=[
            config,
            {
                "port": LaunchConfiguration("port"),
                "replay_file": LaunchConfiguration("replay_file"),
            },
        ],
    )

    return LaunchDescription([port, replay_file, bridge])
