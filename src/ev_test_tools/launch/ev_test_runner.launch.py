"""SIM ONLY: start the ev_test_runner backend (RViz test panel / PyQt client backend).

Run it in a terminal with the MANUAL_RUN.md sources (ROS_DOMAIN_ID=0, Cyclone DDS). The
backend opens the T1/T2/T3 terminals itself, so it needs the desktop session (DISPLAY)."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='ev_test_tools', executable='ev_test_runner', name='ev_test_runner', output='screen'),
    ])
