import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_cfg = os.path.join(
        get_package_share_directory("fake_srm_generator"), "config", "fake_srm.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_cfg),
        # Overrides the yaml value: breadcrumb | lanelet
        DeclareLaunchArgument("ambulance_path_source", default_value="breadcrumb"),
        # srm (legacy) | bsm | both; a goal's output_format overrides it.
        DeclareLaunchArgument("output_format", default_value="srm"),
        # true: every SRM carries the optional J2735 time/position/heading/speed fields.
        DeclareLaunchArgument("srm_optional_fields", default_value="false"),
        Node(
            package="fake_srm_generator",
            executable="fake_srm_action_server",
            name="fake_srm_action_server",
            parameters=[LaunchConfiguration("config"),
                        {"ambulance_path_source": LaunchConfiguration("ambulance_path_source"),
                         "output_format": LaunchConfiguration("output_format"),
                         "srm_optional_fields": ParameterValue(
                             LaunchConfiguration("srm_optional_fields"), value_type=bool)}],
            output="screen",
        ),
    ])
