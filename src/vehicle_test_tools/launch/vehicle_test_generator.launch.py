"""No simulator, production yield node, supervisor, map observer or control remaps."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_prefix
import os


def start(context):
    live = int(LaunchConfiguration('live_domain').perform(context))
    shadow = int(LaunchConfiguration('shadow_domain').perform(context))
    from vehicle_test_tools.policy import domains
    domains(live, shadow)
    executable = os.path.join(get_package_prefix('vehicle_test_tools'), 'lib',
                              'vehicle_test_tools', 'vehicle_test_backend')
    cmd = [executable, '--live-domain', str(live), '--shadow-domain', str(shadow)]
    logs = LaunchConfiguration('log_root').perform(context)
    if logs:
        cmd += ['--log-root', logs]
    return [ExecuteProcess(cmd=cmd, output='screen', additional_env={
        'ROS_LOCALHOST_ONLY': '1', 'ROS_DOMAIN_ID': str(shadow), 'CYCLONEDDS_URI': ''})]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('live_domain', default_value='0'),
        DeclareLaunchArgument('shadow_domain', default_value='191'),
        DeclareLaunchArgument('log_root', default_value=''),
        OpaqueFunction(function=start)])
