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
    from vehicle_test_tools.delivery import OperatingProfile
    mode = LaunchConfiguration('profile').perform(context)
    OperatingProfile(mode).require_enabled()
    prefix = os.path.join(get_package_prefix('vehicle_test_tools'), 'lib', 'vehicle_test_tools')
    common = ['--mode', mode, '--live-domain', str(live), '--shadow-domain', str(shadow)]
    params = LaunchConfiguration('params_file').perform(context)
    if params:
        common += ['--params-file', params]
    common += ['--config-node', LaunchConfiguration('config_node').perform(context)]
    allow = LaunchConfiguration('allow_test_stations').perform(context)
    if allow not in ('true', 'false'):
        raise ValueError('allow_test_stations must be true or false')
    if allow == 'true':
        common += ['--allow-test-stations']
    backend = [os.path.join(prefix, 'vehicle_test_backend')] + common
    backend += ['--fault-profile', LaunchConfiguration('fault_profile').perform(context)]
    logs = LaunchConfiguration('log_root').perform(context)
    if logs:
        backend += ['--log-root', logs]
    env = {'ROS_LOCALHOST_ONLY': '1', 'ROS_DOMAIN_ID': str(shadow), 'CYCLONEDDS_URI': ''}
    return [ExecuteProcess(cmd=[os.path.join(prefix, 'vehicle_test_evaluator')] + common,
                           output='screen', additional_env=env),
            ExecuteProcess(cmd=backend, output='screen', additional_env=env)]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('live_domain', default_value='0'),
        DeclareLaunchArgument('shadow_domain', default_value='191'),
        DeclareLaunchArgument('log_root', default_value=''),
        DeclareLaunchArgument('profile', default_value='shadow'),
        DeclareLaunchArgument('fault_profile', default_value='none'),
        DeclareLaunchArgument('params_file', default_value=''),
        DeclareLaunchArgument('config_node', default_value='/emergency_yield'),
        DeclareLaunchArgument('allow_test_stations', default_value='false'),
        OpaqueFunction(function=start)])
