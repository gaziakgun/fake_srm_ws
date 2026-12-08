"""Generator transport only. Never start Autoware, the yield node or its supervisor."""
import os
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def start(context):
    from vehicle_test_tools.simulator_delivery import station_id
    from vehicle_test_tools.policy import domains
    live = int(LaunchConfiguration('simulator_domain').perform(context))
    shadow = int(LaunchConfiguration('shadow_domain').perform(context))
    domains(live, shadow, 'simulation-validation')
    if min(live, shadow) < 128:
        raise ValueError('Simulator delivery requires reserved test domains in [128,232]')
    station = station_id(LaunchConfiguration('station_id').perform(context))
    params = LaunchConfiguration('params_file').perform(context)
    from vehicle_test_tools.configuration import AlgorithmConfiguration
    config = AlgorithmConfiguration(params)
    if station not in config.p['monitored_station_ids']:
        raise ValueError('The simulator YAML must explicitly permit the bound station ID')
    prefix = os.path.join(get_package_prefix('vehicle_test_tools'), 'lib', 'vehicle_test_tools')
    common = ['--mode', 'simulation-validation', '--live-domain', str(live),
              '--shadow-domain', str(shadow), '--params-file', params]
    backend = common + ['--simulator-delivery', '--station-id', str(station)]
    logs = LaunchConfiguration('log_root').perform(context)
    if logs:
        backend += ['--log-root', logs]
    env = {'ROS_LOCALHOST_ONLY': '1', 'ROS_DOMAIN_ID': str(shadow),
           'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp', 'CYCLONEDDS_URI': ''}
    return [ExecuteProcess(cmd=[os.path.join(prefix, executable)]+args,
                           output='screen', additional_env=env)
            for executable, args in [('vehicle_test_evaluator', common), ('vehicle_test_backend', backend)]]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('simulator_domain', default_value='180'),
        DeclareLaunchArgument('shadow_domain', default_value='191'),
        DeclareLaunchArgument('station_id', default_value='0xf0000001'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(
            get_package_share_directory('vehicle_test_tools'), 'config', 'simulator_yield_input.yaml')),
        DeclareLaunchArgument('log_root', default_value=''),
        OpaqueFunction(function=start)])
