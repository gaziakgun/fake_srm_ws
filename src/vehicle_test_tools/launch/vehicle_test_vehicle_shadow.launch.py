"""Existing generator backend + evaluator with the physical-vehicle SHADOW delivery.

Both processes join only the localhost REPLICA and SHADOW test domains; neither joins the
vehicle's domain (vehicle_shadow.py). Never starts Autoware, the relay or the coordinator.
"""
import os

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def start(context):
    from vehicle_test_tools import vehicle_shadow as V
    get = lambda name: LaunchConfiguration(name).perform(context)
    vehicle, replica, shadow = (int(get(n)) for n in ('vehicle_domain', 'replica_domain', 'shadow_domain'))
    V.domains(vehicle, replica, shadow)
    station = V.station_id(get('station_id'))
    hypothetical = get('hypothetical_evaluation')
    if hypothetical not in ('true', 'false'):
        raise RuntimeError('hypothetical_evaluation must be true or false. Nothing was started.')
    if hypothetical == 'true' and replica != V.DEFAULT_REPLICA_DOMAIN:
        raise RuntimeError(f'hypothetical_evaluation requires replica domain {V.DEFAULT_REPLICA_DOMAIN} '
                           '(the dedicated test profile pins it). Nothing was started.')
    path, _ = V.verify_test_input(V.test_input_path(hypothetical == 'true'))
    prefix = os.path.join(get_package_prefix('vehicle_test_tools'), 'lib', 'vehicle_test_tools')
    common = ['--mode', 'shadow', '--live-domain', str(replica), '--shadow-domain', str(shadow),
              '--params-file', str(path)]
    backend = common + ['--vehicle-shadow-delivery', '--vehicle-domain', str(vehicle),
                        '--station-id', str(station), '--fault-profile', 'none']
    if get('log_root'):
        backend += ['--log-root', get('log_root')]
    env = {'ROS_LOCALHOST_ONLY': '1', 'ROS_DOMAIN_ID': str(shadow),
           'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp', 'CYCLONEDDS_URI': ''}
    return [ExecuteProcess(cmd=[os.path.join(prefix, executable)] + args, output='screen', additional_env=env)
            for executable, args in [('vehicle_test_evaluator', common), ('vehicle_test_backend', backend)]]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('vehicle_domain', description='operational domain (XM1: 5); never joined here'),
        DeclareLaunchArgument('replica_domain', default_value='192'),
        DeclareLaunchArgument('shadow_domain', default_value='191'),
        DeclareLaunchArgument('station_id', default_value='0xf0000001'),
        DeclareLaunchArgument('log_root', default_value=''),
        DeclareLaunchArgument('hypothetical_evaluation', default_value='false',
                              description='must match the coordinator launch (same verified test input)'),
        OpaqueFunction(function=start)])
