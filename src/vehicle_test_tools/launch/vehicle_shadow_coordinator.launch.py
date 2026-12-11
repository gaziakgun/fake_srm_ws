"""Operator-started SHADOW coordinator in the localhost REPLICA domain (vehicle_shadow.py).

Starts the installed, unchanged cuip_v2x_emergency_yield emergency_yield.launch.py (yield node
+ watchdog supervisor) with the verified test input: deployment_profile shadow,
execute_actions false, dedicated synthetic observation topics, reserved station. Its
/diagnostics, status and every other output stay in the replica domain. The panel never
starts, configures or stops it.

Refuses to start (nothing is launched) unless:
* this process runs with ROS_DOMAIN_ID == replica_domain, ROS_LOCALHOST_ONLY=1 and no
  CYCLONEDDS_URI (run_vehicle_shadow_coordinator.sh sets these for this process only);
* vehicle, replica and shadow domains are distinct, replica/shadow reserved (>= 128);
* the test input equals the installed, pinned production vehicle_shadow.yaml except for the
  four observation-binding keys.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def start(context):
    from vehicle_test_tools import vehicle_shadow as V
    get = lambda name: LaunchConfiguration(name).perform(context)
    vehicle, replica, shadow = (int(get(n)) for n in ('vehicle_domain', 'replica_domain', 'shadow_domain'))
    V.domains(vehicle, replica, shadow)
    if (os.environ.get('ROS_DOMAIN_ID') != str(replica) or os.environ.get('ROS_LOCALHOST_ONLY') != '1'
            or os.environ.get('CYCLONEDDS_URI')):
        raise RuntimeError('Shadow coordinator must run with ROS_DOMAIN_ID=<replica>, ROS_LOCALHOST_ONLY=1 '
                           'and no CYCLONEDDS_URI (use run_vehicle_shadow_coordinator.sh). Nothing was started.')
    if not get('vehicle_model'):
        raise RuntimeError('vehicle_model is required (XM1: pacifica_vehicle). Nothing was started.')
    path, digest = V.verify_test_input()
    share = get_package_share_directory('cuip_v2x_emergency_yield')
    return [
        LogInfo(msg=f'SHADOW TEST COORDINATOR (passive) in replica domain {replica}; vehicle domain {vehicle} '
                    f'is never joined by this launch. Test input {path} sha256 {digest[:12]}'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'emergency_yield.launch.py')),
            launch_arguments=dict(params_file=str(path), use_sim_time='false', execute_actions='false',
                                  deployment_profile='shadow', authorize_active='',
                                  vehicle_model=get('vehicle_model'), start_map_observer='false',
                                  native_pull_over_enabled='false', pull_over_enabled='false').items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('vehicle_domain', description='operational domain (XM1: 5); never joined here'),
        DeclareLaunchArgument('replica_domain', default_value='192'),
        DeclareLaunchArgument('shadow_domain', default_value='191'),
        DeclareLaunchArgument('vehicle_model', default_value=''),
        OpaqueFunction(function=start)])
