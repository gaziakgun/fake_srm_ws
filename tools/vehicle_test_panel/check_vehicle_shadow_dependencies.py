#!/usr/bin/env python3
"""Read-only dependency check for the physical-vehicle SHADOW test (VEHICLE_SHADOW_INTEGRATION.md).

  python3 check_vehicle_shadow_dependencies.py --panel-repo <fake_srm_ws> --yield-repo <repo> \
      [--stage prebuild|installed] [--output report.json]

What it does: parses the Python sources of fake_srm_generator, vehicle_test_tools and
cuip_v2x_emergency_yield (no import of them), lists every third-party top-level module they
import and locates each with importlib.util.find_spec (top-level only: nothing is imported or
executed). It then looks up required ROS packages in the ament index and message definitions as
files. With --stage installed it also checks the built panel packages and their executables.

What it never does: initialize ROS/DDS, join any domain, import the checked packages, install,
build, write anywhere except --output, or change the environment.
Exit 0: all required items present. Exit 1: something is missing (listed). Exit 2: usage error.
"""
import argparse
import ast
import importlib.util
import json
import os
import shutil
import sys
import time
from pathlib import Path

SOURCES = {'fake_srm_generator': 'src/fake_srm_generator/fake_srm_generator',
           'vehicle_test_tools': 'src/vehicle_test_tools/vehicle_test_tools'}
YIELD_SOURCE = 'cuip_v2x_emergency_yield'
OWN = {'fake_srm_generator', 'vehicle_test_tools', 'cuip_v2x_emergency_yield', 'fake_srm_interfaces'}
# ROS packages that must already exist in the Autoware / Emergency Yield installation.
PREREQUISITE_PACKAGES = (
    'rclpy', 'std_msgs', 'std_srvs', 'diagnostic_msgs', 'nav_msgs', 'geometry_msgs', 'visualization_msgs',
    'rosidl_runtime_py', 'ament_index_python', 'launch', 'launch_ros', 'rmw_cyclonedds_cpp',
    'autoware_map_msgs', 'autoware_planning_msgs', 'autoware_adapi_v1_msgs', 'autoware_control_msgs',
    'tier4_control_msgs', 'autoware_lanelet2_extension_python', 'cuip_v2x_emergency_yield',
    'pacifica_vehicle_description')
BUILT_PACKAGES = ('fake_srm_interfaces', 'fake_srm_generator', 'vehicle_test_tools')
MESSAGES = ('nav_msgs/msg/Odometry', 'autoware_planning_msgs/msg/Trajectory',
            'autoware_planning_msgs/msg/LaneletRoute', 'autoware_map_msgs/msg/LaneletMapBin',
            'autoware_map_msgs/msg/MapProjectorInfo', 'autoware_adapi_v1_msgs/msg/OperationModeState',
            'autoware_adapi_v1_msgs/msg/RouteState', 'tier4_control_msgs/msg/IsStopped',
            'std_msgs/msg/String', 'diagnostic_msgs/msg/DiagnosticArray')
EXECUTABLES_PREBUILD = ('ros2', 'colcon')
EXECUTABLES_INSTALLED = ('rviz2',)
PANEL_EXECUTABLES = ('vehicle_test_backend', 'vehicle_test_evaluator', 'vehicle_test_panel',
                     'vehicle_test_context_relay')


def imports(root):
    found = {}
    for path in sorted(Path(root).rglob('*.py')):
        try:
            tree = ast.parse(path.read_text(encoding='utf-8'), str(path))
        except (SyntaxError, UnicodeDecodeError) as exc:
            found.setdefault('<unparsable>', []).append(f'{path}: {exc}')
            continue
        for node in ast.walk(tree):
            names = []
            if isinstance(node, ast.Import):
                names = [a.name for a in node.names]
            elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
                names = [node.module]
            for name in names:
                found.setdefault(name.split('.')[0], []).append(str(path.relative_to(root)))
    return found


def locate(module):
    try:
        spec = importlib.util.find_spec(module)   # top-level only: parent import not needed
    except (ImportError, ValueError) as exc:
        return None, str(exc)
    if spec is None:
        return None, 'not found'
    version = None
    try:
        from importlib.metadata import version as dist_version
        version = dist_version(module)
    except Exception:  # noqa: BLE001 - metadata name often differs from the module name
        pass
    return spec.origin or 'namespace', version


def ament_prefix(package):
    for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(os.pathsep):
        if prefix and (Path(prefix)/'share/ament_index/resource_index/packages'/package).exists():
            return prefix
    return None


def message_file(name):
    package, kind, base = name.split('/')
    prefix = ament_prefix(package)
    path = Path(prefix)/'share'/package/kind/(base+'.msg') if prefix else None
    return str(path) if path and path.exists() else None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--panel-repo', required=True, help='fake_srm_ws checkout')
    parser.add_argument('--yield-repo', required=True, help='cuip_v2x_emergency_yield checkout')
    parser.add_argument('--stage', choices=('prebuild', 'installed'), default='installed')
    parser.add_argument('--output')
    o = parser.parse_args(argv)
    panel, yield_repo = Path(o.panel_repo).resolve(), Path(o.yield_repo).resolve()
    roots = {name: panel/rel for name, rel in SOURCES.items()}
    roots[YIELD_SOURCE] = yield_repo/YIELD_SOURCE
    missing_roots = [str(p) for p in roots.values() if not p.is_dir()]
    if missing_roots:
        print('Source directories not found: ' + ', '.join(missing_roots), file=sys.stderr)
        return 2
    stdlib = set(sys.stdlib_module_names)
    modules = {}
    for owner, root in roots.items():
        for module, files in imports(root).items():
            if module in stdlib or module in OWN or module == '__future__':
                continue
            entry = modules.setdefault(module, dict(used_by=set()))
            entry['used_by'].add(owner)
    report = dict(tool='check_vehicle_shadow_dependencies', stage=o.stage, python=sys.version.split()[0],
                  executable=sys.executable, wall_time=time.time(),
                  environment={k: os.environ.get(k) for k in ('ROS_DISTRO', 'RMW_IMPLEMENTATION')},
                  python_modules={}, ros_packages={}, messages={}, executables={}, missing=[])
    for module in sorted(modules):
        origin, version = locate(module)
        report['python_modules'][module] = dict(used_by=sorted(modules[module]['used_by']),
                                                origin=origin, version=version if origin else None,
                                                error=None if origin else version)
        if not origin:
            report['missing'].append('python module ' + module)
    packages = PREREQUISITE_PACKAGES + (BUILT_PACKAGES if o.stage == 'installed' else ())
    for package in packages:
        report['ros_packages'][package] = ament_prefix(package)
        if not report['ros_packages'][package]:
            report['missing'].append('ROS package ' + package)
    for name in MESSAGES:
        report['messages'][name] = message_file(name)
        if not report['messages'][name]:
            report['missing'].append('message ' + name)
    for exe in EXECUTABLES_PREBUILD + (EXECUTABLES_INSTALLED if o.stage == 'installed' else ()):
        report['executables'][exe] = shutil.which(exe)
        if not report['executables'][exe]:
            report['missing'].append('executable ' + exe)
    if o.stage == 'installed':
        prefix = ament_prefix('vehicle_test_tools')
        for exe in PANEL_EXECUTABLES:
            path = Path(prefix)/'lib/vehicle_test_tools'/exe if prefix else None
            report['executables'][exe] = str(path) if path and path.exists() else None
            if not report['executables'][exe]:
                report['missing'].append('executable ' + exe)
    report['ok'] = not report['missing']
    text = json.dumps(report, indent=2, default=sorted)
    if o.output:
        Path(o.output).write_text(text + '\n')
    print(text)
    print(('PASS' if report['ok'] else 'FAIL: ' + '; '.join(report['missing'])), file=sys.stderr)
    return 0 if report['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
