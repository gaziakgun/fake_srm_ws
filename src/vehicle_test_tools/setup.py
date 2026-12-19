from glob import glob
from setuptools import setup

setup(name='vehicle_test_tools', version='0.1.0', packages=['vehicle_test_tools'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/vehicle_test_tools']),
                  ('share/vehicle_test_tools', ['package.xml']),
                  ('share/vehicle_test_tools/launch', glob('launch/*.launch.py')),
                  ('share/vehicle_test_tools/config', glob('config/*.yaml'))],
      install_requires=['setuptools'], zip_safe=True, maintainer='Gazi',
      maintainer_email='todo@todo.com', license='Apache-2.0',
      description='Shared isolated V2X test panel; shadow and simulated delivery, vehicle interface disabled',
      tests_require=['pytest'], entry_points={'console_scripts': [
          'vehicle_test_backend = vehicle_test_tools.backend:main',
          'vehicle_test_evaluator = vehicle_test_tools.evaluator:main',
          'vehicle_test_preflight = vehicle_test_tools.preflight:main',
          'vehicle_test_panel = vehicle_test_tools.panel:main',
          'vehicle_test_context_relay = vehicle_test_tools.vehicle_context_relay:main',
          'vehicle_test_stop_bridge = vehicle_test_tools.vehicle_stop_bridge:main',
          'vehicle_test_bench_plant = vehicle_test_tools.bench_vehicle_plant:main',
          'vehicle_test_bench_stack = vehicle_test_tools.bench_stack:main',
          'vehicle_test_arch_c_observer = vehicle_test_tools.arch_c_observer:main']})
