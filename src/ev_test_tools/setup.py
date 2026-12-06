from glob import glob
from setuptools import setup

package_name = 'ev_test_tools'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Gazi',
    maintainer_email='todo@todo.com',
    description='SIM ONLY ev_test_runner backend and PyQt client',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'ev_test_runner = ev_test_tools.node:main',
        'ev_test_qt_panel = ev_test_tools.qt_client:main',
    ]},
)
