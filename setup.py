from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'san_de9_ipar4'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Sánta Roland',
    maintainer_email='narancslee@users.noreply.github.com',
    description=(
        'Industry 4.0 cyber-physical intralogistics AGV cell in ROS 2 Humble.'
    ),
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'agv_simulator = san_de9_ipar4.agv_simulator:main',
            'agv_controller = san_de9_ipar4.agv_controller:main',
            'cell_supervisor = san_de9_ipar4.cell_supervisor:main',
            'live_dashboard = san_de9_ipar4.live_dashboard:main',
        ],
    },
)
