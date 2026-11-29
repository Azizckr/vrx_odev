import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'vrx_odev'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aziz-bera',
    maintainer_email='aziz-bera@todo.todo',
    description='VRX WAM-V teleop ve PID kontrol paketi',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'klavye_teleop = vrx_odev.klavye_teleop:main',
            'yon_pid = vrx_odev.yon_pid:main',
            'hedef_pid = vrx_odev.hedef_pid:main',
        ],
    },
)
