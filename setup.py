from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'lg580p_gnss_driver'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
    ],
    install_requires=[
        'setuptools',
        'pyserial',
    ],
    zip_safe=True,
    maintainer='kariko',
    maintainer_email='kariko@todo.todo',
    description='Quectel LG580P GNSS ROS2 driver: NMEA/PQTM (PQTMPVT, PQTMTAR) parser',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'lg580p_node = lg580p_gnss_driver.lg580p_node:main',
        ],
    },
)
