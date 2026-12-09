import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'birdseye_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Group08',
    maintainer_email='group08@example.com',
    description='Birdseye autonomous racetrack navigation',
    license='TODO',
    entry_points={
        'console_scripts': [
            'birdseye_calibration = birdseye_navigation.birdseye_calibration:main',
            'lane_detection = birdseye_navigation.lane_detection:main',
            'navigation = birdseye_navigation.navigation:main',
            'birdseye_view = birdseye_navigation.birdseye_view:main',
        ],
    },
)

