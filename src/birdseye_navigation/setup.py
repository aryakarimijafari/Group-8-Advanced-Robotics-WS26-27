from setuptools import find_packages, setup

package_name = 'birdseye_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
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
            'navigation = birdseye_navigation.navigation:main',
            'birdseye_view = birdseye_navigation.birdseye_view:main',
            'birdseye_debug_view = birdseye_navigation.birdseye_debug_view:main',
        ],
    },
)

