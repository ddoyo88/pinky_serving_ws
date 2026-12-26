from glob import glob

from setuptools import setup

package_name = 'pinky_dashboard'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/web', glob('web/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='logan',
    description='Pinky serving web dashboard (calibration first)',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'dashboard = pinky_dashboard.server:main',
            'overhead_calib = pinky_dashboard.overhead_calib:main',
            'cafe_bridge = pinky_dashboard.cafe_bridge:main',
        ],
    },
)
