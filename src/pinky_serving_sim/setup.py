from glob import glob

from setuptools import setup

package_name = 'pinky_serving_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py') + glob('launch/*.xml')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/worlds', glob('worlds/*.world')),
        ('share/' + package_name + '/maps', glob('maps/*')),
        ('share/' + package_name + '/params', glob('params/*.yaml')),
        ('share/' + package_name + '/behavior_trees', glob('behavior_trees/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='logan',
    description='Pinky serving cafe: MuJoCo world, ground-truth map and Nav2 setup',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'generate = pinky_serving_sim.generate:main',
            'cut_templates = pinky_serving_sim.cut_templates:main',
            'build_plan = pinky_serving_sim.build_plan:main',
            'serve_tour = pinky_serving_sim.serve_tour:main',
            'multi_sim = pinky_serving_sim.multi_sim:main',
        ],
    },
)
