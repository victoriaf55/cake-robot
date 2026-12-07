from glob import glob

from setuptools import find_packages, setup

package_name = 'cake_dispenser_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Karam Abboud',
    maintainer_email='ka329@duke.edu',
    description='Simulated dispenser motor and dispensing control',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'motor = cake_dispenser_control.motor:main',
            'scene = cake_dispenser_control.scene:main',
            'gazebo_scene = cake_dispenser_control.gazebo_scene:main',
            'draw_demo = cake_dispenser_control.examples.draw_simulation:main',
            'prepare_demo = cake_dispenser_control.examples.test_drawing_pose:main',
            'flow = cake_dispenser_control.flow:main',
            'frosting = cake_dispenser_control.frosting:main',
            'demo_nozzle = cake_dispenser_control.examples.demo_nozzle:main',
            'synthetic_camera = cake_dispenser_control.synthetic_camera:main',
        ],
    },
)
