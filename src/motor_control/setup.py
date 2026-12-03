from setuptools import setup

package_name = 'motor_control'

setup(
    name=package_name,
    version='0.0.1',

    packages=[package_name],

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
    ],

    install_requires=['setuptools'],

    zip_safe=True,

    maintainer='robotics',

    maintainer_email='robotics@example.com',

    description='Jetson Nano Arduino ROS 2 Motor Control',

    license='Apache-2.0',

    entry_points={
        'console_scripts': [
            'motor_node = motor_control.motor_node:main',
        ],
    },
)
