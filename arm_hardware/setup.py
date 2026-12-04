from setuptools import find_packages, setup

package_name = 'arm_hardware'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yassin',
    maintainer_email='yassin@todo.todo',
    description='ROS 2 package for controlling physical robotic arm servos.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'hardware_bridge = arm_hardware.hardware_bridge:main',
        ],
    },
)