from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():

    # Get the location of the arm_simulation package
    simulation_pkg = get_package_share_directory('arm_simulation')

    # Include the existing simulation launch file
    simulation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(simulation_pkg, 'launch', 'sim.launch.py')
        )
    )

    # Start the hardware bridge node
    hardware_bridge = Node(
        package='arm_hardware',
        executable='hardware_bridge',
        output='screen'
    )

    return LaunchDescription([
        simulation_launch,
        hardware_bridge
    ])