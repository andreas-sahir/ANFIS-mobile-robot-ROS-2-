import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_name = 'anfis'
    pkg_share = get_package_share_directory(pkg_name)

    # 1. Include the Simulation Launch
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, 'launch', 'simulation.launch.py')
        )
    )

    # 2. Custom Kinematics (Converts cmd_vel -> wheel velocities)
    omni_controller = Node(
        package=pkg_name,
        executable='omni_controller.py',
        name='omni_controller',
        output='screen'
    )

    # 3. Odometry Publisher (Calculates position from wheel encoders)
    odom_publisher = Node(
        package=pkg_name,
        executable='odometry_publisher.py',
        name='odometry_publisher',
        output='screen'
    )

    anfis_planner = Node(
       package=pkg_name,
       executable='anfis_planner.py',
       name='anfis_planner',
       output='screen'
    )

    return LaunchDescription([
        simulation,
        omni_controller,
        odom_publisher,
        anfis_planner
    ])