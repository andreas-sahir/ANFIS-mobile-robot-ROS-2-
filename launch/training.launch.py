import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_name = 'anfis'
    pkg_share = get_package_share_directory(pkg_name)

    # 1. Configuration Paths
    urdf_file = os.path.join(pkg_share, 'urdf', 'my_robot.xacro.urdf')
    world_file = os.path.join(pkg_share, 'worlds', 'arena.world')
    
    # 2. Process URDF with xacro
    doc = xacro.process_file(urdf_file)
    robot_description = {'robot_description': doc.toxml()}

    # 3. Start Gazebo Environment
    gazebo_cmd = ExecuteProcess(
        cmd=['gazebo', '--verbose', '-s', 'libgazebo_ros_init.so', 
             '-s', 'libgazebo_ros_factory.so', world_file],
        output='screen'
    )

    # 4. Robot State Publisher (TF Tree)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description]
    )

    # 5. Spawn Robot Entity using the topic
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-entity', 'my_robot', '-topic', 'robot_description', '-z', '0.1'],
        output='screen'
    )

    # 6. Hardware Controllers (Joint Broadcaster & Velocity Controller)
    spawn_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen'
    )

    spawn_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['velocity_controller', '--controller-manager', '/controller_manager'],
        output='screen'
    )

    # 7. Custom Driver Nodes
    omni_driver = Node(
        package=pkg_name,
        executable='omni_controller.py',
        name='omni_controller',
        output='screen'
    )

    odom_publisher = Node(
        package=pkg_name,
        executable='odometry_publisher.py',
        name='odometry_publisher',
        output='screen'
    )

    # 8. Training Logic Nodes
    
    # Training Environment (Spawns Obstacle & Goal)
    training_env = TimerAction(
        period=5.0, 
        actions=[
            Node(
                package=pkg_name,
                executable='training_env.py',
                name='training_env',
                output='screen',
                parameters=[{'training_mode': True}]
            )
        ]
    )

    # ANFIS Learner (The Brain)
    anfis_learner = TimerAction(
        period=7.0,
        actions=[
            Node(
                package=pkg_name,
                executable='anfis_learner.py',
                name='anfis_learner',
                output='screen',
                parameters=[
                    {'training_mode': True},
                    {'collect_data': True},
                    {'save_interval': 10}
                ]
            )
        ]
    )

    # ========================================================================
    # Sequence Manager
    # ========================================================================
    return LaunchDescription([
        gazebo_cmd,
        robot_state_publisher,
        spawn_entity,
        
        # Load Controllers AFTER spawn
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=spawn_entity,
                on_exit=[spawn_broadcaster],
            )
        ),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=spawn_broadcaster,
                on_exit=[spawn_controller],
            )
        ),

        # Start Drivers
        TimerAction(period=2.0, actions=[omni_driver]),
        TimerAction(period=2.0, actions=[odom_publisher]),
        
        # Start Training Loop
        training_env,
        anfis_learner
    ])