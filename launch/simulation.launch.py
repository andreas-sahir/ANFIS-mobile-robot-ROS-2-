import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_name = 'anfis'
    pkg_share = get_package_share_directory(pkg_name)

    # 1. Paths - FIX: Use the actual file extension
    urdf_file = os.path.join(pkg_share, 'urdf', 'my_robot.xacro.urdf')
    
    # CHECK if arena.world exists, if not use default world
    world_file = os.path.join(pkg_share, 'worlds', 'arena.world')
    
    # Debug: Print paths
    print(f"URDF file exists: {os.path.exists(urdf_file)}")
    print(f"World file exists: {os.path.exists(world_file)}")
    print(f"World file path: {world_file}")
    
    # 2. Process URDF
    if not os.path.exists(urdf_file):
        raise FileNotFoundError(f"URDF file not found: {urdf_file}")
    
    doc = xacro.process_file(urdf_file)
    robot_description = {'robot_description': doc.toxml()}

    # 3. Nodes
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description]
    )

    # 4. Gazebo Command - FIXED with proper path handling
    gazebo_args = ['--verbose', '-s', 'libgazebo_ros_init.so', '-s', 'libgazebo_ros_factory.so']
    
    # Add world file if it exists
    if os.path.exists(world_file):
        gazebo_args.append(world_file)
        print(f"Using world file: {world_file}")
    else:
        print("WARNING: arena.world not found, using empty world")
        # You might want to create a simple world file
        # Create minimal world
        minimal_world = '''<?xml version="1.0"?>
<sdf version="1.6">
  <world name="minimal">
    <include><uri>model://sun</uri></include>
    <include><uri>model://ground_plane</uri></include>
  </world>
</sdf>'''
        
        temp_world_path = '/tmp/minimal.world'
        with open(temp_world_path, 'w') as f:
            f.write(minimal_world)
        gazebo_args.append(temp_world_path)

    cmd_gazebo = ExecuteProcess(
        cmd=['gazebo'] + gazebo_args,
        output='screen',
        shell=False  # Important: set to False for proper signal handling
    )

    # 5. Spawn Entity
    node_spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-entity', 'my_robot', '-topic', 'robot_description', '-z', '0.1'],
        output='screen'
    )

    # 6. Spawners (Hardware Interfaces)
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

    return LaunchDescription([
        node_robot_state_publisher,
        cmd_gazebo,
        node_spawn_entity,
        
        # Load controllers only AFTER robot spawns to prevent errors
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=node_spawn_entity,
                on_exit=[spawn_broadcaster],
            )
        ),
        RegisterEventHandler(
            event_handler=OnProcessExit(
                target_action=spawn_broadcaster,
                on_exit=[spawn_controller],
            )
        ),
    ])