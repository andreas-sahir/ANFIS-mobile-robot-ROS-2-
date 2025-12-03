#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity, SetEntityState
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
from ament_index_python.packages import get_package_share_directory # NEW IMPORT
import random, math, time, os

class TrainingEnv(Node):
    def __init__(self):
        super().__init__('training_env')
        self.spawn_cl = self.create_client(SpawnEntity, '/spawn_entity')
        self.set_cl = self.create_client(SetEntityState, '/set_entity_state')
        
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/training_goal', 10)
        
        self.create_subscription(Odometry, '/ground_truth/pose', self.cb_odom, 10)
        self.create_subscription(LaserScan, '/us_front/scan', self.cb_scan, qos_profile_sensor_data)
        
        self.robot_pose = None
        self.min_dist = 10.0
        self.goal = [0,0]
        self.episode_num = 0
        
        # --- ROBUST PATH FINDING ---
        # This automatically finds: .../install/anfis/share/anfis/meshes/...
        pkg_path = get_package_share_directory('anfis')
        self.obs_path = os.path.join(pkg_path, "meshes", "obstacle.sdf")
        self.goal_path = os.path.join(pkg_path, "meshes", "goal.sdf")
        
        self.get_logger().info(f"Loading assets from: {pkg_path}/meshes")

        self.spawn_cl.wait_for_service()
        self.spawn("u_obstacle", self.obs_path, -3, 4)
        self.spawn("goal_marker", self.goal_path, -3, 4)
        
        time.sleep(2)
        self.reset_episode()
        self.timer = self.create_timer(0.5, self.check)

        # NEW: Load movable wall model
        movable_wall_path = os.path.join(pkg_path, "meshes", "obstacle.sdf")
        self.movable_wall_path = movable_wall_path
        
        # NEW: Wall dimensions for calculations
        self.wall_width = 3.0    # meters (opening width between walls)
        self.wall_depth = 3.0    # meters (depth from opening to back wall)
        self.wall_thickness = 0.2
        
        # NEW: Door orientation mapping
        # 0°: open at top (positive Y)
        # 90°: open at right (positive X)
        # 180°: open at bottom (negative Y)
        # 270°: open at left (negative X)
        self.door_orientations = [0, 90, 180, 270]
        
        # NEW: Store movable wall info
        self.movable_wall_pose = None

    def spawn(self, name, path, x, y):
        if not os.path.exists(path):
            self.get_logger().error(f"FILE NOT FOUND: {path}")
            return
        
        req = SpawnEntity.Request()
        req.name = name
        req.xml = open(path, 'r').read()
        req.initial_pose.position.x = float(x)
        req.initial_pose.position.y = float(y)
        req.initial_pose.position.z = 0.05
        self.spawn_cl.call_async(req)

    def cb_odom(self, msg): self.robot_pose = msg.pose.pose
    def cb_scan(self, msg): 
        if msg.ranges: self.min_dist = min(msg.ranges)

    def reset_episode(self):
        self.episode_num += 1
        self.get_logger().info(f">>> STARTING EPISODE {self.episode_num} <<<")
        
        # 1. Randomize Movable Wall Position (avoid edges of arena)
        # Arena is 15x15, keep wall 4 meters from edges
        wall_x = random.uniform(-5.5, 5.5)
        wall_y = random.uniform(-5.5, 5.5)
        
        # 2. Random door orientation
        door_orientation = random.choice(self.door_orientations)
        
        # 3. Spawn wall and get goal position
        goal_x, goal_y = self.spawn_movable_wall(door_orientation, wall_x, wall_y)
        self.goal = [goal_x, goal_y]
        
        # 4. Spawn Goal Marker
        self.move("goal_marker", goal_x, goal_y, 0)
        
        # 5. Publish Goal
        p = PoseStamped()
        p.header.frame_id = "world"
        p.pose.position.x = goal_x
        p.pose.position.y = goal_y
        self.goal_pub.publish(p)
        
        # 6. Spawn Robot in Safe Location (outside wall area)
        # Create safe zones away from the wall
        safe_locations = self.generate_safe_locations(wall_x, wall_y, door_orientation)
        spawn_loc = random.choice(safe_locations)
        
        rx = spawn_loc[0] + random.uniform(-0.5, 0.5)
        ry = spawn_loc[1] + random.uniform(-0.5, 0.5)
        ryaw = random.uniform(0, 6.28)
        
        self.move("my_robot", rx, ry, ryaw)
        self.get_logger().info(f"Robot spawned at ({rx:.2f}, {ry:.2f})")

    def move(self, name, x, y, yaw):
        req = SetEntityState.Request()
        req.state.name = name
        req.state.pose.position.x = float(x)
        req.state.pose.position.y = float(y)
        req.state.pose.position.z = 0.02 # Lift slightly to prevent floor clipping
        
        cy=math.cos(yaw*0.5); sy=math.sin(yaw*0.5)
        req.state.pose.orientation.w = cy
        req.state.pose.orientation.z = sy
        self.set_cl.call_async(req)

    def check(self):
        if not self.robot_pose: return
        dx = self.goal[0] - self.robot_pose.position.x
        dy = self.goal[1] - self.robot_pose.position.y
        dist = math.sqrt(dx*dx + dy*dy)
        
        if dist < 0.5:
            self.get_logger().info("SUCCESS! Goal Reached.")
            self.stop_robot()
            time.sleep(0.5)
            self.reset_episode()
        elif self.min_dist < 0.2:
            self.get_logger().info("CRASH! Wall Hit.")
            self.stop_robot()
            time.sleep(0.5)
            self.reset_episode()
            
    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    def spawn_movable_wall(self, orientation, center_x=0, center_y=0):
        """Spawn properly sized movable wall with door opening"""
        # First, delete existing wall if any
        # (In practice, you'd need a delete service, but Gazebo will replace with same name)
        
        req = SpawnEntity.Request()
        req.name = "movable_wall"
        
        # Read the SDF file
        with open(self.movable_wall_path, 'r') as f:
            req.xml = f.read()
        
        # Set position at the center of the back wall (not center of U)
        req.initial_pose.position.x = float(center_x)
        req.initial_pose.position.y = float(center_y)
        req.initial_pose.position.z = 0.05  # Slightly above ground
        
        # Convert orientation to quaternion
        yaw_rad = math.radians(orientation)
        cy = math.cos(yaw_rad * 0.5)
        sy = math.sin(yaw_rad * 0.5)
        req.initial_pose.orientation.w = cy
        req.initial_pose.orientation.z = sy
        
        self.spawn_cl.call_async(req)
        
        # Calculate goal position INSIDE the U-shaped area
        # Goal should be placed near the back wall (bottom of the U)
        goal_offset = self.wall_depth * 0.7  # 70% towards the back
        
        # Based on orientation, calculate goal position
        if orientation == 0:    # Open at top (positive Y)
            goal_x = center_x
            goal_y = center_y - goal_offset  # Move inside from opening
        elif orientation == 90: # Open at right (positive X)
            goal_x = center_x - goal_offset
            goal_y = center_y
        elif orientation == 180: # Open at bottom (negative Y)
            goal_x = center_x
            goal_y = center_y + goal_offset
        else: # 270°, open at left (negative X)
            goal_x = center_x + goal_offset
            goal_y = center_y
        
        self.get_logger().info(f"Wall at ({center_x}, {center_y}), orientation: {orientation}°")
        self.get_logger().info(f"Goal placed at ({goal_x}, {goal_y})")
        
        return goal_x, goal_y
    def generate_safe_locations(self, wall_x, wall_y, orientation):
        """Generate safe spawn locations based on wall position and orientation"""
        safe_locations = []
        
        # Generate points around the perimeter of the arena
        # but away from the wall's opening
        arena_margin = 6.0  # Keep robot 1m from arena walls
        
        # Points around the arena perimeter
        perimeter_points = [
            (-arena_margin, -arena_margin),  # Bottom-left
            (0, -arena_margin),              # Bottom
            (arena_margin, -arena_margin),   # Bottom-right
            (arena_margin, 0),               # Right
            (arena_margin, arena_margin),    # Top-right
            (0, arena_margin),               # Top
            (-arena_margin, arena_margin),   # Top-left
            (-arena_margin, 0)               # Left
        ]
        
        # Filter out points that are too close to wall opening
        for point in perimeter_points:
            px, py = point
            
            # Calculate distance to wall center
            dist_to_wall = math.sqrt((px - wall_x)**2 + (py - wall_y)**2)
            
            # Check if point is in front of the opening (avoid spawning right in front)
            # This is simplified - you might want more sophisticated logic
            if dist_to_wall > 4.0:  # Minimum distance from wall
                safe_locations.append(point)
        
        # If no safe locations found, use corners
        if not safe_locations:
            safe_locations = [(-6.5, -6.5), (-6.5, 6.5), (6.5, -6.5), (6.5, 6.5)]
        
        return safe_locations
def main():
    rclpy.init()
    rclpy.spin(TrainingEnv())
    rclpy.shutdown()

if __name__ == '__main__': main()