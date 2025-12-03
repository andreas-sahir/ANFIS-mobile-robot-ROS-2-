#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped # Added PoseStamped
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
import torch
import math
from anfis_network import ANFISLayer

class ANFISLearner(Node):
    def __init__(self):
        super().__init__('anfis_learner')
        
        self.model = ANFISLayer()
        
        self.create_subscription(LaserScan, '/us_left/scan', self.cb_left, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/us_front/scan', self.cb_front, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/us_right/scan', self.cb_right, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/ground_truth/pose', self.cb_odom, 10)
        
        # NEW: Listen for goal updates from TrainingEnv
        self.create_subscription(PoseStamped, '/training_goal', self.cb_goal, 10)
        
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        self.d = [200.0, 200.0, 200.0]
        self.pose = {'x':0.0, 'y':0.0, 'theta':0.0}
        self.goal = {'x': -3.0, 'y': 4.0} # Default

        self.timer = self.create_timer(0.1, self.loop)
        self.get_logger().info("ANFIS Agent Ready")

    def cb_goal(self, msg):
        # Update goal when Environment changes it
        self.goal['x'] = msg.pose.position.x
        self.goal['y'] = msg.pose.position.y

    def cb_left(self, msg): self.d[0] = min(msg.ranges)*100 if msg.ranges else 200
    def cb_front(self, msg): self.d[1] = min(msg.ranges)*100 if msg.ranges else 200
    def cb_right(self, msg): self.d[2] = min(msg.ranges)*100 if msg.ranges else 200
    
    def cb_odom(self, msg):
        self.pose['x'] = msg.pose.pose.position.x
        self.pose['y'] = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2*(q.w*q.z + q.x*q.y); cosy = 1-2*(q.y*q.y + q.z*q.z)
        self.pose['theta'] = math.atan2(siny, cosy)

    def loop(self):
        inp = torch.tensor([self.d])
        with torch.no_grad():
            angle = self.model(inp).item()
            
        dx = self.goal['x'] - self.pose['x']
        dy = self.goal['y'] - self.pose['y']
        
        min_d = min(self.d)
        cmd = Twist()
        
        if min_d < 60: # Avoidance Mode
            rad = math.radians(angle)
            cmd.linear.x = 0.4 * math.cos(rad)
            cmd.linear.y = -0.4 * math.sin(rad)
        else: # Goal Seek Mode
            t_angle = math.atan2(dy, dx)
            rel = t_angle - self.pose['theta']
            cmd.linear.x = 0.8 * math.cos(rel)
            cmd.linear.y = 0.8 * math.sin(rel)
            cmd.angular.z = max(min(rel, 0.5), -0.5)
            
        self.cmd_pub.publish(cmd)

def main():
    rclpy.init()
    rclpy.spin(ANFISLearner())
    rclpy.shutdown()

if __name__ == '__main__': main()