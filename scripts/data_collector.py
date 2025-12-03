#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
import numpy as np
import json
import os
from datetime import datetime

class DataCollector(Node):
    def __init__(self):
        super().__init__('data_collector')
        
        self.create_subscription(LaserScan, '/us_left/scan', self.cb_left, 10)
        self.create_subscription(LaserScan, '/us_front/scan', self.cb_front, 10)
        self.create_subscription(LaserScan, '/us_right/scan', self.cb_right, 10)
        self.create_subscription(Odometry, '/ground_truth/pose', self.cb_odom, 10)
        self.create_subscription(Twist, '/cmd_vel', self.cb_cmd, 10)
        
        self.distances = [200.0, 200.0, 200.0]
        self.pose = {'x':0.0, 'y':0.0, 'theta':0.0}
        self.cmd_vel = {'vx':0.0, 'vy':0.0, 'wz':0.0}
        
        self.data = []
        self.save_interval = 50  # Save every 50 samples
        self.sample_count = 0
        
        # Create data directory
        self.data_dir = os.path.expanduser('~/anfis_training_data')
        os.makedirs(self.data_dir, exist_ok=True)
        
        self.timer = self.create_timer(0.1, self.collect_data)
        self.get_logger().info("Data Collector Ready")
    
    def cb_left(self, msg): self.distances[0] = min(msg.ranges)*100 if msg.ranges else 200
    def cb_front(self, msg): self.distances[1] = min(msg.ranges)*100 if msg.ranges else 200
    def cb_right(self, msg): self.distances[2] = min(msg.ranges)*100 if msg.ranges else 200
    
    def cb_odom(self, msg):
        self.pose['x'] = msg.pose.pose.position.x
        self.pose['y'] = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2*(q.w*q.z + q.x*q.y)
        cosy = 1-2*(q.y*q.y + q.z*q.z)
        self.pose['theta'] = np.arctan2(siny, cosy)
    
    def cb_cmd(self, msg):
        self.cmd_vel['vx'] = msg.linear.x
        self.cmd_vel['vy'] = msg.linear.y
        self.cmd_vel['wz'] = msg.angular.z
    
    def collect_data(self):
        # Calculate optimal steering angle from current command
        # This is a simplification - in real training, you'd use expert demonstration
        if abs(self.cmd_vel['vx']) > 0.1 or abs(self.cmd_vel['vy']) > 0.1:
            optimal_angle = np.arctan2(self.cmd_vel['vy'], self.cmd_vel['vx'])
            optimal_angle_deg = np.degrees(optimal_angle)
            
            # Create training sample
            sample = {
                'input': self.distances.copy(),
                'output': optimal_angle_deg,
                'pose': self.pose.copy(),
                'cmd_vel': self.cmd_vel.copy(),
                'timestamp': datetime.now().isoformat()
            }
            
            self.data.append(sample)
            self.sample_count += 1
            
            if self.sample_count % self.save_interval == 0:
                self.save_data()
    
    def save_data(self):
        filename = os.path.join(self.data_dir, f'training_data_{datetime.now().strftime("%Y%m%d_%H%M%S")}.json')
        with open(filename, 'w') as f:
            json.dump(self.data[-self.save_interval:], f, indent=2)
        self.get_logger().info(f"Saved {len(self.data)} samples to {filename}")

def main():
    rclpy.init()
    rclpy.spin(DataCollector())
    rclpy.shutdown()

if __name__ == '__main__':
    main()