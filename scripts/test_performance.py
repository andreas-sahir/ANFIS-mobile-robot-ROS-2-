#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import numpy as np
import json
import matplotlib.pyplot as plt

class PerformanceTester(Node):
    def __init__(self):
        super().__init__('performance_tester')
        
        # Metrics storage
        self.episode_data = {
            'success': [],
            'time_to_goal': [],
            'path_length': [],
            'collisions': [],
            'door_orientation': []
        }
        
        self.timer = self.create_timer(60.0, self.log_performance)  # Log every minute
        
    def log_performance(self):
        if self.episode_data['success']:
            success_rate = np.mean(self.episode_data['success']) * 100
            avg_time = np.mean(self.episode_data['time_to_goal'])
            avg_path = np.mean(self.episode_data['path_length'])
            
            self.get_logger().info(f"Performance Metrics:")
            self.get_logger().info(f"  Success Rate: {success_rate:.1f}%")
            self.get_logger().info(f"  Avg Time to Goal: {avg_time:.1f}s")
            self.get_logger().info(f"  Avg Path Length: {avg_path:.1f}m")
            
            # Save to file
            with open('performance_log.json', 'w') as f:
                json.dump(self.episode_data, f, indent=2)

def main():
    rclpy.init()
    rclpy.spin(PerformanceTester())
    rclpy.shutdown()

if __name__ == '__main__':
    main()