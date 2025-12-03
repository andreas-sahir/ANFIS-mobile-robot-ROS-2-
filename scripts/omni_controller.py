#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray
import math

class OmniController(Node):
    def __init__(self):
        super().__init__('omni_controller')
        self.r = 0.05
        self.geom_factor = 0.54 # L + l
        self.r_inv = 1.0 / self.r
        
        self.create_subscription(Twist, '/cmd_vel', self.cb, 10)
        self.pub = self.create_publisher(Float64MultiArray, '/velocity_controller/commands', 10)

    def cb(self, msg):
        vx, vy, wz = msg.linear.x, msg.linear.y, msg.angular.z
        
        w_fl = self.r_inv * (vx - vy - self.geom_factor * wz)
        w_fr = self.r_inv * (vx + vy + self.geom_factor * wz)
        w_bl = self.r_inv * (vx + vy - self.geom_factor * wz)
        w_br = self.r_inv * (vx - vy + self.geom_factor * wz)

        out = Float64MultiArray()
        out.data = [w_fl, w_fr, w_bl, w_br]
        self.pub.publish(out)

def main():
    rclpy.init()
    rclpy.spin(OmniController())
    rclpy.shutdown()

if __name__ == '__main__': main()