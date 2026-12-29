#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Joy
from interfaces.msg import Vel

class Joy_Ctrl(Node):
   def __init__(self):
      super().__init__('joy_ctrl')
      self.joy_sub = self.create_subscription(Joy,'joy',self.joy_callback,10)
      self.vel_pub = self.create_publisher(Vel,'vel_to_car',10)

   def joy_callback(self,msg):
      vel = Vel()
      vel.x = msg.axes[1] * 5 / 10
      vel.y = 0.0
      vel.z = msg.axes[0] * -0.8
      self.vel_pub.publish(vel)

def main(args=None):
   rclpy.init(args=args)
   node = Joy_Ctrl()
   rclpy.spin(node)
   node.destroy_node()
   rclpy.shutdown()
if __name__ == '__main__':
   main()