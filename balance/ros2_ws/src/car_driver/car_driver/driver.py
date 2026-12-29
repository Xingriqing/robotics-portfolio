#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from interfaces.msg import Vel
import serial

class Driver(Node):
   def __init__(self):
      super().__init__('driver')
      self.serial = serial.Serial('/dev/serial/by-id/usb-REPLACE_WITH_DEVICE', 115200)
      self.vel_subscriber = self.create_subscription(Vel,'vel_to_car',self.vel_callback,10)
      self.timer = self.create_timer(0.1, self.send_vel)
      self.x = 0
      self.z = 0
   
   def send_vel(self):
      data = bytearray([0 for i in range(11)])
      data[0] = 0x7b
      data[3] = (self.x >> 8)&0xff
      data[4] = self.x&0xff
      data[5] = (0 >> 8)&0xff
      data[6] = 0&0xff
      data[7] = (self.z >> 8)&0xff
      data[8] = self.z&0xff
      data[9] = self.Check_Sum(9,1,data)
      data[10] = 0x7d
      self.serial.write(data)

   def Check_Sum(self,Count_Number,mode,Data):
      check_sum=0
      if mode==0:
         for k in range(Count_Number):
            check_sum=check_sum^Data[k]
      if mode==1:
         for k in range(Count_Number):
            check_sum=check_sum^Data[k]
      return check_sum

   def vel_callback(self,msg):
      self.x = int(msg.x*1000)
      self.z = int(msg.z*1000)
      

def main(args=None):
   rclpy.init(args=args)
   node = Driver()
   rclpy.spin(node)
   node.destroy_node()
   rclpy.shutdown()
if __name__ == '__main__':
   main()