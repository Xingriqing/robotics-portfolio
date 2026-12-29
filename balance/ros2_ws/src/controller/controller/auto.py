#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import UInt32MultiArray
from interfaces.msg import Vel
import tf2_ros
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from scipy.spatial.transform import Rotation as R
import numpy as np
import time

class auto(Node):
    def __init__(self):
        super().__init__('auto')
        self.get_logger().info("hello world")
        self.vel_pub = self.create_publisher(Vel,'vel_to_car',10)
        self.tags_sub = self.create_subscription(UInt32MultiArray,'tags',self.tags_callback,10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # self.timer = self.create_timer(1.0, self.lookup_transform)
        self.target_index = 0
        self.targets = [0,1,2,3,4,5,6,7]
        self.searching = True
        self.flag_done = False
        self.Direction_Speed = 1.0  # 1表示前进， -1表示后退
    
    def tags_callback(self,msg:UInt32MultiArray):
        vel = Vel()
        # 按空格保存图片msg
        
        self.get_logger().info(f'target index:{self.target_index} target:{self.targets[self.target_index]}')
        if self.targets[self.target_index] in msg.data:
            try:
                trans = self.tf_buffer.lookup_transform(
                    'base_link', f'tag{self.targets[self.target_index]}', rclpy.time.Time())
                matrix = R.from_quat([
                    trans.transform.rotation.x,
                    trans.transform.rotation.y,
                    trans.transform.rotation.z,
                    trans.transform.rotation.w
                    ]).as_matrix()
                # self.get_logger().info(f'{matrix}')
                z,x = matrix[:,1][2],matrix[:,1][0]
                yaw = np.arctan2(z,x)/np.pi*180
                self.get_logger().info(str(yaw))
                self.get_logger().info(f'{trans.transform.translation}')
                # self.searching = False

                if self.Direction_Speed == 1.0:
                    vel.x = min(0.2,trans.transform.translation.z*0.2) * self.Direction_Speed
                    # vel.x = 0.15 * self.Direction_Spee
                    if trans.transform.translation.x >= 0.1:
                        vel.z = -0.15
                    elif trans.transform.translation.x <= -0.1:
                        vel.z = 0.15
                    else:
                        vel.z = 0.0
                else:
                    vel.x = 0.2 * self.Direction_Speed
                    if trans.transform.translation.x > 0:
                        vel.z = -0.1
                    else:
                        vel.z = 0.1
                self.get_logger().info(f'z:{trans.transform.translation.z}')
                if trans.transform.translation.z < 0.2 and self.flag_done==False:
                    #停止1s，然后后退
                    vel.x = 0.0
                    vel.z = 0.0
                    self.flag_done=True
                    self.Direction_Speed = -1.0

                if trans.transform.translation.z > 0.8 and self.flag_done==True:
                    self.target_index=(self.target_index + 1)%len(self.targets)
                    self.searching = True
                    self.flag_done=False
                    self.Direction_Speed = 1.0

            except Exception as e:
                self.get_logger().info(str(e))
        else:
            self.get_logger().info(f'searching for tag {self.targets[self.target_index]}')
            if self.searching:
                vel.x = 0.0
                vel.z = 0.55
        self.get_logger().info(f'publishing vel: x:{vel.x} z:{vel.z}')
        self.vel_pub.publish(vel)
        if vel.x == 0.0 and vel.z == 0.0 and self.flag_done==True:
            #停止4s
            self.get_logger().info('到达目标，停止4s')
            time.sleep(4)
            # 退后3s
            self.get_logger().info('开始后退3s')
            vel_back = Vel()
            vel_back.x = -0.2
            vel_back.z = 0.0
            self.vel_pub.publish(vel_back)
            time.sleep(3)

        # try:  
        #     trans = self.tf_buffer.lookup_transform(
        #         'tag5', 'tag6', rclpy.time.Time())
        #     self.get_logger().info(f"Translation: {trans.transform.translation}")
        #     self.get_logger().info(f"Rotation: {self.quaternion_to_euler_zyx(trans.transform.rotation)}")
        # except Exception as e:
        #     self.get_logger().info(str(e))
        #     pass

    def lookup_transform(self):
        try:
            trans = self.tf_buffer.lookup_transform(
                'tag6', 'base_link', rclpy.time.Time())
            self.get_logger().info(f"Translation: {trans.transform.translation}")
            self.get_logger().info(f"Rotation: {trans.transform.rotation}")
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            self.get_logger().warn("Could not find transform between /base_link and /test_link")

def main(args=None):
   rclpy.init(args=args)
   node = auto()
   rclpy.spin(node)
   node.destroy_node()
   rclpy.shutdown()
if __name__ == '__main__':
   main()
