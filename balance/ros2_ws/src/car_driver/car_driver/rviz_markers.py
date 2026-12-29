#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
from scipy.spatial.transform import Rotation
import numpy as np

from car_driver.tag_map_config import (
    get_all_tag_poses,
    load_mapping_from_file,
    update_tag_id_to_slot,
    TRACK_WIDTH,
    TRACK_HEIGHT,
    HALF_W,
    HALF_H,
)

class RvizMarkers(Node):
    def __init__(self):
        super().__init__('rviz_markers')
        self.marker_pub = self.create_publisher(MarkerArray, 'track_markers', 10)
        self.pose_sub = self.create_subscription(
            PoseStamped, 'car_pose', self.pose_callback, 10
        )
        self.car_pose = None
        self.timer = self.create_timer(0.5, self.publish_markers)
        self._publish_count = 0
        self.declare_parameter('auto_calibrate', True)
        self.declare_parameter('tag_ids_in_slot_order', '')
        self.declare_parameter('tag_id_to_slot', '')
        self.auto_calibrate = self.get_parameter('auto_calibrate').value
        self.mapping_configured = False
        if not self.auto_calibrate:
            self.mapping_configured = self._load_mapping_from_parameter()
        self.get_logger().info('rviz_markers started, publishing to /track_markers at 2Hz')

    def _load_mapping_from_parameter(self):
        value = self.get_parameter('tag_ids_in_slot_order').value
        if isinstance(value, str) and not value.strip():
            value = self.get_parameter('tag_id_to_slot').value
        try:
            mapping = update_tag_id_to_slot(value)
        except ValueError as exc:
            update_tag_id_to_slot({})
            self.get_logger().error(f'Invalid tag map parameter: {exc}')
            return False

        if mapping:
            summary = ', '.join(
                f'{tag_id}->{slot}' for tag_id, slot in sorted(mapping.items()))
            self.get_logger().info(f'Loaded tag map from launch: {summary}')
            return True

        self.get_logger().warn('No tag_ids_in_slot_order mapping configured for markers.')
        return False

    def pose_callback(self, msg):
        self.car_pose = msg

    def publish_markers(self):
        if self.auto_calibrate or not self.mapping_configured:
            load_mapping_from_file('/tmp/tag_mapping.json')
        markers = MarkerArray()
        markers.markers.extend(self._create_track_markers())
        markers.markers.extend(self._create_tag_markers())
        car_marker = self._create_car_marker()
        if car_marker:
            markers.markers.append(car_marker)
        self.marker_pub.publish(markers)

    def _create_track_markers(self):
        corners = [
            (-HALF_W, -HALF_H), (HALF_W, -HALF_H),
            (HALF_W, HALF_H), (-HALF_W, HALF_H),
        ]
        markers = []
        for i in range(4):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = 'track'
            m.id = i
            m.type = Marker.LINE_STRIP
            m.action = Marker.ADD
            m.scale.x = 0.02
            m.color.r = 0.0
            m.color.g = 1.0
            m.color.b = 0.0
            m.color.a = 1.0

            from geometry_msgs.msg import Point
            p1 = Point()
            p1.x = float(corners[i][0])
            p1.y = float(corners[i][1])
            p1.z = 0.0
            p2 = Point()
            p2.x = float(corners[(i + 1) % 4][0])
            p2.y = float(corners[(i + 1) % 4][1])
            p2.z = 0.0
            m.points = [p1, p2]
            markers.append(m)
        return markers

    def _create_tag_markers(self):
        markers = []
        tag_poses = get_all_tag_poses()
        for tag_id, T in tag_poses.items():
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = 'tags'
            m.id = tag_id
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.scale.x = 0.12
            m.scale.y = 0.12
            m.scale.z = 0.12
            m.color.r = 1.0
            m.color.g = 0.5
            m.color.b = 0.0
            m.color.a = 1.0
            m.pose.position.x = float(T[0, 3])
            m.pose.position.y = float(T[1, 3])
            m.pose.position.z = float(T[2, 3])
            quat = Rotation.from_matrix(T[:3, :3]).as_quat()
            m.pose.orientation.x = float(quat[0])
            m.pose.orientation.y = float(quat[1])
            m.pose.orientation.z = float(quat[2])
            m.pose.orientation.w = float(quat[3])
            markers.append(m)

            txt = Marker()
            txt.header.frame_id = 'map'
            txt.header.stamp = self.get_clock().now().to_msg()
            txt.ns = 'tag_labels'
            txt.id = tag_id
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.scale.z = 0.15
            txt.color.r = 1.0
            txt.color.g = 1.0
            txt.color.b = 1.0
            txt.color.a = 1.0
            txt.pose.position.x = float(T[0, 3])
            txt.pose.position.y = float(T[1, 3])
            txt.pose.position.z = 0.2
            txt.text = f'Tag {tag_id}'
            markers.append(txt)

        return markers

    def _create_car_marker(self):
        if self.car_pose is None:
            return None
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'car'
        m.id = 0
        m.type = Marker.ARROW
        m.action = Marker.ADD
        m.scale.x = 0.3
        m.scale.y = 0.08
        m.scale.z = 0.08
        m.color.r = 0.0
        m.color.g = 0.5
        m.color.b = 1.0
        m.color.a = 1.0
        m.pose = self.car_pose.pose
        return m

def main(args=None):
    rclpy.init(args=args)
    node = RvizMarkers()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
