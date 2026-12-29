#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from std_msgs.msg import UInt32MultiArray
from cv_bridge import CvBridge
import cv2
import numpy as np
from pyapriltags import Detector
import tf2_ros
from geometry_msgs.msg import TransformStamped
from scipy.spatial.transform import Rotation as R
from interfaces.msg import TagCorner, TagDetectionArray

from car_driver.tag_map_config import TAG_SIZE

class ApriltagDetect(Node):
    def __init__(self):
        super().__init__('apriltag_detect')
        self.declare_parameter('quad_decimate', 1.5)
        self.declare_parameter('quad_sigma', 0.0)
        self.declare_parameter('decode_sharpening', 0.25)
        self.declare_parameter('clahe_clip_limit', 2.0)
        self.declare_parameter('clahe_grid_size', 16)
        self.declare_parameter('fallback_on_miss', True)
        self.declare_parameter('motion_fallback_decimate', 2.0)

        quad_decimate = float(self.get_parameter('quad_decimate').value)
        quad_sigma = float(self.get_parameter('quad_sigma').value)
        decode_sharpening = float(
            self.get_parameter('decode_sharpening').value)
        clahe_clip_limit = float(
            self.get_parameter('clahe_clip_limit').value)
        clahe_grid_size = int(self.get_parameter('clahe_grid_size').value)
        self.fallback_on_miss = bool(
            self.get_parameter('fallback_on_miss').value)
        motion_fallback_decimate = float(
            self.get_parameter('motion_fallback_decimate').value)

        self.camera_matrix = None
        self.bridge = CvBridge()
        self.at_detector = Detector(
            families='tag36h11',
            nthreads=3,
            quad_decimate=quad_decimate,
            quad_sigma=quad_sigma,
            refine_edges=1,
            decode_sharpening=decode_sharpening,
            debug=0
        )
        self.fallback_detector = Detector(
            families='tag36h11',
            nthreads=3,
            quad_decimate=1.0,
            quad_sigma=0.0,
            refine_edges=1,
            decode_sharpening=0.25,
            debug=0
        )
        # A more strongly decimated pass is both fast and less sensitive to
        # high-frequency motion smear. It is only used when the primary pass
        # misses, before falling back to the slower original grayscale pass.
        self.motion_fallback_detector = Detector(
            families='tag36h11',
            nthreads=3,
            quad_decimate=motion_fallback_decimate,
            quad_sigma=0.0,
            refine_edges=1,
            decode_sharpening=0.25,
            debug=0
        )
        self.clahe = cv2.createCLAHE(
            clipLimit=clahe_clip_limit,
            tileGridSize=(clahe_grid_size, clahe_grid_size),
        )
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.tags_pub = self.create_publisher(UInt32MultiArray, 'tags', 1)
        self.tag_detections_pub = self.create_publisher(
            TagDetectionArray, 'tag_detections', 1)
        self.image_sub = self.create_subscription(
            Image, '/image_raw', self.image_callback, 1
        )
        self.camera_info_sub = self.create_subscription(
            CameraInfo, '/camera_info', self.camera_info_callback, 10
        )
        self.image_pub = self.create_publisher(Image, 'image_annotated', 10)
        self.get_logger().info(
            'apriltag_detect started '
            f'(CLAHE clip={clahe_clip_limit:.1f}, grid={clahe_grid_size}, '
            f'decimate={quad_decimate:.1f}, '
            f'motion_fallback={motion_fallback_decimate:.1f}, '
            f'fallback={self.fallback_on_miss}), '
            'waiting for /camera_info and /image_raw...')

    def camera_info_callback(self, msg):
        first_time = self.camera_matrix is None
        self.camera_matrix = np.array(msg.k, dtype=float).reshape(3, 3)
        if first_time:
            self.get_logger().info(f'Camera info received, fx={self.camera_matrix[0,0]:.1f}')

    def image_callback(self, msg):
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        if self.camera_matrix is None:
            self.get_logger().warn('Image received but camera_info not yet available', throttle_duration_sec=5)
            return
        try:
            self.detect_tags(cv_image, msg.header.stamp)
        except Exception as e:
            self.get_logger().error(str(e))

    def detect_tags(self, image, stamp):
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        enhanced = self.clahe.apply(gray)
        camera_params = [
            self.camera_matrix[0, 0],
            self.camera_matrix[1, 1],
            self.camera_matrix[0, 2],
            self.camera_matrix[1, 2],
        ]
        tags = self.at_detector.detect(
            enhanced,
            estimate_tag_pose=True,
            camera_params=camera_params,
            tag_size=TAG_SIZE,
        )
        fallback_source = ''
        if not tags and self.fallback_on_miss:
            tags = self.motion_fallback_detector.detect(
                enhanced,
                estimate_tag_pose=True,
                camera_params=camera_params,
                tag_size=TAG_SIZE,
            )
            if tags:
                fallback_source = 'D2'

        if not tags and self.fallback_on_miss:
            tags = self.fallback_detector.detect(
                gray,
                estimate_tag_pose=True,
                camera_params=camera_params,
                tag_size=TAG_SIZE,
            )
            if tags:
                fallback_source = 'F'

        detections_msg = TagDetectionArray()
        detections_msg.header.stamp = stamp
        detections_msg.header.frame_id = 'camera_link'

        for tag in tags:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = 'camera_link'
            t.child_frame_id = f'detected_tag{tag.tag_id}'
            tvec = tag.pose_t
            t.transform.translation.x = float(tvec.flatten()[0])
            t.transform.translation.y = float(tvec.flatten()[1])
            t.transform.translation.z = float(tvec.flatten()[2])
            rvec = R.from_matrix(tag.pose_R).as_quat()
            t.transform.rotation.x = float(rvec[0])
            t.transform.rotation.y = float(rvec[1])
            t.transform.rotation.z = float(rvec[2])
            t.transform.rotation.w = float(rvec[3])
            self.tf_broadcaster.sendTransform(t)

            detection = TagCorner()
            detection.id = int(tag.tag_id)
            detection.decision_margin = float(tag.decision_margin)
            detection.pose_error = float(tag.pose_err) if tag.pose_err is not None else -1.0
            detection.corners = [
                float(value)
                for corner in tag.corners
                for value in corner
            ]
            detections_msg.detections.append(detection)

            (ptA, ptB, ptC, ptD) = tag.corners
            ptA = (int(ptA[0]), int(ptA[1]))
            ptB = (int(ptB[0]), int(ptB[1]))
            ptC = (int(ptC[0]), int(ptC[1]))
            ptD = (int(ptD[0]), int(ptD[1]))

            cv2.line(image, ptA, ptB, (0, 255, 0), 2)
            cv2.line(image, ptB, ptC, (0, 255, 0), 2)
            cv2.line(image, ptC, ptD, (0, 255, 0), 2)
            cv2.line(image, ptD, ptA, (0, 255, 0), 2)

            cX, cY = int(tag.center[0]), int(tag.center[1])
            cv2.circle(image, (cX, cY), 5, (0, 0, 255), -1)

            tag_family = tag.tag_family.decode("utf-8") if isinstance(tag.tag_family, bytes) else tag.tag_family
            fallback_suffix = f' {fallback_source}' if fallback_source else ''
            label = (
                f"{tag_family}:{tag.tag_id} "
                f"m={tag.decision_margin:.0f}{fallback_suffix}")
            cv2.putText(image, label, (ptA[0], ptA[1] - 15),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
                        
        tags_msg = UInt32MultiArray()
        tags_msg.data = [r.tag_id for r in tags]
        self.tags_pub.publish(tags_msg)
        self.tag_detections_pub.publish(detections_msg)

        if tags:
            self.get_logger().info(
                f'Detected {len(tags)} tag(s): {[t.tag_id for t in tags]}',
                throttle_duration_sec=0.5)

        annotated_msg = self.bridge.cv2_to_imgmsg(image, "bgr8")
        annotated_msg.header.stamp = stamp
        annotated_msg.header.frame_id = 'camera_link'
        self.image_pub.publish(annotated_msg)

def main(args=None):
    rclpy.init(args=args)
    node = ApriltagDetect()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
