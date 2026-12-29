#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, UInt32MultiArray
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener
import tf2_ros
import numpy as np
import math
from scipy.spatial.transform import Rotation
from rclpy.time import Time
import rclpy.duration
import os
import serial

from car_driver.tag_map_config import (
    get_tag_pose_in_map,
    load_mapping_from_file,
    update_tag_id_to_slot,
)

class TagTaskManager(Node):
    def __init__(self):
        super().__init__('tag_task_manager')
        
        self.state = 'CALIBRATING'
        self.target_sequence = [0, 1, 2, 3, 4, 5, 6, 7]
        self.current_target_index = 0
        
        self.car_pose = None
        self.last_car_pose_time = self.get_clock().now()
        
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        self.pose_sub = self.create_subscription(PoseStamped, 'car_pose', self.pose_callback, 10)
        self.tags_sub = self.create_subscription(UInt32MultiArray, 'tags', self.tags_callback, 10)
        self.visible_tags = set()
        self.visible_tags_time = self.get_clock().now()
        
        self.timer = self.create_timer(0.05, self.control_loop)
        
        self.arrival_time = None
        self.mapping_file = '/tmp/tag_mapping.json'

        self.declare_parameter('kp_angular', 2.0)
        self.declare_parameter('kd_angular', 0.0)
        self.declare_parameter('seeking_kp_angular', 1.5)
        self.declare_parameter('seeking_kd_angular', 0.0)
        self.declare_parameter('seeking_max_linear_v', 0.5)
        self.declare_parameter('max_linear_v', 0.3)
        self.declare_parameter('min_linear_v', -0.2)
        self.declare_parameter('max_angular_v', 0.7)
        self.declare_parameter('blind_turn_speed', 0.5)
        self.declare_parameter('initial_zero_search_speed', 0.3)
        self.declare_parameter('target_z', 0.30)
        self.declare_parameter('decel_start_dist', 1.0)
        self.declare_parameter('approach_exp_alpha', 3.0)
        self.declare_parameter('safe_backup_angle_deg', 25.0)
        self.declare_parameter('backup_straight_time', 0.5)
        self.declare_parameter('visual_filter_alpha', 0.65)
        self.declare_parameter('visual_loss_decay_sec', 0.45)
        self.declare_parameter('visual_loss_reseek_sec', 1.5)
        self.declare_parameter('blind_docking_loss_delay_sec', 0.2)
        self.declare_parameter('wait_for_start_signal', True)
        self.declare_parameter('start_topic', '/vehicle_start')
        self.declare_parameter('ready_topic', '/vehicle_ready')

        self.last_ctrl_time = None
        self.last_z_error = 0.0
        self.last_x_offset = 0.0
        self.last_yaw_diff = 0.0
        
        self.target_visible_last_time = None
        self.last_sent_v_linear = 0.0
        self.last_sent_v_angular = 0.0
        self.safe_backup_mode = False
        self.safe_backup_checked = False
        self.arrival_approach_angle = None
        self.zero_search_turn_direction = 0.0
        self.zero_search_initial_yaw_error = None
        self.visual_loss_active = False
        self.visual_loss_entry_linear = 0.0
        self.visual_loss_entry_angular = 0.0
        self.wait_for_start_signal = self.get_parameter('wait_for_start_signal').value
        self.start_requested = not self.wait_for_start_signal
        self.start_ready = False
        self.start_topic = self.get_parameter('start_topic').value
        self.ready_topic = self.get_parameter('ready_topic').value

        ready_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.start_ready_pub = self.create_publisher(Bool, self.ready_topic, ready_qos)
        self.start_sub = self.create_subscription(
            Bool,
            self.start_topic,
            self.start_callback,
            10
        )

        self.declare_parameter('auto_calibrate', True)
        self.declare_parameter('tag_ids_in_slot_order', '')
        self.declare_parameter('tag_id_to_slot', '')
        self.auto_calibrate = self.get_parameter('auto_calibrate').value
        self.mapping_from_parameter = False
        self.mapping_configured = False

        if self.auto_calibrate:
            if os.path.exists(self.mapping_file):
                try:
                    os.remove(self.mapping_file)
                except OSError:
                    pass
        else:
            self.mapping_from_parameter = self._load_mapping_from_parameter()
            self.mapping_configured = self.mapping_from_parameter

        self.serial_port = None
        self.connect_serial()
        self.send_zero_velocity()
        if self.wait_for_start_signal:
            self.get_logger().info(
                f'Control node will wait for {self.start_topic}=true after initialization.'
            )

    def _load_mapping_from_parameter(self):
        value = self.get_parameter('tag_ids_in_slot_order').value
        if isinstance(value, str) and not value.strip():
            value = self.get_parameter('tag_id_to_slot').value
        if isinstance(value, str) and not value.strip():
            return False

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

        return False

    def connect_serial(self):
        port_name = '/dev/serial/by-id/usb-REPLACE_WITH_DEVICE'
        try:
            self.serial_port = serial.Serial(port_name, 115200)
            self.get_logger().info(f' Serial port {port_name} opened successfully.')
        except Exception as e:
            self.get_logger().error(f' Failed to open serial port: {e}')

    def start_callback(self, msg):
        if not msg.data:
            return
        self.release_start_gate()

    def release_start_gate(self):
        if self.start_requested:
            return
        self.start_requested = True
        self.send_zero_velocity()
        self.last_ctrl_time = None
        self.get_logger().info(f'Start signal received on {self.start_topic}.')
        if self.state == 'WAITING_START':
            self.start_navigation()

    def publish_start_ready(self, ready):
        if self.start_ready == ready:
            return
        self.start_ready = ready
        msg = Bool()
        msg.data = ready
        self.start_ready_pub.publish(msg)

    def reset_navigation_memory(self):
        self.last_yaw_diff = 0.0
        self.last_x_offset = 0.0
        self.last_z_error = 0.0
        self.target_visible_last_time = None
        self.safe_backup_mode = False
        self.safe_backup_checked = False
        self.arrival_approach_angle = None
        self.zero_search_turn_direction = 0.0
        self.zero_search_initial_yaw_error = None
        self.visual_loss_active = False
        self.visual_loss_entry_linear = 0.0
        self.visual_loss_entry_angular = 0.0

    def wait_for_manual_start(self):
        self.reset_navigation_memory()
        self.state = 'WAITING_START'
        self.send_zero_velocity()
        self.publish_start_ready(True)
        self.get_logger().info(
            f'Initialization ready. Waiting for {self.start_topic}=true.'
        )

    def start_navigation(self):
        self.reset_navigation_memory()
        self.publish_start_ready(False)
        self.send_zero_velocity()
        self.last_ctrl_time = None

        initial_target_id = self.target_sequence[0]
        if self.current_target_index == 0 and not self.is_tag_visible(initial_target_id):
            self.enter_initial_zero_search(initial_target_id)
        else:
            self.state = 'SEEKING_TARGET'
            self.get_logger().info('Starting sequential navigation.')

    def send_velocity(self, linear_x, angular_z):
        self.last_sent_v_linear = linear_x
        self.last_sent_v_angular = angular_z
        
        if self.serial_port is None:
            return
            
        serial_linear_x = linear_x
        serial_angular_z = angular_z
        if abs(serial_angular_z) < 0.05:
            serial_angular_z = 0.0
            
        x_val = int(serial_linear_x * 1000)
        z_val = int(serial_angular_z * 1000)
        
        data = bytearray(11)
        data[0] = 0x7b
        data[3] = (x_val >> 8) & 0xff
        data[4] = x_val & 0xff
        data[5] = 0
        data[6] = 0
        data[7] = (z_val >> 8) & 0xff
        data[8] = z_val & 0xff
        
        check_sum = 0
        for k in range(9):
            check_sum = check_sum ^ data[k]
            
        data[9] = check_sum
        data[10] = 0x7d
        
        try:
            self.serial_port.write(data)
        except Exception as e:
            self.get_logger().error(f'Serial write error: {e}')

    def send_zero_velocity(self):
        self.send_velocity(0.0, 0.0)

    def pose_callback(self, msg):
        self.car_pose = msg
        self.last_car_pose_time = self.get_clock().now()

    def tags_callback(self, msg):
        self.visible_tags = set(msg.data)
        self.visible_tags_time = self.get_clock().now()

    def control_loop(self):
        now = self.get_clock().now()
        if self.last_ctrl_time is None:
            self.last_ctrl_time = now
            return
            
        dt_ctrl = (now - self.last_ctrl_time).nanoseconds / 1e9
        if dt_ctrl <= 0:
            dt_ctrl = 1e-6
        self.last_ctrl_time = now

        if self.current_target_index >= len(self.target_sequence):
            if self.state != 'DONE':
                self.get_logger().info(' All 8 targets reached. Competition finished!')
                self.state = 'DONE'
                self.publish_start_ready(False)
                self.send_zero_velocity()
            return

        target_id = self.target_sequence[self.current_target_index]



        if self.state == 'CALIBRATING':
            is_mapped = False
            if not self.auto_calibrate:
                if not self.mapping_from_parameter:
                    self.mapping_configured = load_mapping_from_file(
                        self.mapping_file)
                is_mapped = self.mapping_configured
            else:
                is_mapped = load_mapping_from_file(self.mapping_file)
                
            if is_mapped and self.car_pose is not None:
                self.get_logger().info('Calibration mapped successfully. Control is initialized.')
                if self.wait_for_start_signal and not self.start_requested:
                    self.wait_for_manual_start()
                else:
                    self.start_navigation()
            elif is_mapped:
                self.get_logger().info('Waiting for car_pose from localizer...', throttle_duration_sec=2.0)
                self.send_zero_velocity()
            elif not self.auto_calibrate:
                self.get_logger().warn(
                    f'Waiting for tag mapping from localization ({self.mapping_file})...',
                    throttle_duration_sec=2.0)
                self.send_zero_velocity()
            else:
                self.get_logger().info('Calibrating... rotating 360 degrees to find all tags.', throttle_duration_sec=2.0)
                calib_v = self.get_parameter('blind_turn_speed').value
                self.send_velocity(0.0, calib_v)

        elif self.state == 'WAITING_START':
            self.publish_start_ready(True)
            self.send_zero_velocity()
            self.get_logger().info(
                f'Ready. Waiting for {self.start_topic}=true...',
                throttle_duration_sec=2.0
            )
            if self.start_requested:
                self.start_navigation()
                
        elif self.state == 'SEEKING_TARGET':
            self.do_seeking_target(target_id, dt_ctrl)

        elif self.state == 'SEARCHING_ZERO':
            self.do_initial_zero_search(target_id)
            
        elif self.state == 'VISUAL_APPROACH':
            self.do_visual_approach(target_id, dt_ctrl)

        elif self.state == 'ARRIVED_CONFIRM':
            self.send_zero_velocity()
            if (now - self.arrival_time).nanoseconds > 0.5e9:
                if self.current_target_index + 1 >= len(self.target_sequence):
                    self.get_logger().info(
                        f' Target {target_id} confirmed. Final target reached; no backup needed.'
                    )
                    self.current_target_index = len(self.target_sequence)
                    self.state = 'DONE'
                    self.publish_start_ready(False)
                    self.send_zero_velocity()
                    return
                self.get_logger().info(f' Target {target_id} confirmed. Backing up to clear wall.')
                self.state = 'BACKING_UP'
                self.backup_start_time = now

        elif self.state == 'BACKING_UP':
            backup_dur = (now - self.backup_start_time).nanoseconds / 1e9
            if backup_dur < 2.5: 
                v_rev = self.get_parameter('min_linear_v').value
                v_turn = 0.0
                backup_straight_time = self.get_parameter('backup_straight_time').value
                if backup_dur < backup_straight_time:
                    self.get_logger().info(' Backing straight before turn.', throttle_duration_sec=0.5)
                else:
                    if not self.safe_backup_checked:
                        self.update_safe_backup_mode(target_id)

                if backup_dur >= backup_straight_time and not self.safe_backup_mode:
                    next_idx = self.current_target_index + 1
                    if next_idx < len(self.target_sequence) and self.car_pose is not None:
                        next_target_id = self.target_sequence[next_idx]
                        T_next = get_tag_pose_in_map(next_target_id)
                        if T_next is not None:
                            nx = T_next[0, 3]
                            ny = T_next[1, 3]
                            car_x = self.car_pose.pose.position.x
                            car_y = self.car_pose.pose.position.y
                            quat = self.car_pose.pose.orientation
                            rot = Rotation.from_quat([quat.x, quat.y, quat.z, quat.w])
                            car_yaw = rot.as_euler('xyz')[2]
                            angle_to_next = math.atan2(ny - car_y, nx - car_x)
                            yaw_diff = math.atan2(math.sin(angle_to_next - car_yaw), math.cos(angle_to_next - car_yaw))
                            max_angular_v = self.get_parameter('max_angular_v').value
                            v_turn = np.clip(self.get_parameter('seeking_kp_angular').value * yaw_diff, -max_angular_v, max_angular_v)
                elif backup_dur >= backup_straight_time:
                    self.get_logger().info(' Safe backup mode: backing straight without turn.', throttle_duration_sec=0.5)
                self.send_velocity(v_rev, v_turn)
            else:
                self.send_zero_velocity()
                self.get_logger().info(' Backup complete. Moving to next target.')
                self.current_target_index += 1
                self.last_yaw_diff = 0.0
                self.last_x_offset = 0.0
                self.last_z_error = 0.0
                self.target_visible_last_time = None
                self.visual_loss_active = False
                self.visual_loss_entry_linear = 0.0
                self.visual_loss_entry_angular = 0.0
                self.safe_backup_mode = False
                self.safe_backup_checked = False
                self.arrival_approach_angle = None
                self.state = 'SEEKING_TARGET'

    def get_car_yaw(self):
        if self.car_pose is None:
            return None
        quat = self.car_pose.pose.orientation
        rot = Rotation.from_quat([quat.x, quat.y, quat.z, quat.w])
        return rot.as_euler('xyz')[2]

    def get_yaw_error_to_target(self, target_id):
        """Return the shortest signed heading error to a mapped tag."""
        T_map_tag = get_tag_pose_in_map(target_id)
        car_yaw = self.get_car_yaw()
        if T_map_tag is None or car_yaw is None or self.car_pose is None:
            return None

        target_x = T_map_tag[0, 3]
        target_y = T_map_tag[1, 3]
        car_x = self.car_pose.pose.position.x
        car_y = self.car_pose.pose.position.y
        angle_to_target = math.atan2(target_y - car_y, target_x - car_x)
        return math.atan2(
            math.sin(angle_to_target - car_yaw),
            math.cos(angle_to_target - car_yaw)
        )

    def enter_initial_zero_search(self, target_id):
        """Choose the shorter turn direction once, then search in place."""
        yaw_error = self.get_yaw_error_to_target(target_id)
        self.zero_search_initial_yaw_error = yaw_error

        if yaw_error is None:
            # Initialization normally already has a map pose. Keep a deterministic
            # fallback so loss of a single pose message cannot start linear motion.
            self.zero_search_turn_direction = 1.0
            direction_text = 'counter-clockwise (pose unavailable fallback)'
            angle_text = 'unknown'
        else:
            self.zero_search_turn_direction = 1.0 if yaw_error >= 0.0 else -1.0
            direction_text = (
                'counter-clockwise'
                if self.zero_search_turn_direction > 0.0
                else 'clockwise'
            )
            angle_text = f'{math.degrees(yaw_error):.1f}deg'

        self.state = 'SEARCHING_ZERO'
        self.get_logger().info(
            f'Tag {target_id} is not initially visible. Entering zero search: '
            f'yaw_error={angle_text}, shortest_turn={direction_text}.'
        )

    def do_initial_zero_search(self, target_id):
        """Rotate in place until tag 0 is visible, then resume visual logic."""
        if target_id != 0:
            self.send_zero_velocity()
            self.state = 'SEEKING_TARGET'
            return

        if self.is_tag_visible(target_id):
            # Stop immediately at first sight to avoid rotating the tag out of frame
            # while its TF arrives.
            self.send_zero_velocity()
            try:
                tf_msg = self.tf_buffer.lookup_transform(
                    'camera_link', f'detected_tag{target_id}', rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=0.02)
                )
                t = tf_msg.transform.translation
                self.last_x_offset = t.x
                self.last_z_error = (
                    t.z - self.get_parameter('target_z').value
                )
                self.target_visible_last_time = self.get_clock().now()
                self.last_yaw_diff = 0.0
                self.state = 'VISUAL_APPROACH'
                self.get_logger().info(
                    f'Tag {target_id} found. Zero search complete; '
                    'switching to visual approach.'
                )
            except (
                tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException,
            ):
                self.get_logger().info(
                    f'Tag {target_id} is visible; waiting for its TF...',
                    throttle_duration_sec=0.5
                )
            return

        if self.zero_search_turn_direction == 0.0:
            self.enter_initial_zero_search(target_id)

        search_speed = abs(
            float(self.get_parameter('initial_zero_search_speed').value)
        )
        if not math.isfinite(search_speed):
            self.get_logger().error(
                'initial_zero_search_speed must be a finite number; stopping.')
            self.send_zero_velocity()
            return
        angular_z = self.zero_search_turn_direction * search_speed
        self.send_velocity(0.0, angular_z)

        direction_text = 'CCW' if angular_z >= 0.0 else 'CW'
        initial_error = self.zero_search_initial_yaw_error
        angle_text = (
            'unknown' if initial_error is None
            else f'{math.degrees(initial_error):.1f}deg'
        )
        self.get_logger().info(
            f'[ZERO SEARCH] Tag 0 not visible | InitialYawDiff: '
            f'{angle_text} | Turn: {direction_text} | W: {angular_z:.2f}',
            throttle_duration_sec=0.5
        )

    def get_wall_incidence_angle(self, target_id):
        T_map_tag = get_tag_pose_in_map(target_id)
        car_yaw = self.get_car_yaw()
        if T_map_tag is None or car_yaw is None:
            return None

        tag_x = T_map_tag[0, 3]
        tag_y = T_map_tag[1, 3]
        if abs(tag_x) > abs(tag_y):
            wall_tangent = np.array([0.0, 1.0])
        else:
            wall_tangent = np.array([1.0, 0.0])

        heading = np.array([math.cos(car_yaw), math.sin(car_yaw)])
        cos_angle = abs(float(np.dot(heading, wall_tangent)))
        cos_angle = np.clip(cos_angle, -1.0, 1.0)
        return math.acos(cos_angle)

    def update_safe_backup_mode(self, target_id):
        angle = self.get_wall_incidence_angle(target_id)
        if angle is None:
            self.safe_backup_mode = True
            self.get_logger().warn('Safe backup mode enabled. wall_incidence=unknown', throttle_duration_sec=0.5)
            return

        angle_threshold = math.radians(self.get_parameter('safe_backup_angle_deg').value)
        self.safe_backup_mode = angle < angle_threshold
        self.safe_backup_checked = True
        self.arrival_approach_angle = angle

        if self.safe_backup_mode:
            self.get_logger().warn(
                f'Safe backup mode enabled. wall_incidence={math.degrees(angle):.1f}deg'
            )
        else:
            self.get_logger().info(
                f'Safe backup mode disabled. wall_incidence={math.degrees(angle):.1f}deg',
                throttle_duration_sec=0.5
            )

    def enter_arrived_confirm(self, now):
        self.safe_backup_mode = False
        self.safe_backup_checked = False
        self.arrival_approach_angle = None
        self.visual_loss_active = False
        self.state = 'ARRIVED_CONFIRM'
        self.arrival_time = now
        self.send_zero_velocity()

    def is_tag_visible(self, tag_id):
        age = (self.get_clock().now() - self.visible_tags_time).nanoseconds / 1e9
        return tag_id in self.visible_tags and age < 0.5

    def do_seeking_target(self, target_id, dt_ctrl):
        if self.is_tag_visible(target_id):
            try:
                tf_msg = self.tf_buffer.lookup_transform('camera_link', f'detected_tag{target_id}', rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=0.02))
                t = tf_msg.transform.translation
                self.get_logger().info(f' Target {target_id} on screen! Skipping to visual approach.')
                self.last_x_offset = t.x
                self.last_z_error = t.z - self.get_parameter('target_z').value
                self.target_visible_last_time = self.get_clock().now()
                self.state = 'VISUAL_APPROACH'
                return
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
                pass


        T_map_tag = get_tag_pose_in_map(target_id)
        yaw_diff = self.get_yaw_error_to_target(target_id)
        if T_map_tag is None or self.car_pose is None or yaw_diff is None:
            self.send_zero_velocity()
            return
            
        target_x = T_map_tag[0, 3]
        target_y = T_map_tag[1, 3]
        
        car_x = self.car_pose.pose.position.x
        car_y = self.car_pose.pose.position.y
        dist_to_target = math.hypot(target_x - car_x, target_y - car_y)
        
        max_angular_v = self.get_parameter('max_angular_v').value
        blind_turn_speed = self.get_parameter('blind_turn_speed').value
        seeking_kp_angular = self.get_parameter('seeking_kp_angular').value
        seeking_kd_angular = self.get_parameter('seeking_kd_angular').value
        seeking_max_linear_v = self.get_parameter('seeking_max_linear_v').value
        
        stale_dt = (self.get_clock().now() - self.last_car_pose_time).nanoseconds / 1e9
        if stale_dt > 1.0:
            if not hasattr(self, '_blind_turn_dir') or self._blind_turn_dir == 0:
                self._blind_turn_dir = np.sign(yaw_diff) if yaw_diff != 0 else 1.0
            turn_speed = self._blind_turn_dir * blind_turn_speed
            self.send_velocity(0.0, turn_speed)
            self.get_logger().info(f'[SEEK] BLIND TURN! Stale: {stale_dt:.1f}s | W: {turn_speed:.2f}', throttle_duration_sec=0.5)
        else:
            self._blind_turn_dir = 0
            d_yaw = (yaw_diff - self.last_yaw_diff) / dt_ctrl
            turn_speed = np.clip(seeking_kp_angular * yaw_diff + seeking_kd_angular * d_yaw, -max_angular_v, max_angular_v)
            self.last_yaw_diff = yaw_diff
            
            v_linear = 0.0
            if abs(yaw_diff) < 1.2:
                align_factor = max(0.0, 1.0 - abs(yaw_diff) / 1.2)
                v_linear = np.clip((dist_to_target - 0.3), 0.0, seeking_max_linear_v) * align_factor
                
            self.send_velocity(v_linear, turn_speed)
            self.get_logger().info(f'[SEEK] Tgt: {target_id} | YawDiff: {yaw_diff:.2f}rad | Dist: {dist_to_target:.2f}m | V: {v_linear:.2f}, W: {turn_speed:.2f}', throttle_duration_sec=0.2)

    def do_visual_approach(self, target_id, dt_ctrl):
        now = self.get_clock().now()
        tag_currently_visible = self.is_tag_visible(target_id)
        tf_msg = None
        try:
            tf_msg = self.tf_buffer.lookup_transform('camera_link', f'detected_tag{target_id}', rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.02))
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            pass

        previous_visible_time = self.target_visible_last_time
        if tf_msg is not None and tag_currently_visible:
            self.target_visible_last_time = now
            self.visual_loss_active = False
        else:
            tf_msg = None
            if self.target_visible_last_time is not None:
                lost_dur = (now - self.target_visible_last_time).nanoseconds / 1e9
                target_z = self.get_parameter('target_z').value
                last_z_dist = self.last_z_error + target_z

                if not self.visual_loss_active:
                    self.visual_loss_active = True
                    self.visual_loss_entry_linear = self.last_sent_v_linear
                    self.visual_loss_entry_angular = self.last_sent_v_angular

                loss_delay = max(0.0, float(
                    self.get_parameter(
                        'blind_docking_loss_delay_sec').value))

                # A single blurred frame must not immediately trigger blind
                # docking or an arrival transition. Coast smoothly first.
                if lost_dur < loss_delay:
                    self.send_visual_loss_velocity(lost_dur)
                    self.get_logger().info(
                        f'[VISUAL COAST] Target {target_id} temporarily lost '
                        f'for {lost_dur:.2f}s',
                        throttle_duration_sec=0.2)
                    return

                if last_z_dist < 0.65 and abs(self.last_x_offset) < 0.6:
                    decay_sec = max(0.05, float(
                        self.get_parameter('visual_loss_decay_sec').value))
                    coast_travel = max(
                        0.0, self.visual_loss_entry_linear) * decay_sec * (
                            1.0 - math.exp(-loss_delay / decay_sec))
                    remaining_z_error = self.last_z_error - coast_travel

                    if remaining_z_error <= 0.03:
                        self.enter_arrived_confirm(now)
                        return
                    else:
                        blind_push_speed = 0.15
                        lateral_correct = np.clip(-0.5 * self.last_x_offset, -0.2, 0.2)
                        required_time = remaining_z_error / blind_push_speed
                        blind_elapsed = lost_dur - loss_delay

                        if blind_elapsed < required_time:
                            self.send_velocity(blind_push_speed, lateral_correct)
                            self.get_logger().info(
                                f'[BLIND DOCKING] Pushing: '
                                f'{required_time:.2f}s needed, '
                                f'{blind_elapsed:.2f}s elapsed | '
                                f'W_corr: {lateral_correct:.2f}',
                                throttle_duration_sec=0.2)
                            return
                        else:
                            self.get_logger().info(
                                '[BLIND DOCKING SUCCESS] Time is up, '
                                'assumed arrived!')
                            self.enter_arrived_confirm(now)
                            return

                reseek_sec = max(loss_delay, float(
                    self.get_parameter('visual_loss_reseek_sec').value))
                if lost_dur < reseek_sec:
                    self.send_visual_loss_velocity(lost_dur)
                    self.get_logger().info(
                        f'[VISUAL COAST] Target {target_id} lost for '
                        f'{lost_dur:.2f}s; decelerating without state change.',
                        throttle_duration_sec=0.2)
                    return

            reseek_sec = float(
                self.get_parameter('visual_loss_reseek_sec').value)
            self.get_logger().warn(
                f'Lost sight of target {target_id} for >{reseek_sec:.1f}s! '
                'Re-seeking.',
                throttle_duration_sec=1.0)
            self.send_zero_velocity()
            self.state = 'SEEKING_TARGET'
            self.last_yaw_diff = 0.0
            self.visual_loss_active = False
            return

        t = tf_msg.transform.translation
        target_z = self.get_parameter('target_z').value
        raw_z_error = t.z - target_z
        raw_x_offset = t.x

        filter_alpha = float(
            self.get_parameter('visual_filter_alpha').value)
        filter_alpha = float(np.clip(filter_alpha, 0.0, 1.0))
        if previous_visible_time is None:
            measurement_dt = dt_ctrl
            x_offset = raw_x_offset
            z_err = raw_z_error
        else:
            measurement_dt = max(
                (now - previous_visible_time).nanoseconds / 1e9,
                dt_ctrl,
                1e-3)
            x_offset = (
                filter_alpha * raw_x_offset
                + (1.0 - filter_alpha) * self.last_x_offset)
            z_err = (
                filter_alpha * raw_z_error
                + (1.0 - filter_alpha) * self.last_z_error)

        z_dist = z_err + target_z
        kp_angular = self.get_parameter('kp_angular').value
        kd_angular = self.get_parameter('kd_angular').value
        
        max_linear_v = self.get_parameter('max_linear_v').value
        max_angular_v = self.get_parameter('max_angular_v').value
        approach_exp_alpha = self.get_parameter('approach_exp_alpha').value
        
        if z_dist <= target_z + 0.05 and abs(x_offset) < 0.10:
            self.last_x_offset = x_offset
            self.last_z_error = z_dist - target_z
            self.enter_arrived_confirm(now)
            return


        d_x = (x_offset - self.last_x_offset) / measurement_dt

        decel_start_dist = self.get_parameter('decel_start_dist').value
        if z_dist > decel_start_dist:
            v_linear_raw = max_linear_v
        elif z_dist > target_z:
            denom = max(decel_start_dist - target_z, 1e-6)
            progress = np.clip((z_dist - target_z) / denom, 0.0, 1.0)
            if approach_exp_alpha > 1e-6:
                speed_factor = (math.exp(approach_exp_alpha * progress) - 1.0) / (math.exp(approach_exp_alpha) - 1.0)
            else:
                speed_factor = progress
            v_linear_raw = np.clip(max_linear_v * speed_factor, 0.0, max_linear_v)
        else:
            v_linear_raw = 0.0
        v_angular = np.clip(-kp_angular * x_offset - kd_angular * d_x, -max_angular_v, max_angular_v)

        v_linear = v_linear_raw
        
        self.send_velocity(v_linear, v_angular)
        
        self.last_x_offset = x_offset
        self.last_z_error = z_err
        
        self.get_logger().info(f'[VISUAL] Tgt: {target_id} | Z_Err: {z_err:.2f}m | X_Off: {x_offset:.2f}m | V: {v_linear:.2f}, W: {v_angular:.2f}', throttle_duration_sec=0.2)

    def send_visual_loss_velocity(self, lost_duration):
        """Smoothly reduce the command while bridging a short visual dropout."""
        decay_sec = max(0.05, float(
            self.get_parameter('visual_loss_decay_sec').value))
        scale = math.exp(-max(0.0, lost_duration) / decay_sec)
        linear = self.visual_loss_entry_linear * scale
        angular = self.visual_loss_entry_angular * scale

        if abs(linear) < 0.02:
            linear = 0.0
        if abs(angular) < 0.03:
            angular = 0.0
        self.send_velocity(linear, angular)

def main(args=None):
    rclpy.init(args=args)
    node = TagTaskManager()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
