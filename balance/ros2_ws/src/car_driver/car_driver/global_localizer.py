#!/usr/bin/env python3

import itertools
import json

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from std_msgs.msg import UInt32MultiArray
import tf2_ros

from interfaces.msg import TagDetectionArray

from car_driver.tag_auto_calibrator import CalibrationEngine
from car_driver.tag_map_config import (
    R_CAM_TO_BASE,
    get_tag_id_to_slot,
    get_tag_pose_in_map,
    update_tag_id_to_slot,
)


class GlobalLocalizer(Node):
    def __init__(self):
        super().__init__('global_localizer')

        self.declare_parameter('auto_calibrate', True)
        self.declare_parameter('rotation_direction', 'cw')
        self.declare_parameter('min_obs_per_tag', 10)
        self.declare_parameter('camera_frame', 'camera_link')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('max_tag_residual_m', 0.45)
        self.declare_parameter('max_solution_rms_m', 0.30)
        self.declare_parameter('max_pose_innovation_m', 1.20)
        self.declare_parameter('filter_alpha_multi', 0.70)
        self.declare_parameter('filter_alpha_single', 0.45)
        self.declare_parameter('filter_beta', 0.12)
        self.declare_parameter('max_filter_dt', 0.25)
        self.declare_parameter('orientation_residual_scale_m', 0.25)
        self.declare_parameter('tag_ids_in_slot_order', '')
        self.declare_parameter('tag_id_to_slot', '')

        self.camera_frame = self.get_parameter('camera_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.map_frame = self.get_parameter('map_frame').value

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        self.state_xy = None
        self.state_yaw = None
        self.state_vxy = np.zeros(2, dtype=float)
        self.state_yaw_rate = 0.0
        self.state_time = None

        self.pose_pub = self.create_publisher(PoseStamped, 'car_pose', 10)
        self.detections_sub = self.create_subscription(
            TagDetectionArray, 'tag_detections',
            self.tag_detections_callback, 1)

        self.auto_calibrate = self.get_parameter('auto_calibrate').value
        self.tags_sub = self.create_subscription(
            UInt32MultiArray, 'tags', self.tags_callback, 1)

        if self.auto_calibrate:
            direction = self.get_parameter('rotation_direction').value
            min_obs = self.get_parameter('min_obs_per_tag').value
            self.calibration = CalibrationEngine(
                rotation_direction=direction,
                min_obs_per_tag=min_obs)
            self.calibrated = False
            update_tag_id_to_slot({})
            self.get_logger().info(
                'Auto-calibration mode. Rotate 360 degrees to detect all tags.')
        else:
            self.calibration = None
            self.calibrated = True
            self._load_mapping_from_parameter()
            self.get_logger().info(
                'global_localizer started (robust visual SE2, preset mapping)')
            self._save_current_mapping()

    def tags_callback(self, msg):
        if not self.auto_calibrate or self.calibrated or not msg.data:
            return
        self._calibration_step(msg)

    def tag_detections_callback(self, msg):
        if not self.calibrated:
            self.get_logger().info(
                'Waiting for tag auto-calibration before localization...',
                throttle_duration_sec=2.0)
            return
        if not msg.detections:
            return

        observations = self._collect_observations(msg)
        if not observations:
            self.get_logger().warn(
                'SE2 skipped: no usable mapped tag observations',
                throttle_duration_sec=1.0)
            return

        solution = self._solve_visual_se2(observations)
        if not solution['success']:
            self.get_logger().warn(
                f'SE2 skipped: {solution["reason"]}',
                throttle_duration_sec=1.0)
            return

        stamp_sec = self._stamp_to_sec(msg.header.stamp)
        xy, yaw = self._update_filter(
            solution['translation'], solution['yaw'], stamp_sec,
            solution['tag_count'])
        if xy is None:
            self.get_logger().warn(
                'SE2 skipped: rejected by temporal consistency gate',
                throttle_duration_sec=1.0)
            return

        translation = np.array([xy[0], xy[1], 0.0], dtype=float)
        quat = Rotation.from_euler('xyz', [0.0, 0.0, yaw]).as_quat()
        self._publish_tf(translation, quat, msg.header.stamp)
        self._publish_pose(translation, quat, msg.header.stamp)

        self.get_logger().info(
            f'SE2 | x={translation[0]:.3f} y={translation[1]:.3f} '
            f'yaw={np.degrees(yaw):.1f}deg tags={solution["tag_count"]} '
            f'inliers={solution["inlier_count"]} '
            f'rms={solution["rms"]:.3f}m yaw_rms='
            f'{np.degrees(solution["yaw_rms"]):.1f}deg '
            f'max={solution["max_residual"]:.3f}m')

    def _collect_observations(self, msg):
        T_base_cam = self._lookup_base_to_camera()
        if T_base_cam is None:
            return []

        observations = []
        seen_ids = set()
        for detection in msg.detections:
            tag_id = int(detection.id)
            if tag_id in seen_ids:
                continue
            seen_ids.add(tag_id)

            T_map_tag = get_tag_pose_in_map(tag_id)
            if T_map_tag is None:
                continue

            T_cam_tag = self._lookup_tag_tf(tag_id, msg.header.stamp)
            if T_cam_tag is None:
                continue

            T_base_tag = T_base_cam @ T_cam_tag
            p_base = T_base_tag[:2, 3].astype(float)
            p_map = T_map_tag[:2, 3].astype(float)
            yaw_base_tag = self._yaw_from_matrix(T_base_tag[:3, :3])
            yaw_map_tag = self._yaw_from_matrix(T_map_tag[:3, :3])
            single_yaw = self._wrap_angle(yaw_map_tag - yaw_base_tag)
            single_rot = self._rotation_2d(single_yaw)
            single_translation = p_map - single_rot @ p_base
            distance = float(np.linalg.norm(T_cam_tag[:3, 3]))
            margin = max(float(detection.decision_margin), 1.0)
            weight = margin / (distance * distance + 1e-3)
            observations.append({
                'id': tag_id,
                'base': p_base,
                'map': p_map,
                'weight': weight,
                'T_cam_tag': T_cam_tag,
                'T_map_tag': T_map_tag,
                'yaw_base_tag': yaw_base_tag,
                'yaw_map_tag': yaw_map_tag,
                'single_yaw': single_yaw,
                'single_translation': single_translation,
            })
        return observations

    def _solve_visual_se2(self, observations):
        if len(observations) == 1:
            return self._solve_single_tag(observations[0])

        candidates = []
        all_indices = tuple(range(len(observations)))
        for indices in [all_indices, *itertools.combinations(all_indices, 2)]:
            center_candidate = self._fit_center_se2(observations, indices)
            if center_candidate is not None:
                candidates.append(center_candidate)
            orientation_candidate = self._fit_orientation_se2(
                observations, indices)
            if orientation_candidate is not None:
                candidates.append(orientation_candidate)

        for index in all_indices:
            candidates.append(self._single_observation_candidate(
                observations[index]))

        best = None
        for candidate in candidates:
            evaluated = self._evaluate_candidate(observations, candidate)
            if best is None or self._is_better_candidate(evaluated, best):
                best = evaluated

        if best is None:
            return self._failure('could not fit visual SE2')

        if len(best['inliers']) >= 2:
            refit_candidates = [
                self._fit_center_se2(observations, best['inliers']),
                self._fit_orientation_se2(observations, best['inliers']),
            ]
            for refit in refit_candidates:
                if refit is None:
                    continue
                evaluated = self._evaluate_candidate(observations, refit)
                if self._is_better_candidate(evaluated, best):
                    best = evaluated

        if best['rms'] > float(self.get_parameter('max_solution_rms_m').value):
            return self._failure(
                f'RMS residual {best["rms"]:.3f}m too high')

        return {
            'success': True,
            'translation': best['translation'],
            'yaw': best['yaw'],
            'tag_count': len(observations),
            'inlier_count': len(best['inliers']),
            'rms': best['rms'],
            'max_residual': best['max_residual'],
            'yaw_rms': best['yaw_rms'],
        }

    def _fit_center_se2(self, observations, indices):
        if len(indices) < 2:
            return None

        base_pts = np.array([observations[i]['base'] for i in indices])
        map_pts = np.array([observations[i]['map'] for i in indices])
        weights = np.array([observations[i]['weight'] for i in indices])
        weights = weights / max(float(np.sum(weights)), 1e-9)

        base_mean = np.sum(base_pts * weights[:, None], axis=0)
        map_mean = np.sum(map_pts * weights[:, None], axis=0)
        base_centered = base_pts - base_mean
        map_centered = map_pts - map_mean

        s = float(np.sum(weights * (
            base_centered[:, 0] * map_centered[:, 1]
            - base_centered[:, 1] * map_centered[:, 0])))
        c = float(np.sum(weights * (
            base_centered[:, 0] * map_centered[:, 0]
            + base_centered[:, 1] * map_centered[:, 1])))

        if abs(s) < 1e-12 and abs(c) < 1e-12:
            return None

        yaw = float(np.arctan2(s, c))
        rot = np.array([
            [np.cos(yaw), -np.sin(yaw)],
            [np.sin(yaw), np.cos(yaw)],
        ])
        translation = map_mean - rot @ base_mean
        return {'translation': translation, 'yaw': yaw, 'source': 'centers'}

    def _fit_orientation_se2(self, observations, indices):
        if not indices:
            return None

        weights = np.array([observations[i]['weight'] for i in indices])
        weights = weights / max(float(np.sum(weights)), 1e-9)
        yaws = np.array([observations[i]['single_yaw'] for i in indices])
        yaw = float(np.arctan2(
            np.sum(weights * np.sin(yaws)),
            np.sum(weights * np.cos(yaws))))

        rot = self._rotation_2d(yaw)
        translations = np.array([
            observations[i]['map'] - rot @ observations[i]['base']
            for i in indices
        ])
        translation = np.sum(translations * weights[:, None], axis=0)
        return {'translation': translation, 'yaw': yaw, 'source': 'tag_pose'}

    def _single_observation_candidate(self, observation):
        return {
            'translation': observation['single_translation'],
            'yaw': observation['single_yaw'],
            'source': 'single_tag_pose',
        }

    def _evaluate_candidate(self, observations, candidate):
        rot = self._rotation_2d(candidate['yaw'])
        residuals = []
        yaw_residuals = []
        combined_residuals = []
        yaw_scale = float(
            self.get_parameter('orientation_residual_scale_m').value)
        for obs in observations:
            predicted = candidate['translation'] + rot @ obs['base']
            pos_residual = float(np.linalg.norm(predicted - obs['map']))
            yaw_residual = abs(self._wrap_angle(
                candidate['yaw'] + obs['yaw_base_tag'] - obs['yaw_map_tag']))
            residuals.append(pos_residual)
            yaw_residuals.append(yaw_residual)
            combined_residuals.append(float(np.hypot(
                pos_residual, yaw_scale * yaw_residual)))

        gate = float(self.get_parameter('max_tag_residual_m').value)
        inliers = tuple(i for i, residual in enumerate(combined_residuals)
                        if residual <= gate)
        if not inliers:
            inliers = (int(np.argmin(combined_residuals)),)

        inlier_residuals = np.array([residuals[i] for i in inliers])
        inlier_yaw_residuals = np.array([yaw_residuals[i] for i in inliers])
        inlier_combined = np.array([combined_residuals[i] for i in inliers])
        rms = float(np.sqrt(np.mean(inlier_residuals ** 2)))
        score_rms = float(np.sqrt(np.mean(inlier_combined ** 2)))
        yaw_rms = float(np.sqrt(np.mean(inlier_yaw_residuals ** 2)))
        max_residual = float(np.max(inlier_residuals))
        return {
            **candidate,
            'inliers': inliers,
            'rms': rms,
            'score_rms': score_rms,
            'yaw_rms': yaw_rms,
            'max_residual': max_residual,
        }

    def _is_better_candidate(self, candidate, current):
        if len(candidate['inliers']) != len(current['inliers']):
            return len(candidate['inliers']) > len(current['inliers'])
        return candidate['score_rms'] < current['score_rms']

    def _solve_single_tag(self, observation):
        return {
            'success': True,
            'translation': observation['single_translation'],
            'yaw': observation['single_yaw'],
            'tag_count': 1,
            'inlier_count': 1,
            'rms': 0.0,
            'max_residual': 0.0,
            'yaw_rms': 0.0,
        }

    def _update_filter(self, measurement_xy, measurement_yaw,
                       stamp_sec, tag_count):
        if self.state_xy is None or self.state_yaw is None:
            self.state_xy = measurement_xy
            self.state_yaw = measurement_yaw
            self.state_time = stamp_sec
            return self.state_xy, self.state_yaw

        dt = stamp_sec - self.state_time if self.state_time is not None else 0.0
        if dt <= 0.0:
            dt = 1.0 / 30.0
        dt = min(dt, float(self.get_parameter('max_filter_dt').value))

        predicted_xy = self.state_xy + self.state_vxy * dt
        predicted_yaw = self._wrap_angle(
            self.state_yaw + self.state_yaw_rate * dt)

        innovation_xy = measurement_xy - predicted_xy
        innovation_yaw = self._wrap_angle(measurement_yaw - predicted_yaw)
        innovation_norm = float(np.linalg.norm(innovation_xy))

        max_innovation = float(
            self.get_parameter('max_pose_innovation_m').value)
        if innovation_norm > max_innovation:
            self.get_logger().warn(
                f'SE2 rejected jump: innovation={innovation_norm:.2f}m',
                throttle_duration_sec=1.0)
            return None, None

        alpha_name = 'filter_alpha_multi' if tag_count >= 2 else 'filter_alpha_single'
        alpha = float(self.get_parameter(alpha_name).value)
        alpha = min(max(alpha, 0.0), 1.0)
        beta = float(self.get_parameter('filter_beta').value)
        beta = min(max(beta, 0.0), 1.0)

        self.state_xy = predicted_xy + alpha * innovation_xy
        self.state_yaw = self._wrap_angle(predicted_yaw + alpha * innovation_yaw)
        self.state_vxy = self.state_vxy + beta * innovation_xy / max(dt, 1e-3)
        self.state_yaw_rate = (
            self.state_yaw_rate + beta * innovation_yaw / max(dt, 1e-3))
        self.state_time = stamp_sec
        return self.state_xy, self.state_yaw

    def _lookup_base_to_camera(self):
        try:
            tf_msg = self.tf_buffer.lookup_transform(
                self.base_frame, self.camera_frame, rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=0.05))
        except (tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as exc:
            self.get_logger().warn(
                f'SE2 skipped: missing {self.base_frame}->{self.camera_frame} '
                f'TF ({exc})',
                throttle_duration_sec=1.0)
            return None

        T_base_cam = np.array(R_CAM_TO_BASE, dtype=float)
        T_base_cam[0, 3] = tf_msg.transform.translation.x
        T_base_cam[1, 3] = tf_msg.transform.translation.y
        T_base_cam[2, 3] = tf_msg.transform.translation.z
        return T_base_cam

    def _lookup_tag_tf(self, tag_id, stamp):
        times = []
        if stamp is not None:
            times.append(rclpy.time.Time.from_msg(stamp))
        times.append(rclpy.time.Time())
        for time in times:
            try:
                tf_msg = self.tf_buffer.lookup_transform(
                    self.camera_frame, f'detected_tag{tag_id}', time,
                    timeout=rclpy.duration.Duration(seconds=0.02))
                return self._tf_to_matrix(tf_msg.transform)
            except (tf2_ros.LookupException,
                    tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException):
                continue
        return None

    def _calibration_step(self, msg):
        for tag_id in msg.data:
            T = self._lookup_tag_tf(int(tag_id), None)
            if T is not None:
                self.calibration.add_observation(
                    int(tag_id),
                    self.get_clock().now().nanoseconds,
                    T)

        mapping = self.calibration.try_compute()
        if mapping is not None:
            update_tag_id_to_slot(mapping)
            self.calibrated = True
            self.get_logger().info(
                f'Auto-calibration complete! Mapping: {mapping}')
            try:
                self.calibration.save_mapping('/tmp/tag_mapping.json')
            except Exception:
                pass
        else:
            n_seen, n_total, counts = self.calibration.progress()
            obs_summary = ', '.join(
                f'tag{tid}:{c}' for tid, c in sorted(counts.items()))
            self.get_logger().info(
                f'Calibrating: {n_seen}/{n_total} tags | {obs_summary}',
                throttle_duration_sec=2.0)

    def _tf_to_matrix(self, transform):
        t = transform.translation
        r = transform.rotation
        T = np.eye(4, dtype=float)
        T[:3, :3] = Rotation.from_quat(
            [r.x, r.y, r.z, r.w]).as_matrix()
        T[:3, 3] = [t.x, t.y, t.z]
        return T

    def _rotation_2d(self, yaw):
        return np.array([
            [np.cos(yaw), -np.sin(yaw)],
            [np.sin(yaw), np.cos(yaw)],
        ], dtype=float)

    def _yaw_from_matrix(self, matrix):
        return float(Rotation.from_matrix(matrix).as_euler('xyz')[2])

    def _stamp_to_sec(self, stamp):
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9

    def _wrap_angle(self, angle):
        return float(np.arctan2(np.sin(angle), np.cos(angle)))

    def _failure(self, reason):
        return {'success': False, 'reason': reason}

    def _load_mapping_from_parameter(self):
        value = self.get_parameter('tag_ids_in_slot_order').value
        if isinstance(value, str) and not value.strip():
            value = self.get_parameter('tag_id_to_slot').value
        try:
            mapping = update_tag_id_to_slot(value)
        except ValueError as exc:
            update_tag_id_to_slot({})
            self.get_logger().error(f'Invalid tag map parameter: {exc}')
            return {}

        if mapping:
            summary = ', '.join(
                f'{tag_id}->{slot}' for tag_id, slot in sorted(mapping.items()))
            self.get_logger().info(f'Loaded tag map from launch: {summary}')
        else:
            self.get_logger().warn(
                'No tag_ids_in_slot_order mapping configured; mapped tag observations will be ignored.')
        return mapping

    def _save_current_mapping(self):
        try:
            data = {str(k): v for k, v in get_tag_id_to_slot().items()}
            with open('/tmp/tag_mapping.json', 'w') as f:
                json.dump(data, f, indent=2)
        except Exception:
            pass

    def _publish_tf(self, translation, quat, stamp):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = self.map_frame
        t.child_frame_id = self.base_frame
        t.transform.translation.x = float(translation[0])
        t.transform.translation.y = float(translation[1])
        t.transform.translation.z = float(translation[2])
        t.transform.rotation.x = float(quat[0])
        t.transform.rotation.y = float(quat[1])
        t.transform.rotation.z = float(quat[2])
        t.transform.rotation.w = float(quat[3])
        self.tf_broadcaster.sendTransform(t)

    def _publish_pose(self, translation, quat, stamp):
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.map_frame
        msg.pose.position.x = float(translation[0])
        msg.pose.position.y = float(translation[1])
        msg.pose.position.z = float(translation[2])
        msg.pose.orientation.x = float(quat[0])
        msg.pose.orientation.y = float(quat[1])
        msg.pose.orientation.z = float(quat[2])
        msg.pose.orientation.w = float(quat[3])
        self.pose_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = GlobalLocalizer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
