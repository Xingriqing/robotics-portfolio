#!/usr/bin/env python3

import math
import json
from collections import defaultdict

import numpy as np
from scipy.spatial.transform import Rotation

from car_driver.tag_map_config import (
    TAG_SLOTS, R_CAM_TO_BASE, CAMERA_TRANSFORM,
    TRACK_WIDTH, TRACK_HEIGHT,
)

class CalibrationEngine:
    

    def __init__(self, rotation_direction='cw',
                 min_obs_per_tag=10,
                 covis_window_ns=300_000_000):
        self.direction = rotation_direction
        self.min_obs = min_obs_per_tag
        self.covis_window_ns = covis_window_ns
        self.observations: list[tuple[int, int, np.ndarray]] = []
        self._mapping: dict[int, int] | None = None
        self._n_slots = len(TAG_SLOTS)

    

    @property
    def is_ready(self) -> bool:
        return self._mapping is not None

    @property
    def mapping(self) -> dict[int, int] | None:
        return self._mapping

    def add_observation(self, tag_id: int, timestamp_ns: int,
                        T_cam_tag: np.ndarray):
        
        if self.is_ready:
            return
        self.observations.append((tag_id, timestamp_ns, T_cam_tag))

    def progress(self) -> tuple[int, int, dict[int, int]]:
        
        counts: dict[int, int] = defaultdict(int)
        for tid, _, _ in self.observations:
            counts[tid] += 1
        return len(counts), self._n_slots, dict(counts)

    def try_compute(self) -> dict[int, int] | None:
        
        if self.is_ready:
            return self._mapping

        n_unique, n_slots, counts = self.progress()
        if n_unique < n_slots:
            return None
        if any(c < self.min_obs for c in counts.values()):
            return None

        mapping = self._compute_mapping()
        if mapping:
            self._mapping = mapping
        return mapping

    

    def _compute_mapping(self) -> dict[int, int] | None:
        tag_data: dict[int, list] = defaultdict(list)
        for tag_id, ts, T in self.observations:
            tag_data[tag_id].append((ts, T))

        detected_ids = sorted(tag_data.keys())
        n_detected = len(detected_ids)

        
        tag_center_ts = {}
        T_base_cam = R_CAM_TO_BASE @ CAMERA_TRANSFORM
        for tid, obs_list in tag_data.items():
            ts_list = np.array([o[0] for o in obs_list], dtype=float)
            y_list = np.array([(T_base_cam @ o[1])[1, 3] for o in obs_list], dtype=float)
            if len(ts_list) >= 2 and np.ptp(y_list) > 1e-3:
                t0 = ts_list[0]
                m, c = np.polyfit(y_list, ts_list - t0, 1)
                best_ts = t0 + c
            else:
                best_ts = np.median(ts_list)
            tag_center_ts[tid] = float(best_ts)

        sorted_tags = sorted(detected_ids,
                             key=lambda t: tag_center_ts[t])

        slot_order = self._get_slot_angular_order()

        if n_detected < len(slot_order):
            return self._partial_match(sorted_tags, slot_order, tag_data)

        
        best_offset = 0
        best_score = float('inf')

        for offset in range(len(slot_order)):
            candidate = {
                sorted_tags[i]: slot_order[(i + offset) % len(slot_order)]
                for i in range(n_detected)
            }
            score = self._score_mapping(candidate, tag_data)
            if score < best_score:
                best_score = score
                best_offset = offset

        return {
            sorted_tags[i]: slot_order[(i + best_offset) % len(slot_order)]
            for i in range(n_detected)
        }

    def _score_mapping(self, mapping, tag_data) -> float:
        
        all_obs = []
        for tid, obs_list in tag_data.items():
            if tid not in mapping:
                continue
            for ts, T in obs_list:
                all_obs.append((tid, ts, T))
        all_obs.sort(key=lambda x: x[1])

        if len(all_obs) < 2:
            return float('inf')

        total_error = 0.0
        n_windows = 0
        i = 0
        while i < len(all_obs):
            j = i
            while (j < len(all_obs) and
                   all_obs[j][1] - all_obs[i][1] <= self.covis_window_ns):
                j += 1
            window = all_obs[i:j]

            latest_per_tag: dict[int, np.ndarray] = {}
            for tid, _ts, T_cam_tag in window:
                latest_per_tag[tid] = T_cam_tag

            if len(latest_per_tag) >= 2:
                positions = []
                for tid, T_cam_tag in latest_per_tag.items():
                    slot_id = mapping[tid]
                    T_map_tag = TAG_SLOTS.get(slot_id)
                    if T_map_tag is None:
                        continue
                    T_map_base = (
                        T_map_tag
                        @ np.linalg.inv(T_cam_tag)
                        @ np.linalg.inv(R_CAM_TO_BASE)
                        @ np.linalg.inv(CAMERA_TRANSFORM)
                    )
                    positions.append(T_map_base[:2, 3])

                if len(positions) >= 2:
                    pts = np.array(positions)
                    centroid = pts.mean(axis=0)
                    total_error += np.sum((pts - centroid) ** 2)
                    n_windows += 1

            i = j if j > i else i + 1

        if n_windows == 0:
            return self._fallback_score(mapping, tag_data)

        return total_error / n_windows

    def _fallback_score(self, mapping, tag_data) -> float:
        
        half_w, half_h = TRACK_WIDTH / 2, TRACK_HEIGHT / 2
        penalty = 0.0
        count = 0
        for tid, slot_id in mapping.items():
            T_map_tag = TAG_SLOTS.get(slot_id)
            if T_map_tag is None:
                continue
            obs_list = tag_data.get(tid, [])
            if not obs_list:
                continue
            mid = obs_list[len(obs_list) // 2]
            T_cam_tag = mid[1]
            T_map_base = (
                T_map_tag
                @ np.linalg.inv(T_cam_tag)
                @ np.linalg.inv(R_CAM_TO_BASE)
                @ np.linalg.inv(CAMERA_TRANSFORM)
            )
            x, y = T_map_base[0, 3], T_map_base[1, 3]
            if abs(x) > half_w:
                penalty += (abs(x) - half_w) ** 2
            if abs(y) > half_h:
                penalty += (abs(y) - half_h) ** 2
            count += 1
        return penalty / max(count, 1)

    def _partial_match(self, sorted_tags, slot_order, tag_data):
        n_slots = len(slot_order)
        best_mapping = None
        best_score = float('inf')
        for start in range(n_slots):
            candidate = {
                sorted_tags[i]: slot_order[(start + i) % n_slots]
                for i in range(len(sorted_tags))
            }
            score = self._score_mapping(candidate, tag_data)
            if score < best_score:
                best_score = score
                best_mapping = candidate
        return best_mapping

    def _get_slot_angular_order(self) -> list[int]:
        slot_angles = {}
        for slot_id, T in TAG_SLOTS.items():
            x, y = float(T[0, 3]), float(T[1, 3])
            slot_angles[slot_id] = math.atan2(y, x)
        if self.direction == 'cw':
            return sorted(slot_angles, key=lambda s: -slot_angles[s])
        else:
            return sorted(slot_angles, key=lambda s: slot_angles[s])

    def save_mapping(self, path: str):
        if self._mapping is None:
            return
        data = {str(k): v for k, v in self._mapping.items()}
        with open(path, 'w') as f:
            json.dump(data, f, indent=2)
