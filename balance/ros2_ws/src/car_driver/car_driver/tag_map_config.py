import ast
import json
import os

import numpy as np
from scipy.spatial.transform import Rotation

TRACK_WIDTH = 3.5
TRACK_HEIGHT = 3.5
TAG_SIZE = 0.12
HALF_W = TRACK_WIDTH / 2
HALF_H = TRACK_HEIGHT / 2
TAG_OFFSET = 1.0

def _pose(x, y, z, facing):
    _mats = {
        '-y': np.array([[-1, 0,  0],
                        [ 0, 0,  1],
                        [ 0, 1,  0]], dtype=float),
        '+y': np.array([[1,  0,  0],
                        [0,  0, -1],
                        [0,  1,  0]], dtype=float),
        '-x': np.array([[0, 0,  1],
                        [1, 0,  0],
                        [0, 1,  0]], dtype=float),
        '+x': np.array([[ 0, 0, -1],
                        [-1, 0,  0],
                        [ 0, 1,  0]], dtype=float),
    }
    T = np.eye(4)
    T[:3, :3] = _mats[facing]
    T[:3, 3] = [x, y, z]
    return T

TAG_SLOTS = {
    0: _pose(-HALF_W + TAG_OFFSET, HALF_H, 0, '-y'),
    1: _pose(HALF_W - TAG_OFFSET, HALF_H, 0, '-y'),
    2: _pose(HALF_W, HALF_H - TAG_OFFSET, 0, '-x'),
    3: _pose(HALF_W, -HALF_H + TAG_OFFSET, 0, '-x'),
    4: _pose(HALF_W - TAG_OFFSET, -HALF_H, 0, '+y'),
    5: _pose(-HALF_W + TAG_OFFSET, -HALF_H, 0, '+y'),
    6: _pose(-HALF_W, -HALF_H + TAG_OFFSET, 0, '+x'),
    7: _pose(-HALF_W, HALF_H - TAG_OFFSET, 0, '+x'),
}

TAG_ID_TO_SLOT = {}

CAMERA_TRANSFORM = np.eye(4)

R_CAM_TO_BASE = np.array([
    [0, 0, 1, 0],
    [-1, 0, 0, 0],
    [0, -1, 0, 0],
    [0, 0, 0, 1],
], dtype=float)

def get_tag_pose_in_map(tag_id):
    slot = TAG_ID_TO_SLOT.get(tag_id)
    if slot is None:
        return None
    return TAG_SLOTS.get(slot)

def get_tag_corner_points_in_map(tag_id):
    T_map_tag = get_tag_pose_in_map(tag_id)
    if T_map_tag is None:
        return None

    half = TAG_SIZE / 2.0
    tag_corners = np.array([
        [-half,  half, 0.0, 1.0],
        [ half,  half, 0.0, 1.0],
        [ half, -half, 0.0, 1.0],
        [-half, -half, 0.0, 1.0],
    ], dtype=float)
    map_corners = (T_map_tag @ tag_corners.T).T
    return map_corners[:, :3]

def get_all_tag_poses():
    result = {}
    for tag_id, slot in TAG_ID_TO_SLOT.items():
        if slot in TAG_SLOTS:
            result[tag_id] = TAG_SLOTS[slot]
    return result

def get_tag_id_to_slot():
    return dict(TAG_ID_TO_SLOT)

def parse_tag_id_to_slot(value):
    if value is None:
        return {}
    if isinstance(value, str):
        text = value.strip()
        if not text:
            return {}
        try:
            value = json.loads(text)
        except json.JSONDecodeError:
            try:
                value = ast.literal_eval(text)
            except (SyntaxError, ValueError) as exc:
                raise ValueError(
                    'tag map must be a JSON list or dict') from exc

    if isinstance(value, (list, tuple)):
        if len(value) > len(TAG_SLOTS):
            raise ValueError(
                f'tag slot array has {len(value)} entries, only {len(TAG_SLOTS)} slots exist')
        mapping = {}
        seen_tags = set()
        for slot, tag_id in enumerate(value):
            tag_id = int(tag_id)
            if tag_id in seen_tags:
                raise ValueError(f'duplicate tag id {tag_id} in tag slot array')
            seen_tags.add(tag_id)
            mapping[tag_id] = slot
        return mapping

    if not isinstance(value, dict):
        raise ValueError('tag map must be a JSON list or dict')

    mapping = {}
    for tag_id, slot in value.items():
        tag_id = int(tag_id)
        slot = int(slot)
        if slot not in TAG_SLOTS:
            raise ValueError(f'invalid slot {slot} for tag {tag_id}')
        if tag_id in mapping:
            raise ValueError(f'duplicate tag id {tag_id} in tag map')
        mapping[tag_id] = slot
    return mapping

def update_tag_id_to_slot(mapping: dict):
    normalized = parse_tag_id_to_slot(mapping)
    TAG_ID_TO_SLOT.clear()
    TAG_ID_TO_SLOT.update(normalized)
    return get_tag_id_to_slot()

def load_mapping_from_file(path: str) -> bool:
    if not os.path.isfile(path):
        return False
    try:
        with open(path) as f:
            data = json.load(f)
        update_tag_id_to_slot(data)
        return True
    except (json.JSONDecodeError, OSError, ValueError):
        return False
