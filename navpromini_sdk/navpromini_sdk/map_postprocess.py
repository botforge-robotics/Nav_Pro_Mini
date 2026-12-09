#!/usr/bin/env python3
"""Robot-vacuum-style occupancy grid post-processing.

Cleans raw SLAM `.pgm` maps (0=occupied, 205=unknown, 254=free) using
vectorized numpy morphological operations:
  1. Isolated LiDAR speckle removal -> replaced with free space (254).
  2. 1-pixel wall-gap closing (N+S or E+W occupied neighbors -> 0).
  3. Straight-wall edge regularization (removes single-pixel wall bumps and
     fills 1-pixel notches along horizontal/vertical walls).
"""

from __future__ import annotations

import os
from typing import Tuple

import numpy as np


OCCUPIED_THRESH = 50
FREE_THRESH = 230
OCCUPIED_VAL = 0
FREE_VAL = 254


def _count_neighbors_8(mask: np.ndarray) -> np.ndarray:
    """Count 8-connected True neighbors for each cell in a 2D boolean array."""
    p = np.pad(mask.astype(np.uint8), 1, mode='constant', constant_values=0)
    return (
        p[:-2, :-2] + p[:-2, 1:-1] + p[:-2, 2:]
        + p[1:-1, :-2] + p[1:-1, 2:]
        + p[2:, :-2] + p[2:, 1:-1] + p[2:, 2:]
    )


def postprocess_occupancy_grid(grid: np.ndarray) -> Tuple[np.ndarray, dict]:
    """Apply vacuum-style noise removal & straight-wall smoothing to a PGM grid."""
    if grid.ndim != 2 or grid.shape[0] < 3 or grid.shape[1] < 3:
        return grid.copy(), {'speckles_removed': 0, 'gaps_closed': 0, 'walls_smoothed': 0}

    out = grid.copy()
    occ = out < OCCUPIED_THRESH
    free = out > FREE_THRESH

    # 1. Remove isolated 1-pixel LiDAR speckles (0 occupied neighbors, >= 3 free neighbors)
    occ_n8 = _count_neighbors_8(occ)
    free_n8 = _count_neighbors_8(free)
    speckles = occ & (occ_n8 == 0) & (free_n8 >= 3)
    out[speckles] = FREE_VAL

    # Refresh masks
    occ = out < OCCUPIED_THRESH
    free = out > FREE_THRESH

    # 2. Close 1-pixel ray-trace gaps inside walls (N+S or E+W occupied)
    p_occ = np.pad(occ, 1, mode='constant', constant_values=False)
    n_occ = p_occ[:-2, 1:-1]
    s_occ = p_occ[2:, 1:-1]
    w_occ = p_occ[1:-1, :-2]
    e_occ = p_occ[1:-1, 2:]
    gaps = free & ((n_occ & s_occ) | (w_occ & e_occ))
    out[gaps] = OCCUPIED_VAL

    # 3. Straight-wall regularization (remove 1px protrusions, fill 1px notches)
    occ = out < OCCUPIED_THRESH
    free = out > FREE_THRESH
    p_occ = np.pad(occ, 1, mode='constant', constant_values=False)
    p_free = np.pad(free, 1, mode='constant', constant_values=False)

    # Single-pixel bump sticking out perpendicular to a straight wall (free on 3 cardinal sides)
    bump_n = occ & p_free[:-2, 1:-1] & p_free[1:-1, :-2] & p_free[1:-1, 2:] & p_occ[2:, 1:-1]
    bump_s = occ & p_free[2:, 1:-1] & p_free[1:-1, :-2] & p_free[1:-1, 2:] & p_occ[:-2, 1:-1]
    bump_w = occ & p_free[1:-1, :-2] & p_free[:-2, 1:-1] & p_free[2:, 1:-1] & p_occ[1:-1, 2:]
    bump_e = occ & p_free[1:-1, 2:] & p_free[:-2, 1:-1] & p_free[2:, 1:-1] & p_occ[1:-1, :-2]
    bumps = bump_n | bump_s | bump_w | bump_e
    out[bumps] = FREE_VAL

    # Single-pixel notch along a straight 3+ pixel horizontal or vertical wall
    occ = out < OCCUPIED_THRESH
    free = out > FREE_THRESH
    p2_occ = np.pad(occ, 2, mode='constant', constant_values=False)
    horiz_wall_support = (
        p2_occ[2:-2, 1:-3] & p2_occ[2:-2, 3:-1]
        & (p2_occ[2:-2, :-4] | p2_occ[2:-2, 4:])
    )
    vert_wall_support = (
        p2_occ[1:-3, 2:-2] & p2_occ[3:-1, 2:-2]
        & (p2_occ[:-4, 2:-2] | p2_occ[4:, 2:-2])
    )
    notches = free & (horiz_wall_support | vert_wall_support)
    out[notches] = OCCUPIED_VAL

    stats = {
        'speckles_removed': int(np.sum(speckles)),
        'gaps_closed': int(np.sum(gaps)),
        'walls_smoothed': int(np.sum(bumps) + np.sum(notches)),
    }
    return out, stats


def find_map_yaml_and_pgm(name: str) -> Tuple[str | None, str | None]:
    """Locate the newest .yaml and .pgm files for map `name` across ROS map dirs."""
    import yaml

    dirs = []
    try:
        from ament_index_python.packages import get_package_share_directory
        dirs.append(os.path.join(get_package_share_directory('navpromini_mapping'), 'maps'))
    except Exception:
        pass
    dirs.extend([
        os.path.join(os.path.expanduser('~'), 'NavProMini_ws', 'install', 'navpromini_mapping', 'share', 'navpromini_mapping', 'maps'),
        os.path.join(os.path.expanduser('~'), 'NavProMini_ws', 'src', 'navpromini_mapping', 'maps'),
        '/home/navpromini/NavProMini_ws/install/navpromini_mapping/share/navpromini_mapping/maps',
        '/home/navpromini/NavProMini_ws/src/navpromini_mapping/maps',
    ])

    yaml_path = None
    for d in dirs:
        cand = os.path.join(os.path.abspath(d), f'{name}.yaml')
        if os.path.isfile(cand):
            if yaml_path is None or os.path.getmtime(cand) > os.path.getmtime(yaml_path):
                yaml_path = cand
    if not yaml_path:
        return None, None

    with open(yaml_path, 'r', encoding='utf-8') as f:
        meta = yaml.safe_load(f) or {}
    img_rel = str(meta.get('image', f'{name}.pgm'))
    pgm_path = img_rel if os.path.isabs(img_rel) else os.path.join(os.path.dirname(yaml_path), img_rel)
    if not os.path.isfile(pgm_path):
        return yaml_path, None
    return yaml_path, pgm_path
