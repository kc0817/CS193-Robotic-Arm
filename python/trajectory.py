import math

import numpy as np
from analytic_ik import calc_ik


def linear_trajectory(cur_pos: np.ndarray, cur_pitch: float, target_pos: np.ndarray, target_pitch: float, move_pos_step: float, move_pitch_step: float, cur_angles: np.ndarray) -> list[np.ndarray] | None:
    i = 0
    cur_pos = cur_pos.copy()
    pos_disp = target_pos - cur_pos
    pitch_disp = target_pitch - cur_pitch
    pos_disp_mag = np.linalg.norm(pos_disp)
    pos_norm = (pos_disp / pos_disp_mag) if pos_disp_mag > .001 else np.zeros(3)
    pitch_norm = (pitch_disp / abs(pitch_disp)) if abs(pitch_disp) > .001 else 0

    pos_iters = math.ceil(float(pos_disp_mag / move_pos_step))
    pitch_iters = math.ceil(abs(float(pitch_disp)) / move_pitch_step)

    trajectory = []

    iters = max(pos_iters, pitch_iters)
    final_angles = calc_ik(target_pos, target_pitch, cur_angles)
    if final_angles is None:
        return None
    while i < iters:
        # calculating current targets
        pos_error = np.linalg.norm(cur_pos - target_pos)
        pos_offset = pos_norm * min(move_pos_step, pos_error)
        cur_pos += pos_offset

        pitch_error = abs(cur_pitch - target_pitch)
        pitch_offset = pitch_norm * min(move_pitch_step, pitch_error)
        cur_pitch += pitch_offset

        angles_list = calc_ik(cur_pos, cur_pitch, final_angles)
        if angles_list is None:
            return None
            
        trajectory.append(angles_list)
        i += 1

    return trajectory