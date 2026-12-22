import math

import numpy as np

ARM_PLANE_OFFSET = .00495 - .01845
SHOULDER_HEIGHT = .0480 + .0514


def calc_ik(target_pos: np.ndarray, target_pitch: float, link_lengths: np.ndarray) -> np.ndarray | None:
    """
    target_pitch should be in radians
    return the joint angles in radians
    """
    joint_angles = np.array([0., 0., 0., 0.], dtype=float)
    horiz_dist = math.hypot(target_pos[0], target_pos[1]) # assumes turret's axis of rotation is the global z axis

    if horiz_dist > abs(ARM_PLANE_OFFSET):
        joint_angles[0] = math.atan2(target_pos[1], target_pos[0]) - math.asin(ARM_PLANE_OFFSET / horiz_dist)
    else: # unsolvable case: the target position is too close to the turret
        return None

    Dx = math.sqrt(horiz_dist ** 2 - ARM_PLANE_OFFSET ** 2) - link_lengths[2] * math.sin(target_pitch)
    Dy = target_pos[2] - SHOULDER_HEIGHT - link_lengths[2] * math.cos(target_pitch)
    c = math.hypot(Dx, Dy)

    denom = (-2 * link_lengths[0] * link_lengths[1])
    if abs(denom) < .0001:
        return None
    cosC = (c**2 - link_lengths[0]**2 - link_lengths[1]**2) / denom
    if abs(cosC) > 1:
        return None
    C = math.acos(cosC)
    joint_angles[2] = math.pi - C

    theta0 = math.atan2(Dy, Dx)
    if abs(c) < .0001:
        return None
    sinA = link_lengths[1] * math.sin(C) / c
    if abs(sinA) > 1:
        return None
    A = math.asin(sinA)
    joint_angles[1] = math.pi / 2 - A - theta0
    joint_angles[3] = target_pitch - joint_angles[1] - joint_angles[2]
    return joint_angles


if __name__ == "__main__":
    result = calc_ik(np.array([.06024249, -.0135, .32843184]), math.pi/2, np.array([.1828, .1218, .01975 + .09989]))
    print(result if result is None else result * 180 / math.pi)