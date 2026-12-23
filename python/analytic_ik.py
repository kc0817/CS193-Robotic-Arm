import math

import numpy as np

ARM_PLANE_OFFSET = .00495 - .01845
SHOULDER_HEIGHT = .0480 + .0514
link_lengths = np.array([.1828, .1218, .01975 + .09989])
joint_limits = np.array([[-1.431, 1.431], [-1.304, 1.478], [-.777, 2.068], [-1.335, 1.510]])

def contains(n: float, limit: np.ndarray) -> bool:
    return n >= limit[0] and n <= limit[1]

def calc_fk(angles: np.ndarray) -> tuple[np.ndarray, float]:
    """
    Perform forwards kinematics

    Args:
        angles: joint angles in radians: turret, shoulder, elbow, wrist pitch (anything after index 3 is ignored)

    Returns:
        Tip position shape (3,) and tip pitch in radians measured from vertical
    """
    r = link_lengths[0] * math.sin(angles[1]) + link_lengths[1] * math.sin(angles[1] + angles[2]) + link_lengths[2] * math.sin(angles[1] + angles[2] + angles[3])
    z = link_lengths[0] * math.cos(angles[1]) + link_lengths[1] * math.cos(angles[1] + angles[2]) + link_lengths[2] * math.cos(angles[1] + angles[2] + angles[3])
    x_off = -math.sin(angles[0]) * ARM_PLANE_OFFSET
    y_off = math.cos(angles[0]) * ARM_PLANE_OFFSET
    return (np.array([r * math.cos(angles[0]) + x_off, r * math.sin(angles[0]) + y_off, z + SHOULDER_HEIGHT]), float(np.sum(angles[1:4])))

def calc_ik(target_pos: np.ndarray, target_pitch: float, desired_joint_angles: np.ndarray) -> np.ndarray | None:
    """
    joint_limits should be of shape (4, 2); 4 for the 4 joints and 2 for the limits
    desired_joint_angles (4,): ik solver picks solution closest to this
    return the joint angles (shape (4)) in radians
    """
    turret_ang = 0
    horiz_dist = math.hypot(target_pos[0], target_pos[1]) # assumes turret's axis of rotation is the global z axis

    sign = 1
    if horiz_dist > abs(ARM_PLANE_OFFSET):
        turret_ang = math.atan2(target_pos[1], target_pos[0]) - math.asin(ARM_PLANE_OFFSET / horiz_dist)
        if not contains(turret_ang, joint_limits[0]):
            opposite_side = math.atan2(target_pos[1], target_pos[0]) + math.asin(ARM_PLANE_OFFSET / horiz_dist) - math.pi
            pi2 = 2 * math.pi
            opposite_side = (opposite_side % pi2 + pi2) % pi2
            if opposite_side > math.pi:
                opposite_side -= pi2
            if contains(opposite_side, joint_limits[0]):
                turret_ang = opposite_side
                sign = -1
            else:
                return None
    else: # unsolvable case: the target position is too close to the turret
        return None

    target_pitch *= sign
    Dx = math.sqrt(horiz_dist ** 2 - ARM_PLANE_OFFSET ** 2) - link_lengths[2] * math.sin(target_pitch)
    Dy = target_pos[2] - SHOULDER_HEIGHT - link_lengths[2] * math.cos(target_pitch)
    c = math.hypot(Dx, Dy)
    if abs(c) < .0001:
        return None

    denom = (-2 * link_lengths[0] * link_lengths[1])
    if abs(denom) < .0001:
        return None
    cosC = (c**2 - link_lengths[0]**2 - link_lengths[1]**2) / denom
    if abs(cosC) > 1:
        return None
    C = math.acos(cosC)

    # branch 1: assuming C between 0 and pi
    b1_theta2 = math.pi - C

    theta0 = math.atan2(Dy, Dx)
    sinA = link_lengths[1] * math.sin(C) / c
    A = math.asin(sinA)
    b1_theta1 = math.pi / 2 - A - theta0
    b1_theta3 = target_pitch - b1_theta1 - b1_theta2

    b1_angles = np.array([b1_theta1, b1_theta2, b1_theta3]) * sign
    branch1_valid = contains(b1_angles[0], joint_limits[1]) and contains(b1_angles[1], joint_limits[2]) and contains(b1_angles[2], joint_limits[3])

    # branch 2: assuming C between 0 and -pi
    b2_theta2 = C - math.pi
    b2_theta1 = math.pi / 2 - math.asin(-sinA) - theta0
    b2_theta3 = target_pitch - b2_theta1 - b2_theta2
    
    b2_angles = np.array([b2_theta1, b2_theta2, b2_theta3]) * sign
    branch2_valid = contains(b2_angles[0], joint_limits[1]) and contains(b2_angles[1], joint_limits[2]) and contains(b2_angles[2], joint_limits[3])

    if not branch1_valid and not branch2_valid:
        return None
    elif branch1_valid and branch2_valid:
        b1_error = np.sum(np.abs(desired_joint_angles[1:] - b1_angles))
        b2_error = np.sum(np.abs(desired_joint_angles[1:] - b2_angles))
        return np.concatenate(([turret_ang], b1_angles if b1_error <= b2_error else b2_angles))
    elif branch1_valid:
        return np.concatenate(([turret_ang], b1_angles))
    
    return np.concatenate(([turret_ang], b2_angles))



if __name__ == "__main__":
    # result = calc_ik(np.array([.06024249, -.0135, .32843184]), math.pi/2, np.array([.1828, .1218, .01975 + .09989]))
    # print(result if result is None else result * 180 / math.pi)
    pass