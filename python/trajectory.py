import math
from enum import Enum

import numpy as np
from analytic_ik import calc_ik
from constants import STANDOFF_DIST, grab_lift_height, joint_limits, joint_names
from helpers import list_contains


class CommandType(Enum):
    FULL_BODY = 0,
    SINGLE_JOINT = 1,
    NOT_SET = 2
class Command:
    def __init__(self):
        self.commandType: CommandType = CommandType.NOT_SET

        # data pertaining to full body movement
        self.target_angles: np.ndarray = np.zeros(4)

        # data pertaining to single actuator movement
        self.joint_id: str = ""
        self.target_angle: float = 0
        self.is_global: bool = False

    def set_full_body(self, target_angles: np.ndarray):
        if self.commandType is not CommandType.NOT_SET:
            raise RuntimeError("cannot assign command twice")
        
        self.commandType = CommandType.FULL_BODY
        self.target_angles = target_angles
        return self

    def set_single_joint(self, joint_id: str, target_angle: float, is_global=False):
        if self.commandType is not CommandType.NOT_SET:
            raise RuntimeError("cannot assign command twice")
        
        self.commandType = CommandType.SINGLE_JOINT
        self.joint_id = joint_id
        self.target_angle = target_angle
        self.is_global = is_global
        return self

    def execute(self, cur_angles: np.ndarray) -> np.ndarray | None:
        if self.commandType is CommandType.NOT_SET:
            raise RuntimeError("cannot execute unassigned command")
        
        if self.commandType is CommandType.SINGLE_JOINT:
            joint_i = joint_names.index(self.joint_id)
            if joint_i == -1:
                raise RuntimeError("invalid single joint command joint id: " + str(self.joint_id))
            
            out_angles = cur_angles.copy()
            if self.is_global and self.joint_id == "e":
                out_angles[joint_names.index("e")] = self.target_angle - cur_angles[joint_names.index("s")]
            elif self.is_global and self.joint_id == "wp":
                out_angles[joint_names.index("wp")] = self.target_angle - cur_angles[joint_names.index("e")] - cur_angles[joint_names.index("s")]
            else:
                out_angles[joint_names.index(self.joint_id)] = self.target_angle

            if list_contains(out_angles, joint_limits[:4]):
                return out_angles
        elif self.commandType is CommandType.FULL_BODY and list_contains(self.target_angles, joint_limits[:4]):
                return self.target_angles

        return None

    def copy(self):
        c = Command()
        c.commandType = self.commandType
        c.target_angles = self.target_angles
        c.joint_id = self.joint_id
        c.target_angle = self.target_angle
        c.is_global = self.is_global
        return c

def decompose(trajectory: list[Command], start_angles: np.ndarray) -> list[np.ndarray] | None:
    out = []
    prev_angles = start_angles
    for t in trajectory:
        result = t.execute(prev_angles)
        if result is None:
            return None
        prev_angles = result
        out.append(result)
    return out

# creates trajectory by lerping end effector position
def linear_pos_trajectory(cur_pos: np.ndarray, cur_pitch: float, target_pos: np.ndarray, target_pitch: float, move_pos_step: float, move_pitch_step: float, cur_angles: np.ndarray) -> list[np.ndarray] | None:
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
            
        trajectory.append(Command().set_full_body(angles_list))
        i += 1

    return decompose(trajectory, cur_angles)

# creates trajectory by just lerping joint angles
def linear_angle_trajectory(start: np.ndarray, end: np.ndarray, max_step: float) -> list[np.ndarray]:
    n = max(1, math.ceil(np.max(np.abs(end - start)) / max_step))
    return [start + (end - start) * i / n for i in range(1, n + 1)]

# plans a grab that approaches the target along the direction the grabber points
# target_pitch is measured from vertical: pi points straight down (top grab), pi/2 is level (side grab)
# returns (approach, move_in, lift), or None if any part is unreachable:
#   approach: from the current angles to a standoff point backed away from the target
#   move_in: straight line from the standoff point to the target
#   lift: straight up from the target, keeping the same pitch
def grab_trajectory(target_pos: np.ndarray, target_pitch: float, move_pos_step: float, move_pitch_step: float, cur_angles: np.ndarray, lift_height: float = grab_lift_height, standoff: float | None = None) -> tuple[list[np.ndarray], list[np.ndarray], list[np.ndarray]] | None:
    if standoff is None:
        standoff = STANDOFF_DIST

    target_angles = calc_ik(target_pos, target_pitch, cur_angles)
    if target_angles is None:
        print("grab target unreachable")
        return None

    # the arm's plane is offset from the turret axis, so the pointing direction
    # comes from the turret angle instead of the angle to the target
    turret_ang = target_angles[0]
    grab_dir = np.array([math.sin(target_pitch) * math.cos(turret_ang), math.sin(target_pitch) * math.sin(turret_ang), math.cos(target_pitch)])
    standoff_pos = target_pos - standoff * grab_dir
    standoff_angles = calc_ik(standoff_pos, target_pitch, target_angles)
    if standoff_angles is None:
        print("standoff position unreachable")
        return None

    move_in = linear_pos_trajectory(standoff_pos, target_pitch, target_pos, target_pitch, move_pos_step, move_pitch_step, standoff_angles)
    if move_in is None:
        print("cannot move in to grab target")
        return None

    lift_pos = target_pos + np.array([0, 0, lift_height])
    lift = linear_pos_trajectory(target_pos, target_pitch, lift_pos, target_pitch, move_pos_step, move_pitch_step, target_angles)
    if lift is None:
        print("cannot lift from grab target")
        return None

    approach = linear_angle_trajectory(cur_angles, standoff_angles, move_pitch_step)
    return approach, move_in, lift
