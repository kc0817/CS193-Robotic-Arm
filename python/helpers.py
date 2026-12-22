import math

import matplotlib.pyplot as plt
import numpy as np
from ikpy.chain import Chain


def normalize(actuators: list[float]) -> list[float]:
    return actuators[:6] # turret, shoulder, elbow, wrist pitch, wrist roll, grabber

def save_current_plot(currents: list[float], times: list[float]):
    plt.plot(times, currents)
    plt.title("Grabber Current Over Time")
    plt.xlabel("Time (s)")
    plt.ylabel("Current (mA)")
    plt.savefig("current_graph.png")


def print_list(l: list):
    for line in l:
        print(line)
def to_rad(n: float) -> float:
    return n * math.pi / 180
def to_deg(n: float) -> float:
    return n * 180 / math.pi

# calculating current end effector position in global coordinate frame 
# when given list of joint angles
def calc_fk(chain: Chain, joint_targets: list[float]) -> tuple[np.ndarray, float]:
    angles_list_rad: list[float | None] = [to_rad(joint_targets[i]) for i in range(len(joint_targets)-1)]
    angles_list_rad.insert(0, None)
    angles_list_rad.append(None)
    T = chain.forward_kinematics(angles_list_rad)
    pos = T[:3, 3]
    tip_dir = T[:3, 2]
    # pitch is the angle of the tip from the vertical (+z) axis:
    # 0 = pointing straight up, 90 = horizontal, 180 = straight down
    pitch = math.atan2(math.sqrt(tip_dir[0]**2 + tip_dir[1]**2), tip_dir[2])
    return pos, to_deg(pitch)