import math

import matplotlib.pyplot as plt
import numpy as np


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


def contains(n: float, limit: np.ndarray) -> bool:
    return n >= limit[0] and n <= limit[1]
def list_contains(l: np.ndarray, limits: np.ndarray) -> bool:
    for i in range(len(l)):
        if not contains(l[i], limits[i]):
            return False
    return True