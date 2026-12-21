import math
import queue
import time

import mujoco
from helpers import normalize
from mujoco import viewer

scene_path = "my-arm/scene.xml"
fps = 60
desired_dt = 1/fps
sim_queue = queue.Queue()

def run_sim():
    model = mujoco.MjModel.from_xml_path(scene_path)
    data = mujoco.MjData(model)

    v = viewer.launch_passive(model, data)

    steps_per_frame = (int)(desired_dt / model.opt.timestep)

    prev_time = time.time()
    while True:
        cur_time = time.time()
        if (cur_time - prev_time < desired_dt):
            continue
        prev_time = cur_time

        if not sim_queue.empty():
            angles = normalize(sim_queue.get()[5:].split(","))
            for i in range(len(angles)):
                if angles[i] == "":
                    continue
                if i == 5:
                    data.ctrl[5] = (1 - float(angles[i])) * 1.222
                else:
                    data.ctrl[i] = float(angles[i]) * math.pi / 180
             
        with v.lock():
            for i in range(steps_per_frame):
                mujoco.mj_step(model, data)
        if v is not None:
            if not v.is_running():
                raise SystemExit(0)
            v.sync()


if __name__ == "__main__":
    run_sim()