import math
import queue
import time

import mujoco
import numpy as np
from helpers import normalize
from ikpy.chain import Chain
from mujoco import viewer

scene_path = "my-arm/scene.xml"
urdf_path = "arm.urdf"
fps = 60
desired_dt = 1/fps
sim_queue = queue.Queue()

# mujoco joints that correspond, in order, to the revolute joints of arm.urdf
# (turret, shoulder, elbow, wrist pitch, wrist roll)
ARM_JOINTS = ["turret", "shoulder", "elbow", "wristpitch", "wristroll"]
TIP_MARKER_RADIUS = .006 # meters
TIP_MARKER_RGBA = np.array([1, 0, 0, .6], dtype=np.float32)

# the two models use different base frames: at turret 0 the arm.urdf arm reaches along +x,
# but the mujoco (onshape) arm reaches along -y. this rotates urdf coords -90 deg about z into mujoco coords
URDF_TO_MJ = np.array([
    [0, 1, 0],
    [-1, 0, 0],
    [0, 0, 1]
])

# draws a sphere where arm.urdf (the model used for the ik solve) says the end effector tip is
# user_scn holds extra decorative geoms that the viewer renders but the physics ignores
def draw_tip_marker(scn, pos):
    mujoco.mjv_initGeom(
        scn.geoms[0],
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        size=np.array([TIP_MARKER_RADIUS, 0, 0]),
        pos=pos,
        mat=np.eye(3).flatten(),
        rgba=TIP_MARKER_RGBA)
    scn.ngeom = 1

def run_sim():
    model = mujoco.MjModel.from_xml_path(scene_path)
    data = mujoco.MjData(model)

    # same chain the gatekeeper uses for ik, so the marker shows the ik's idea of the tip
    chain = Chain.from_urdf_file(urdf_path)
    arm_qpos_addrs = [model.jnt_qposadr[model.joint(name).id] for name in ARM_JOINTS]

    v = viewer.launch_passive(model, data)

    steps_per_frame = (int)(desired_dt / model.opt.timestep)

    prev_time = time.time()
    while True:
        cur_time = time.time()
        if (cur_time - prev_time < desired_dt):
            continue
        prev_time = cur_time

        if not sim_queue.empty():
            angles = normalize(sim_queue.get().split(" ")[1].split(","))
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

            # fk on the sim's current joint angles (inactive base and tip links padded with 0)
            fk_angles = [0] + [data.qpos[addr] for addr in arm_qpos_addrs] + [0]
            tip_pos = URDF_TO_MJ @ chain.forward_kinematics(fk_angles)[:3, 3]
            with v.lock():
                draw_tip_marker(v.user_scn, tip_pos)
            v.sync()


if __name__ == "__main__":
    run_sim()