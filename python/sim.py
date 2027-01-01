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
sim_response_queue = queue.Queue() # answers to "check_grip" messages: "grasped", "empty", or "simulated"

GRAB_OBJECT = "object" # name of the geom in scene.xml that can be grabbed
# bodies on each side of the grabber that can touch the object
CLAW_SIDES = [("g_claw1", "g_coupler1"), ("g_claw2", "g_coupler2")]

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

# the object counts as grasped if both sides of the grabber are touching it
def check_grip(model, data) -> str:
    object_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, GRAB_OBJECT)
    if object_id == -1:
        return "simulated" # nothing in the scene to grab

    touching = set()
    for contact in data.contact:
        if object_id not in (contact.geom1, contact.geom2):
            continue
        other_id = contact.geom1 if contact.geom2 == object_id else contact.geom2
        touching.add(model.body(model.geom_bodyid[other_id]).name)
    return "grasped" if all(any(name in touching for name in side) for side in CLAW_SIDES) else "empty"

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
        time.sleep(max(0, desired_dt -  (cur_time - prev_time)))
        prev_time = cur_time

        if not sim_queue.empty():
            message = sim_queue.get()
            if message == "check_grip":
                sim_response_queue.put(check_grip(model, data))
            else:
                angles = normalize(message.split(" ")[1].split(","))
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