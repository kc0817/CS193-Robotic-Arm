import math
import os
import threading
import time
import traceback

import numpy as np
from analytic_ik import ARM_PLANE_OFFSET
from command_io import Command_IO
from dotenv import load_dotenv
from helpers import calc_fk, print_list, save_current_plot, to_rad
from ikpy.chain import Chain
from input_functions import *
from sim import run_sim, sim_queue

# used environment variables to easily see all tunable parameters for this program
load_dotenv()
set_dt = 1 / 60
move_pos_step = .01
move_pitch_step = 5
ARDUINO_VID = 0x2341

# used parallel lists to store joint data for simplicity
joint_names = ["t", "s", "e", "wp", "wr", "g"]
joint_targets: list[float] = [0, 0, 0, 0, 0, 0]
abs_targets: list[float] = [0, 0, 0, 0, 0, 0]
home_pos: list[float] = [0, -45, 80, 55, 0, 0]

chain = Chain.from_urdf_file("arm.urdf")

# calculating initial end effector pose
target_pos, target_pitch = calc_fk(chain, home_pos)
grabber_state = 0

# FOR GRADERS THAT MIGHT TRY TO RUN THIS PROGRAM:
# set the enabled argument to False (so that the serial wrapper doesn't actually
# try to find a nonexistent Arduino
should_run_sim = True
serial_io = Command_IO(ARDUINO_VID, enabled=False, sim_queue=(sim_queue if should_run_sim else None))

# creating daemon threads so they die when main thread ends
terminal_thread = threading.Thread(target=read_terminal_input, daemon=True)
terminal_thread.start()

if should_run_sim:
    threading.Thread(target=run_sim, daemon=True).start()


def update_joints(new_joints):
    global target_pos, target_pitch
    joint_targets[:] = new_joints[:]

    # updating absolute joint angles
    abs_targets[:] = joint_targets[:]
    abs_targets[2] += abs_targets[1]
    abs_targets[3] += abs_targets[2]

    # updating end effector position
    pos, pitch = calc_fk(chain, joint_targets)
    target_pos = pos
    target_pitch = pitch

update_joints(home_pos)
serial_io.write_move_joints(joint_targets)
print_list(serial_io.get_response())

while True:
    # the queue protocol: each element in queue is list-like element in the form:
    # [command: str, arguments: list[str], done: threading.Event (optional)]
    # done is set once the response is printed, so the sender can wait for it
    data = cmd_q.get()
    cmd = data[0]
    args = data[1]
    done = data[2] if len(data) > 2 else None

    error = None

    try:
        data_sent = True
        # checking all the different valid commands and performing corresponding actions
        if cmd == "raw":
            arg_str = " ".join(arg for arg in args)
            serial_io.write_raw(arg_str)
        elif cmd == "get_angles": 
            error = str(joint_targets)
        elif cmd == "start":
            serial_io.write_start()
        elif cmd == "stop":
            serial_io.write_stop()
            print_list(serial_io.get_response())
            if serial_io.port is not None:
                serial_io.port.close()
            # exit immediately instead of break: a normal interpreter shutdown crashes because
            # the daemon input threads are still blocked inside input() / pygame
            os._exit(0)
        elif cmd == "ch_port":
            if len(args) != 2:
                error = ("Invalid change port args: " + str(args))
            else:
                try:
                    from_port = int(args[0])
                    to_port = int(args[1])
                    serial_io.write_change_port(from_port, to_port)
                except ValueError:
                    error = ("Invalid change port args: " + str(args))
        elif cmd == "home":
            update_joints(home_pos)
            serial_io.write_move_joints(joint_targets)

        # sets max speed safety interlock for one joint
        # ex: speed e 0.5 runs the elbow at half its max speed
        elif cmd == "speed":
            if len(args) != 2 or args[0] not in joint_names:
                error = ("Invalid speed args: " + str(args))
            else:
                try:
                    serial_io.write_speed(args[0], float(args[1]))
                except ValueError:
                    error = ("Invalid speed args: " + str(args))
        elif cmd == "check_current":
            serial_io.write_check_grabber_current()

        # gc is the command to close the grabber in the current sensing mode
        elif cmd == "gc":
            send_live_current = len(args) == 1 and args[0] == "send_current"
            serial_io.write_grabber_current_close(send_live_current)

            # need to continuously receive current data if user requests a graph
            if send_live_current:
                error = serial_io.get_response()[0]
                if error == "closing grabber":
                    currents = []
                    times = []
                    while True:
                        data = serial_io.get_response()[0]
                        if data == "done":
                            break
                        current, t = data.split(",")
                        currents.append(float(current))
                        times.append(float(t))
                    save_current_plot(currents, times)
    
        elif cmd == "lock":
            if len(args) != 1:
                error = "Invalid lock joint args: " + str(args)
            else:
                if args[0] not in joint_names:
                    error = "Invalid lock joint args: " + str(args)
                else:
                    serial_io.write_lock_joint(args[0])
        elif cmd == "unlock":
            if len(args) != 1:
                error = "Invalid unlock joint args: " + str(args)
            else:
                if args[0] not in joint_names:
                    error = "Invalid unlock joint args: " + str(args)
                else:
                    serial_io.write_unlock_joint(args[0])
                    error = str(serial_io.get_response())
                    # resetting unlocked joint to last stored position before locking
                    serial_io.write_move_joints([(angle if joint_names[i] == args[0] else None) for i, angle in enumerate(joint_targets)])
                    _ = serial_io.get_response()

        elif cmd == "get_locks":
            serial_io.write_get_locks()

        # the main joint movement command
        # ex: e 10 moves elbow joint +10 degrees
        elif cmd in joint_names:
            if len(args) != 1 and len(args) != 2:
                error = ("Invalid move angle args: " + str(args))
            else:
                absolute_angle = False
                if len(args) == 2:
                    absolute_angle = args[1] == "abs"
                try:
                    # updating target angle
                    index = joint_names.index(cmd)
                    angle = float(args[0]) + (0 if absolute_angle else joint_targets[index])
                    angles_list = [(angle if i == index else None) for i in range(len(joint_names))]
                    joint_targets[index] = angle
                
                    # updating end effector position
                    pos, pitch = calc_fk(chain, joint_targets)
                    target_pos = pos
                    target_pitch = pitch

                    serial_io.write_move_joints(angles_list)

                except ValueError:
                    error = ("Invalid move angle args: " + str(args))
                
        elif cmd == "calc_cur_coord":
            pos, pitch = calc_fk(chain, joint_targets)
            error = "target: " + str(target_pos) + ", " + str(target_pitch) + " \nfk: (" + str(pos[0]) + ", " +  str(pos[1]) + ", " + str(pos[2]) + ", " + str(pitch)

        # moving end effector position with inverse kinematics
        elif cmd == "move_coord":
            if len(args) != 4:
                error = "Invalid move coord args: " + str(args)
            else:
                error = "overriding normal comms protocol: "

                # prepping data to be used in ik calculations
                disp = np.array(args, dtype=np.float32)
                total_pos_disp = disp[:3]
                pos_dist = np.linalg.norm(total_pos_disp)
                pos_norm = total_pos_disp / pos_dist if pos_dist > .0001 else np.zeros(3)
                total_pitch_disp = disp[3]
                pitch_norm = total_pitch_disp / abs(total_pitch_disp) if abs(total_pitch_disp) > .0001 else 0
                end_target_pos = target_pos + total_pos_disp
                end_target_pitch = target_pitch + total_pitch_disp

                i = 0
                pos_iters = math.ceil(float(np.max(np.abs(total_pos_disp))) / move_pos_step)
                pitch_iters = math.ceil(abs(float(total_pitch_disp)) / move_pitch_step)
                # lerping end effector target position to create smoother movement

                trajectory = []

                while i < max(pos_iters, pitch_iters):
                    # calculating current targets
                    pos_error = np.linalg.norm(target_pos - end_target_pos)
                    target_pos += pos_norm * min(move_pos_step, pos_error)
                    pitch_error = abs(target_pitch - end_target_pitch)
                    target_pitch += pitch_norm * min(move_pitch_step, pitch_error)

                    # preparing inputs for ik solve
                    angles_list_rad = [False] + [to_rad(joint_targets[i]) for i in range(len(joint_targets)-1)] + [False] # don't include grabber state
                    pitch_rad = to_rad(target_pitch)

                    # calculating the direction that the pitch vector lies on
                    horiz_dist = math.hypot(target_pos[0], target_pos[1]) # assumes turret's axis of rotation is the global z axis
                    if horiz_dist > abs(ARM_PLANE_OFFSET):
                        turret_rad = math.atan2(target_pos[1], target_pos[0]) - math.asin(ARM_PLANE_OFFSET / horiz_dist)
                    else: # unsolvable case: the target position is too close to the turret
                        turret_rad = to_rad(joint_targets[0])

                    # desired direction vector of end effector (pitch is measured from the vertical axis)
                    direction = [
                        math.sin(pitch_rad) * math.cos(turret_rad),
                        math.sin(pitch_rad) * math.sin(turret_rad),
                        math.cos(pitch_rad)
                    ]
                    result = chain.inverse_kinematics(
                        target_position=target_pos,
                        initial_position=angles_list_rad,
                        orientation_mode="Z", # which axis to align to the target orientation in the end effector frame
                        target_orientation=direction)
                    angles_list = [result[i] * 180/math.pi for i in range(1, len(result)-1)]
                    angles_list.append(joint_targets[len(joint_targets)-1])
                    trajectory.append(angles_list)
                    i += 1

                print("done planning; starting motion")
                for t in trajectory:
                    joint_targets = t
                    serial_io.write_blocking_move_joints(joint_targets)
                    if serial_io.hardware_enabled():
                        error += "\n" + str(serial_io.get_response())
                    else:
                        time.sleep(.05)

        else:
            error = "Unrecognized command: " + cmd
    
        # relaying error/response messages back to same thread which sent this commane
        if error is None:
            response = serial_io.get_response()
            print_list(response)
        else:
            print(error)
    except Exception:
        # in case when parsing commands, one of them throws an exception
        traceback.print_exc()
    finally:
        if done is not None:
            done.set()