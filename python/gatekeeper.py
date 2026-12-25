import math
import os
import threading
import time
import traceback

import numpy as np
from analytic_ik import calc_fk, calc_ik
from command_io import Command_IO
from constants import *
from helpers import contains, print_list, save_current_plot
from input_functions import *
from sim import run_sim, sim_queue, sim_response_queue
from trajectory import *

joint_targets: np.ndarray = np.zeros(6)
abs_targets: np.ndarray = np.zeros(6)
home_pos: np.ndarray = np.concatenate((np.radians([0, -45, 80, 55, 0]), np.array([0])))
ee_home_pos, ee_home_pitch = calc_fk(home_pos)

# calculating initial end effector pose
cur_target_pos, cur_target_pitch = calc_fk(home_pos)
grabber_state = 0

# FOR GRADERS THAT MIGHT TRY TO RUN THIS PROGRAM:
# set the enabled argument to False (so that the serial wrapper doesn't actually
# try to find a nonexistent Arduino
should_run_sim = True
serial_io = Command_IO(ARDUINO_VID, enabled=False, sim_queue=(sim_queue if should_run_sim else None), sim_response_queue=(sim_response_queue if should_run_sim else None))

# creating daemon threads so they die when main thread ends
terminal_thread = threading.Thread(target=read_terminal_input, daemon=True)
terminal_thread.start()

if should_run_sim:
    threading.Thread(target=run_sim, daemon=True).start()


# joint targets in degrees (grabber unchanged), for printing
def joints_in_degrees(joints: np.ndarray) -> list[float]:
    return [round(math.degrees(a) if i != GRABBER else float(a), 3) for i, a in enumerate(joints)]

def update_joints(new_joints):
    global cur_target_pos, cur_target_pitch
    joint_targets[:] = new_joints[:]

    # updating absolute joint angles
    abs_targets[:] = joint_targets[:]
    abs_targets[2] += abs_targets[1]
    abs_targets[3] += abs_targets[2]

    # updating end effector position
    cur_target_pos, cur_target_pitch = calc_fk(joint_targets)

# returns whether every move was accepted, and the responses to print
# stops at the first move the Arduino rejects (ex: a joint is locked)
def execute_trajectory(trajectory: list[np.ndarray]) -> tuple[bool, str]:
    print_str = ""
    for t in trajectory:
        new_targets = joint_targets.copy()
        new_targets[:4] = t # wrist roll and grabber keep their values
        serial_io.write_blocking_move_joints(new_targets.tolist())
        if serial_io.hardware_enabled():
            response = serial_io.get_response()
            print_str += "\n" + str(response)
            if response[0] != "movement done":
                return False, print_str
        else:
            time.sleep(.05)
        update_joints(new_targets)
    return True, print_str

# opens the grabber, and also sets the wrist roll (in radians) if given
# returns an error message, or None if successful
def prep_grabber_grab(roll: float | None = None) -> str | None:
    serial_io.write_move_joints([None, None, None, None, roll, 1])
    response = serial_io.get_response()
    if serial_io.hardware_enabled() and not response[0].startswith("angles"):
        return response[0]
    if roll is not None:
        joint_targets[WRIST_ROLL] = roll
    joint_targets[GRABBER] = 1
    time.sleep(.5) # the Arduino responds before these servos finish moving
    return None

# full grab sequence: open, approach, move in, close, then back out the way the arm came in
# if nothing was grabbed, the grabber reopens before backing out
# target_pitch and roll are in radians. returns a message to print
def pick_up(target_pos: np.ndarray, target_pitch: float, roll: float) -> str:
    # planning everything first so the arm never starts a grab it can't finish
    plan = approach_trajectory(target_pos, target_pitch, move_pos_step, move_pitch_step, joint_targets[:4])
    if plan is None:
        return "Cannot generate grab trajectory"
    approach, move_in = plan

    open_error = prep_grabber_grab(roll)
    if open_error is not None:
        return "Grab stopped, could not open grabber: " + open_error

    ok, log = execute_trajectory(approach + move_in)
    if not ok:
        return "Grab stopped while moving to target" + log
    if not serial_io.hardware_enabled():
        time.sleep(.5) # letting the sim arm catch up before closing

    result = serial_io.close_grabber_blocking()
    # these responses mean the grabber never started closing
    if result not in ("no current sensor found", "Arm current disabled"):
        joint_targets[GRABBER] = 0 # otherwise the next move would reopen the grabber

    if result not in ("grasped", "simulated", "empty"):
        return "Grab stopped at target: " + result + log

    if result == "empty":
        open_error = prep_grabber_grab()
        if open_error is not None:
            return "Grab missed, could not reopen grabber: " + open_error

    # backing out the same way the arm came in
    ok, back_log = execute_trajectory(move_in[::-1][1:] + [approach[-1]])
    return ("Grab finished: " if ok else "Grab stopped while backing out: ") + result + log + back_log

# full drop off sequence: approach and move in the same way as a grab, open, then back out
# the grabber keeps its current state until the target is reached
# target_pitch and roll are in radians. returns a message to print
def drop_off(target_pos: np.ndarray, target_pitch: float, roll: float) -> str:
    plan = approach_trajectory(target_pos, target_pitch, move_pos_step, move_pitch_step, joint_targets[:4])
    if plan is None:
        return "Cannot generate drop trajectory"
    approach, move_in = plan

    serial_io.write_move_joints([None, None, None, None, roll, None])
    response = serial_io.get_response()
    if serial_io.hardware_enabled() and not response[0].startswith("angles"):
        return "Drop stopped, could not set wrist roll: " + response[0]
    joint_targets[WRIST_ROLL] = roll

    ok, log = execute_trajectory(approach + move_in)
    if not ok:
        return "Drop stopped while moving to target" + log
    if not serial_io.hardware_enabled():
        time.sleep(.5) # letting the sim arm catch up before opening

    open_error = prep_grabber_grab()
    if open_error is not None:
        return "Drop stopped at target, could not open grabber: " + open_error

    # backing out the same way the arm came in
    ok, back_log = execute_trajectory(move_in[::-1][1:] + [approach[-1]])
    return ("Drop finished" if ok else "Drop stopped while backing out") + log + back_log

update_joints(home_pos)
serial_io.write_move_joints(joint_targets.tolist())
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
            error = str(joints_in_degrees(joint_targets))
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
            error = serial_io.get_response()[0]
            if error == "closing grabber" or not serial_io.hardware_enabled():
                joint_targets[GRABBER] = 0 # otherwise the next move would reopen the grabber

            # need to continuously receive current data if user requests a graph
            if send_live_current:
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
                    # typed angles are in degrees; the grabber value isn't an angle
                    value = float(args[0]) if index == GRABBER else math.radians(float(args[0]))
                    angle = value + (0 if absolute_angle else joint_targets[index])
                    angles_list = [(angle if i == index else None) for i in range(len(joint_names))]
                    joint_targets[index] = angle
                
                    # updating end effector position
                    cur_target_pos, cur_target_pitch = calc_fk(joint_targets)

                    serial_io.write_move_joints(angles_list)

                except ValueError:
                    error = ("Invalid move angle args: " + str(args))
                
        elif cmd == "calc_cur_coord":
            pos, pitch = calc_fk(joint_targets)
            error = "target: " + str(cur_target_pos) + ", " + str(math.degrees(cur_target_pitch)) + " \nfk: (" + str(pos[0]) + ", " +  str(pos[1]) + ", " + str(pos[2]) + ", " + str(math.degrees(pitch))


        # moves the joints straight to their home angles, which works from any position
        # wrist roll and grabber keep their values
        elif cmd == "home":
            ok, log = execute_trajectory(linear_angle_trajectory(joint_targets[:4], home_pos[:4], move_pitch_step))
            error = ("Trajectory successful; " if ok else "Trajectory stopped; ") + log

        # moving end effector to an absolute pose (meters and degrees) with inverse kinematics
        # move_linear: the end effector follows a straight line
        # move: the joints go straight to their final angles, so the end effector swings in an arc
        elif cmd == "move_linear" or cmd == "move":
            if len(args) != 4:
                error = "Invalid " + cmd + " args: " + str(args)
            else:
                end_target_pos = np.array(args[:3], dtype=float)
                end_target_pitch = math.radians(float(args[3]))
                if cmd == "move":
                    end_angles = calc_ik(end_target_pos, end_target_pitch, joint_targets[:4])
                    trajectory = linear_angle_trajectory(joint_targets[:4], end_angles, move_pitch_step) if end_angles is not None else None
                else:
                    trajectory = linear_pos_trajectory(cur_target_pos, cur_target_pitch, end_target_pos, end_target_pitch, move_pos_step, move_pitch_step, joint_targets[:4])
                if trajectory is None:
                    error = "cannot generate trajectory"

                else:
                    ok, log = execute_trajectory(trajectory)
                    error = ("Trajectory successful; " if ok else "Trajectory stopped; ") + log

        # grab <x> <y> <z> <pitch> <roll>: absolute target in meters and degrees
        # drop takes the same arguments: it moves in the same way, then opens and backs out
        # pitch 180 moves in from the top, pitch 90 moves in from the side
        elif cmd == "grab" or cmd == "drop":
            if len(args) != 5:
                error = "Invalid " + cmd + " args: " + str(args)
            else:
                try:
                    pose = [float(arg) for arg in args]
                except ValueError:
                    pose = None

                if pose is None:
                    error = "Invalid " + cmd + " args: " + str(args)
                elif not contains(math.radians(pose[4]), wrist_roll_limits):
                    error = "Roll out of range: " + str(args[4])
                else:
                    sequence = pick_up if cmd == "grab" else drop_off
                    error = sequence(np.array(pose[:3]), math.radians(pose[3]), math.radians(pose[4]))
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


