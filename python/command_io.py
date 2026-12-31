import math
import queue
import time
from collections.abc import Sequence

import serial
import serial.tools.list_ports
from serial.serialutil import SerialException

"""
A wrapper that handles reading and writing commands to arduino and writing commands to mujoco sim

I created this wrapper because there are 2 pipes of data transfer in this program:
The first is between the input source and the gatekeeper
The second is the serial connection between the gatekeeper and the Arduino script

This wrapper handles the second pipe
"""
class Command_IO:
    def __init__(self, VID: int, enabled=True, sim_queue = None, sim_response_queue = None):
        self.port = None
        self.enabled = enabled
        self.sim_queue = sim_queue
        self.sim_response_queue = sim_response_queue

        if self.enabled:
            # searching through all serial ports on this computer to find matching VID
            for p in serial.tools.list_ports.comports():
                if p.vid == VID:
                    print(p.device, "|", p.description, "|", p.vid, p.pid)
                    try:
                        self.port = serial.Serial(p.device)
                    except SerialException:
                        raise RuntimeError("Port taken by another device")
                    break
                
            if self.port == None:
                raise RuntimeError("No port found")
        else:
            print("Serial IO disabled")

    def write_raw(self, cmd):
        if self.enabled:
            self.port.write((cmd + "\n").encode())

    def write_get_angles(self):
        if self.enabled:
            self.port.write(b"get_angles\n")
    def write_stop(self):
        if self.enabled:
            self.port.write(b"stop\n")
    def write_start(self):
        if self.enabled:
            self.port.write(b"start\n")
    
    def write_speed(self, joint_name: str, mult: float):
        if self.enabled:
            self.port.write(("speed " + joint_name + " " + str(mult) + "\n").encode())
    
    def write_change_port(self, from_port: int, to_port: int):
        if self.enabled:
            self.port.write(("ch_port " + str(from_port) + " " + str(to_port) + "\n").encode())
    
    def write_check_grabber_current(self):
        if self.enabled:
            self.port.write(b"check_grabber_current\n")
    def write_grabber_current_close(self, send_current: bool):
        if self.enabled:
            self.port.write(("gc" + (" send_current" if send_current else "") + "\n").encode())
        self.close_sim_grabber()

    def close_sim_grabber(self):
        if self.sim_queue is not None:
            self.sim_queue.put("move " + self.format_angles([None, None, None, None, None, 0]))

    def close_grabber_blocking(self) -> str:
        """
        closes the grabber with current sensing and waits for the result:
        "grasped", "empty" (closed on nothing), "timeout", or an error message from the Arduino.
        if hardware is disabled, the sim checks the grip instead,
        and "simulated" means there was no sim or grabbable object to check
        """
        self.close_sim_grabber()
        if self.enabled:
            self.port.write(b"gc blocking\n")
            return self.get_response()[0]
        time.sleep(1) # giving the sim grabber time to close
        return self.check_sim_grip()

    def check_sim_grip(self) -> str:
        if self.sim_queue is None or self.sim_response_queue is None:
            return "simulated"
        # throwing away any late answer to an earlier check
        while not self.sim_response_queue.empty():
            self.sim_response_queue.get()
        self.sim_queue.put("check_grip")
        try:
            return self.sim_response_queue.get(timeout=2)
        except queue.Empty: # ex: the sim window was closed
            return "simulated"
    
    def write_lock_joint(self, joint_name: str):
        if self.enabled:
            self.port.write(("lock " + joint_name + "\n").encode())
    def write_unlock_joint(self, joint_name: str):
        if self.enabled:
            self.port.write(("unlock " + joint_name + "\n").encode())

    # the rest of the program works in radians, but the Arduino and the sim take degrees.
    # index 5 is the grabber's 0-1 open/close amount, which isn't an angle, so it's sent as is
    @staticmethod
    def format_angles(angles: Sequence[float | None]) -> str:
        out_str = ""
        for i, angle in enumerate(angles):
            if angle is not None:
                out_str += str(round(float(angle) if i == 5 else math.degrees(angle), 3))
            out_str += ","
        return out_str

    def write_move_joints(self, angles: Sequence[float | None]):
        """angles are in radians (except the grabber); None leaves that joint where it is"""
        out_str = "move " + self.format_angles(angles)
        if self.enabled:
            self.port.write((out_str + "\n").encode())
        if self.sim_queue is not None:
            self.sim_queue.put(out_str)
        
    def hardware_enabled(self):
        return self.enabled
    
    def write_blocking_move_joints(self, angles: Sequence[float | None]):
        """angles are in radians (except the grabber); None leaves that joint where it is"""
        out_str = "move_blocking " + self.format_angles(angles)
        if self.enabled:
            self.port.write((out_str + "\n").encode())
        if self.sim_queue is not None:
            self.sim_queue.put(out_str)
    
    def write_get_locks(self): 
        if self.enabled:
            self.port.write(b"get_locks\n")

    def get_response(self) -> list[str]:
        if self.enabled:
            # the protocol I designed is for Arduino to first send number of messages
            # and then send the actual messages
            # call strip to remove leading/trailing escape sequences and whitespace
            lines = int(self.port.readline().decode().strip())
            out = []
            for i in range(lines):
                out.append(self.port.readline().decode().strip())
            return out
        return ["serial disabled"]