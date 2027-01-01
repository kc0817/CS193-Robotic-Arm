import math

import numpy as np

set_dt = 1 / 60
move_pos_step = .01
move_pitch_step = math.radians(5)
ARDUINO_VID = 0x2341

# used parallel lists to store joint data for simplicity
# every joint angle in this program is in radians; the grabber (index 5) is a 0-1 open/close amount, not an angle.
# angles are only converted to degrees at the edges: typed commands, printed output, and command_io's move messages
GRABBER = 5
WRIST_ROLL = 4
joint_names: list[str] = ["t", "s", "e", "wp", "wr", "g"]


ARM_PLANE_OFFSET = .00495 - .01845
SHOULDER_HEIGHT = .0480 + .0514
link_lengths = np.array([.1828, .1218, .01975 + .09989])
joint_limits = np.array([[-1.431, 1.431], [-1.304, 1.478], [-.777, 2.068], [-1.335, 1.510]])
wrist_roll_limits = np.array([-1.431, 1.431])

# grab command distances, in meters
STANDOFF_DIST = .06 # buffer distance from the actual target

# whisper model sizes
TINY = "tiny.en"
BASE = "base.en"
SMALL = "small.en"
MODEL_NAME = TINY
WHISPER_SAMPLE_RATE = 16000 # the mic sample rate (this is what whisper was trained on)