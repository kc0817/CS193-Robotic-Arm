import os
import queue
import re
import threading
import time

import numpy as np
import sounddevice as sd
from commands import parse_voice
from constants import MODEL_NAME, WHISPER_SAMPLE_RATE
from faster_whisper import WhisperModel

os.environ["HF_HUB_DISABLE_SYMLINKS_WARNING"] = "1"

"""
the entire reason why I designed this queue based communication protocol is because
I wanted to make adding and removing new input sources very easy, because I knew
that I was going to start with just the command line, and try to upgrade to controller
input. Also this way, if I ever create GUI input or a hand tracking algorithm to 
control the arm, the input source is isolated from the actual command checking logic
"""
cmd_q = queue.Queue()


def clean_up_whisper(text: str) -> str:
    """
    Lowercase the text, remove the word "slash" and punctuation at the end of words,
    and replace commas and dashes with spaces (but keep minus signs and decimal points).
    """
    text = text.lower().replace(",", " ")
    text = re.sub(r"(?<!\S)-\s+(?=\.?\d)", "-", text) # "- 5" -> "-5"
    # a dash is a minus sign only if it starts a number, so "move-linear" is split but "-5" isn't
    text = re.sub(r"(?<=\S)-|-(?!\.?\d)", " ", text)
    text = re.sub(r"\bslash\b", "", text)
    text = re.sub(r"[.!?]+(?=\s|$)", "", text) # "e. 10." -> "e 10", but "0.2" is kept
    return " ".join(text.split()) # collapse any leftover double spaces


def send_command(cmd: str, args: list[str]) -> None:
    """Put a command on the queue and wait until the gatekeeper has finished it."""
    done = threading.Event()
    cmd_q.put((cmd, args, done))
    done.wait()


def record_until_enter() -> np.ndarray:
    """Record from the default mic until enter is pressed, and return mono float32 audio."""
    chunks: list[np.ndarray] = []

    # sounddevice calls this on its own thread every time it has a new chunk of audio
    def save_chunk(indata, frames, time_info, status):
        if status:
            print(status)
        chunks.append(indata.copy()) # sounddevice reuses indata, so it has to be copied

    with sd.InputStream(samplerate=WHISPER_SAMPLE_RATE, channels=1, dtype="float32", callback=save_chunk):
        input("recording, press enter to stop")

    if not chunks:
        return np.zeros(0, dtype="float32")
    return np.concatenate(chunks).flatten()


def run_voice_command(model: WhisperModel) -> None:
    """Record and transcribe speech, then run it if it's a valid command."""
    audio = record_until_enter()
    if len(audio) == 0:
        print("no audio recorded")
        return

    start_time = time.time()
    seg, info = model.transcribe(audio, beam_size=1)
    text = clean_up_whisper(" ".join(s.text.strip() for s in seg))
    end_time = time.time()
    print(text)
    print("whisper model: " + MODEL_NAME + " | time: " + str(end_time - start_time))

    parsed = parse_voice(text)
    if parsed is not None:
        send_command(*parsed)
    else:
        print("not a valid command: " + text)


def read_terminal_input():
    model = WhisperModel(MODEL_NAME, device="cpu", compute_type="int8")
    print("type a command, or press enter on an empty line to start recording a voice command")
    while True:
        data = input(">").split()
        if data:
            send_command(data[0], data[1:])
            continue

        # enter on an empty line starts a recording
        try:
            run_voice_command(model)
        except Exception as e:
            # ex: no mic. catching it so this thread stays alive
            print(f"voice command failed: {type(e).__name__}: {e}")

# def read_gamepad_input():
#     # The imports are only in the scope of this function because there's no need 
#     # for the read_terminal_input function to also refer to these modules
#     import os
#     import time
#     os.environ['PYGAME_HIDE_SUPPORT_PROMPT'] = "1" # so pygame won't print msgs on startup

#     import pygame
#     from dotenv import load_dotenv
    
#     load_dotenv()
#     set_dt = 1 / float(os.getenv("FPS"))
#     max_pos_speed = float(os.getenv("MAX_POS_SPEED"))
#     max_pitch_speed = float(os.getenv("MAX_PITCH_SPEED"))
    
#     pygame.init()
#     pygame.joystick.init()
        
#     gamepad = None
#     joystick_deadband_sqrd = .01 # to mitigate stick drift
#     grabber_state = 0

#     prev_nanos = time.time_ns()
#     prev_button0_pressed = False

#     while True:
#         # frame rate check
#         cur_nanos = time.time_ns()
#         dt = (cur_nanos - prev_nanos) / 1e9
#         sleep_time = set_dt - dt
#         if sleep_time > 0:
#             time.sleep(sleep_time)
#         prev_nanos = cur_nanos

#         for event in pygame.event.get():
#             if event.type == pygame.JOYDEVICEADDED:
#                 print("gamepad found")
#                 gamepad = pygame.joystick.Joystick(event.device_index)
            
#         if gamepad is not None:

#             # button 0 is my gamepad's A button
#             if gamepad.get_button(0):
#                 if not prev_button0_pressed:
#                     prev_button0_pressed = True
#                     grabber_state = 0 if grabber_state == 1 else 1
#                     cmd_q.put(("G", "g", [grabber_state, "abs"]))
#             else:
#                 prev_button0_pressed = False
            
#             # left joystick x, y, and right joystick y
#             lx = gamepad.get_axis(0)
#             ly = -gamepad.get_axis(1)
#             ry = -gamepad.get_axis(4)

#             # move_cmd is defined as: [x, y, z, pitch] to offset the end effector pos
#             move_cmd = [0, 0, 0, 0]
#             moved = False
#             if lx ** 2 + ly ** 2 > joystick_deadband_sqrd:
#                 move_cmd[0] = lx * max_pos_speed * dt
#                 move_cmd[1] = ly * max_pos_speed * dt
#                 moved = True
#             if ry**2 > joystick_deadband_sqrd:
#                 move_cmd[2] = ry * max_pos_speed * dt
#                 moved = True
            
#             _, hy = gamepad.get_hat(0)
#             if hy != 0:
#                 move_cmd[3] = hy * max_pitch_speed * dt
#                 moved = True

#             if moved:
#                 cmd_q.put(("move_linear", move_cmd))