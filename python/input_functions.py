import queue

"""
the entire reason why I designed this queue based communication protocol is because
I wanted to make adding and removing new input sources very easy, because I knew
that I was going to start with just the command line, and try to upgrade to controller
input. Also this way, if I ever create GUI input or a hand tracking algorithm to 
control the arm, the input source is isolated from the actual command checking logic
"""
cmd_q = queue.Queue()


def read_terminal_input():
    import threading
    while True:
        data = input(">").split(" ")
        
        done = threading.Event()
        cmd_q.put((data[0], data[1:], done))
        done.wait() # wait until event has finished before asking for user input again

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