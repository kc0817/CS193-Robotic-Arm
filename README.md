# Robotic Arm 
A 5 DoF robotic arm with a gripper at the end to move small objects around 

## DISCLAIMER: 
- My first git push is relatively late because I spent around the first week ordering parts, CAD-ing the hardware, assembling and wiring the arm. Hopefully I don't lose points for this?

# The Problem 
I've always wanted to have my own robotic arm, because I think they are REALLY COOL. Especially the math to be implemented in the software to make the end effector move linearly. Also, I've worked a ton on the software side of robotics, but less so on the electrical side, and much less on the mechanical side. So, it seems obvious that in order to fill this gap of knowledge and to satiate my curiosity, I should make one. 
So I did.

# How It Works 
![System diagram](docs/system_diagram_new.png)

The software side of this arm is best understood as 3 parts:
- The data transfer between the input sources and the gatekeeper on the Python side of the serial connection
- The python command parsing at the gatekeeper
- The C++ command parsing and command execution in the Arduino arm_controller script

I've designed 2 input sources (command line input and gamepad input), and each one runs
on its own thread. And commands from that input source are placed on a queue for the gatekeeper.

The gatekeeper will continuously take commands off the queue, check them for validity, and then write the corresponding code to the serial connection. Apart from the inverse kinematics calculations, the gatekeeper doesn't handle any of the control system logic to actually move each joint to its desired angle.

The C++ command reads commands off the serial connection, checks each one for validity, and them performs the corresponding action associated with the command. There is a large variety of commands, ranging from moving joints to locking/unlocking joints. For moving joints, I implemented an interpolation algorithm to step the servos from the starting position to their ending position as a method of speed control. Joint locking and unlocking useful for the elbow, and wrist pitch joints, and holds their joint angle in the global coordinate frame constant. 

After the command is executed (or found invalid), the C++ script always sends a response beginning with the number of messages, and then the messages themselves. The python gatekeeper reads these messages, prints them, and then the cycle continues until the user commands "stop". 

# Tech Stack: 
Modules (python):
- math: to perform ceil and trig operations, and access constants like pi
- os and dotenv: to import config environment variables
- threading: to set up separate input threads so user input is isolated from command parsing & serial IO
- numpy: to store end effector target data, because ikpy interfaces with numpy arrays
- serial: to be used to read and write data from usb ports
- ikpy, an inverse kinematics library to calculate joint angles
- queue: to act as "mailboxes" between input threads and serial thread for communication
- matplotlib: to graph grabber current data

Libraries (C++):
- Servo.h: to command servos to a position
- Adafruit_INA219.h: to read current flow from a current sensor hooked up to the grabber servo
- initializer_list: so I can declare inline list arguments when calling writeBack()
- Wire.h: to read I2C data from the current sensor plugged into the Arduino in a testing script

Tools:
- uv: a package manager to handle dependency installation and version syncing
- git: for project version control
- VSCode & Arduino IDE: for coding and deploying to Arduino board

In this program, important config variables are stored as environment variables, and the program stores some global variables (like servo target positions, elapsed time since start), but most data is temporary and is created/destroyed during the execution of the program as local variables

# Setup
- Acquire my robotic arm (all of the hardware/electrical components)
- For Windows, install uv with: `powershell -ExecutionPolicy ByPass -c "irm https://astral.sh/uv/install.ps1 | iex"`
- For Mac/Linux, install uv with: `curl -LsSf https://astral.sh/uv/install.sh | sh`
- Close and reopen your terminal after installing uv
- Install git if you don't have it (ask Google "how to install git on my laptop")
- Clone this repo down onto your computer (`git clone https://github.com/kc0817/CS193-Robotic-Arm.git`)
- cd into the root folder and type `uv sync`
- From root folder, run `uv run python python/gatekeeper.py` to start program
- If you want gamepad input over the arm, you will need to connect your gamepad to your laptop via Bluetooth
- IF YOU DO NOT HAVE AN ARDUINO PLUGGED INTO YOUR COMPUTER, you HAVE to set enabled=False on line 40 of gatekeeper.py before running the script

# Roadmap:
- [x] Order servos, screws, zip ties, fuse and wires for power circuit, circuit boards, bearings
- [x] 3D model grabber and print
- [x] 3D model rest of arm and print
- [x] Order turret bearing, extra grabber servos, current sensor
- [x] Solder power circuit and wire robot
- [x] Write Arduino script to confirm successful wiring
- [x] Run system identification tests on all servos to calculate min/max pwms & min/max angles
- [x] Develop primitive C++ command parser to move joints to desired angle
- [x] Add more commands (start, stop, home, changing ports)
- [x] Develop primitive python program to relay commands from terminal to serial connection
- [x] Add failsafes in python program to handle exceptions and invalid user input
- [x] Add speed control over servos by interpolating between current and ending angle
- [x] Refactor python program to allow for generalized input sources (queue based system)
- [x] Write urdf model for arm and use ikpy to get simple inverse kinematics
- [x] Get gamepad input working to command end effector position using ik
- [x] Improve inverse kinematics by interpolating end effector target position
- [x] Integrate current sensor circuit into power circuit
- [x] Write testing scripts for current sensing to affirm hardware and electrical components work
- [x] Create and tune new grabber functionality to check current while closing
- [x] Add joint locking/unlocking as alternative to inverse kinematics
- [x] Add functionality to graph grabber current over time
- [ ] Finalize inverse kinematics algorithm, handle edge cases where user inputs unreachable position
- [ ] Polish gamepad input triggers, add alternatives to control joint angle as well

# Usage
There are a lot of different commands to control this arm through the command line:
- `start`: enables servo move commands
- `stop`: disables servo move commands
- `ch_port <from> <to>`: moves servo port
- `speed <joint_name> <mult>`: sets one joint's speed as a multiplier of its max speed (ex: `speed e 0.5` runs the elbow at half speed; capped at 10)
- `<joint_name> <angle> abs`: moves a joint, where joint_name is one of the following: `t`, `s`, `e`, `wr`, `wp`, `g`, (which corresponds to turret, shoulder, elbow, wrist roll, wrist pitch, grabber) and `angle` is the desired angle offset of the joint in degrees (if you want to specify an absolute angle, add `abs` as a third argument)
- `move_linear <x> <y> <z> <pitch>`: moves grabber to an absolute position in a straight line (x, y, z are in meters from the turret axis, pitch is in degrees: 180 points straight down and 90 is level)
- `move <x> <y> <z> <pitch>`: same as `move_linear`, but moves the joints straight to their final angles, so the grabber swings in an arc. works when the straight line isn't reachable
- `grab <x> <y> <z> <pitch> <roll>`: moves in on an absolute position (meters, from the turret axis) along the given pitch, closes the grabber, then backs out the way it came (reopening first if it didn't grab anything). pitch and roll are in degrees; pitch 180 approaches from the top and 90 from the side (ex: `grab 0.22 0 0.02 180 0`)
- `drop <x> <y> <z> <pitch> <roll>`: moves in on a position the same way as `grab`, opens the grabber, then backs out the way it came. takes the same arguments as `grab`
- `home`: moves the arm joints straight to their home angles (wrist roll and grabber keep their values)
- `gc`: auto closes grabber to grip object without stalling servo by periodically checking for current spikes
Gamepad map:
- left joystick controls end effector x and y
- right joystick y controls end effector z
- dpad up/down controls end effector pitch
- a button toggles grabber
Debugging commands:
- `get_angle`: retrieves joint data
- `check_current`: retrieves grabber current sensing data

# Demo
https://www.youtube.com/watch?v=xOjsYvr6W9U