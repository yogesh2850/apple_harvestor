# Copyright 1996-2022 Cyberbotics Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""
Demonstration of inverse kinematics using the "ikpy" Python module.

This script runs inside the Webots robot simulator (as a Supervisor controller).
It:
  1. Exports the robot's URDF description from Webots at runtime.
  2. Builds an ikpy kinematic chain from that URDF.
  3. Solves inverse kinematics (IK) for a hard-coded target position.
  4. Sends the resulting joint angles to the simulated arm motors.
  5. Plots both the initial and target arm configurations with matplotlib.
"""

import sys
import tempfile

# ikpy provides analytical/numerical inverse kinematics for serial chains.
try:
    import ikpy
    from ikpy.chain import Chain
except ImportError:
    sys.exit('The "ikpy" Python module is not installed. '
             'To run this sample, please upgrade "pip" and install ikpy with this command: "pip install ikpy"')

import math
from controller import Supervisor  # Webots Python API

# Require ikpy >= 3.0 for the API used below
if ikpy.__version__[0] < '3':
    sys.exit('The "ikpy" Python module version is too old. '
             'Please upgrade "ikpy" Python module to version "3.0" or newer with this command: "pip install --upgrade ikpy"')


# Maximum IK solver iterations – kept low (4) for real-time performance;
# increase for higher accuracy at the cost of more compute per step.
IKPY_MAX_ITERATIONS = 4

# --- Webots initialisation ---
# Supervisor is a special Webots controller that can inspect/modify the scene.
supervisor = Supervisor()

# timeStep: simulation step in milliseconds.
# Multiplying by 4 runs the controller at 1/4 the base physics rate.
timeStep = int(4 * supervisor.getBasicTimeStep())

# --- Build the kinematic chain from the robot's URDF ---
# Webots can export its current robot model as a URDF string.
# We write it to a temporary file so ikpy's file-based loader can read it.
filename = None
with tempfile.NamedTemporaryFile(suffix='.urdf', delete=False) as file:
    filename = file.name
    file.write(supervisor.getUrdf().encode('utf-8'))

# active_links_mask: tells ikpy which joints to treat as actuated.
# Index 0 and 7 (base and end-effector dummy links) are fixed; links 1-6 are active.
armChain = Chain.from_urdf_file(filename, active_links_mask=[False, True, True, True, True, True, True, False])

# --- Initialise motors and encoders ---
# Iterate over every link in the chain; only links whose name contains
# "motor" correspond to real Webots motor devices.
motors = []
for link in armChain.links:
    if 'motor' in link.name:
        motor = supervisor.getDevice(link.name)
        motor.setVelocity(0.5)          # cap joint speed to 0.5 rad/s
        position_sensor = motor.getPositionSensor()
        position_sensor.enable(timeStep) # enable encoder readback
        motors.append(motor)

# --- Alternative: use camera-based object recognition to get target coords ---
# Uncomment the lines below to drive the IK from a recognised object instead
# of the hard-coded targets defined further down.
#recognized_objects = camera.getRecognitionObjects() # Refer to the recognition section is Webots doc for more info on this
#target = recognized_objects[0].get_position() # This is the position of the target in camera coordinates

# --- Scene nodes ---
# 'TARGET' is a Webots DEF node whose position can optionally be used as the IK goal.
target = supervisor.getFromDef('TARGET')
arm = supervisor.getSelf()  # reference to the arm robot node itself

# --- Predefined target positions [x, y, z] in metres (world frame) ---
# Each variable represents a different apple/pick position that can be
# passed to the IK solver.  Currently target4 is used.
target1 = [1,   1,    0.9]
target2 = [2,  -0.5,  1.65]
target3 = [3,   0.5,  1.2]
target4 = [1.8, 1.7,  1.31]
target5 = [-1.3,-1.5, 1.35]
target6 = [-1.4, 1.6, 1.35]

# --- Inverse kinematics solve ---
# initial_position: current joint angles read from encoders, padded with
# zeros for the fixed base and end-effector links (required by ikpy).
initial_position = [0] + [m.getPositionSensor().getValue() for m in motors] + [0]

# armChain.inverse_kinematics() returns a joint-angle vector (radians) that
# places the end-effector at target4 within IKPY_MAX_ITERATIONS steps.
ikResults = armChain.inverse_kinematics(target4, max_iter=IKPY_MAX_ITERATIONS, initial_position=initial_position)

# Print solved angles in degrees for easy inspection
print("The angles of each joints are : ", list(map(lambda r:math.degrees(r),ikResults.tolist())))

# Forward kinematics verification: compute where the arm actually ends up
# given the solved angles and compare with the desired target.
real_frame = armChain.forward_kinematics(ikResults)
print("The transformation matrix: ")
print(real_frame)
print("Computed position vector : %s, original position vector : %s" % (real_frame[:3, 3], target4))


# --- Send joint commands to the simulated arm ---
# ikResults[0] is the fixed base offset; motors[0..2] map to ikResults[1..3].
for i in range(3):
    motors[i].setPosition(ikResults[i + 1])

# Joints 4 and 5 use coupling constraints to keep the wrist level:
#   - motor[4] compensates for the combined pitch of joints 2 and 3.
#   - motor[5] controls the final wrist rotation.
motors[4].setPosition(-ikResults[2] - ikResults[3])
motors[5].setPosition(ikResults[5])


# --- 3-D visualisation with matplotlib ---
import matplotlib.pyplot
from mpl_toolkits.mplot3d import Axes3D
ax = matplotlib.pyplot.figure().add_subplot(111, projection='3d')

# Plot the arm in its initial (pre-IK) configuration
armChain.plot(initial_position, ax, target=ikResults)

# Plot the arm in the IK-solved (post-move) configuration
armChain.plot(ikResults, ax, target=ikResults)

matplotlib.pyplot.show()
