#----------------------------------------
# Initialisation
#----------------------------------------
import numpy as np
import pandas as pd
from numpy import cos, sin, pi
import numpy.linalg as la
from time import sleep
from robodk.robolink import *
import robodk.robomath as rm

import tools
import points
from frames import Robot, Pose, Z_rotation, Y_rotation, X_rotation

# Defining all the intermediate points



TaskB1 = [91.891013, -100.368856, 112.670462, -12.301607, -27.498987, -37.820000]
TaskB2 = [102.045953, -59.293004, 103.190639, -43.897636, -17.344047, -37.820000]

# Defining all the Local Frames

# Mazzer Transform in UR Coordinates
UR_T_MZR = np.array([[ 8.620e-01,  2.070e-01, -4.630e-01,  5.021e+02],
                    [ 5.070e-01, -3.530e-01,  7.860e-01, -4.204e+02],
                    [ 0.000e+00,  9.120e-01,  4.090e-01,  3.174e+02],
                    [ 0.000e+00,  0.000e+00,  0.000e+00,  1.000e+00]])

# Mazzer Scale Transform in UR Coordinates
UR_T_MZRSCL = np.array([[   0.492,    0.871,    0.,     440.9  ],
                        [  -0.871,    0.492,   0.,    -274.4  ],
                        [   0.,       0.,       1.,      41.7  ],
                        [   0.,       0.,       0.,       1.   ]])


#----------------------------------------
# Points of Interest
#----------------------------------------

TaskA1 = Pose(UR_T_MZR, )
TaskB1 = [91.891013, -100.368856, 112.670462, -12.301607, -27.498987, -37.820000]
TaskB2 = [102.045953, -59.293004, 103.190639, -43.897636, -17.344047, -37.820000]
TaskB3 = Pose(UR_T_MZRSCL, points.HT(np.array([[-1,0,0],[0,0,1],[0,1,0]]).T, np.array([[41.5,-59.53, -15]]).T))
TaskB3.HTPoseLocal(rotation=X_rotation(30))

#----------------------------------------
# Defining the Robot Class
#----------------------------------------
robot = Robot()


#----------------------------------------
# Set up Robot
#----------------------------------------
  

RDK = Robolink()
RDK.setRunMode(RUNMODE_SIMULATE)
UR5 = RDK.Item("UR5", ITEM_TYPE_ROBOT)

tls = tools.Tools(RDK)

#----------------------------------------
# Reset Robot
#----------------------------------------

robot_program = RDK.Item("Reset_Simulation_R", ITEM_TYPE_PROGRAM)
robot_program.RunCode()
robot_program.WaitFinished()

#----------------------------------------
# Start Code here
#----------------------------------------


##### Task A #####
##### Task B #####
tls.mazzer_tool_attach_l_ati()
time.sleep(1)
robot.attach_tool("mazzer_tip")
time.sleep(1)
UR5.MoveJ(TaskB1, blocking=True)
time.sleep(1)
UR5.MoveJ(TaskB2, blocking=True)
time.sleep(1)
UR5.MoveL(robot.getCoordinates(TaskB3), blocking=True)
time.sleep(1)
TaskB3.HTPoseLocal(translation=np.array([40,0,0]))
time.sleep(1)
UR5.MoveL(robot.getCoordinates(TaskB3), blocking=True)
##### Task C #####
##### Task D #####
##### Task E #####
##### Task F #####
##### Task G #####
##### Task H #####
##### Task I #####
##### Task J #####
##### Task K #####
##### Task L #####
##### Task M #####
##### Task N #####
##### Task O #####
##### Task P #####
##### Task Q #####
##### Task R #####
##### Task S #####
##### Task T #####
##### Task U #####
##### Task V #####