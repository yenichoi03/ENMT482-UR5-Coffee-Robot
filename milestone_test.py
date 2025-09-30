"""
This is test code for completing the milestone 

"""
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
#----------------------------------------
# Helper Functions
#----------------------------------------

def Z_rotation(theta_z):
    """Takes an angle in degrees to product a rotation matrix about z"""

    theta_rads = theta_z * pi / 180 
    rotation = np.array([[cos(theta_rads), -sin(theta_rads), 0],
                        [sin(theta_rads),  cos(theta_rads), 0],
                        [0,             0,                  1],
                        ])
    return rotation


def Y_rotation(theta_y):
    """Takes an angle in degrees to product a rotation matrix about z"""

    theta_rads = theta_y * pi / 180 
    rotation = np.array([[cos(theta_rads), 0, sin(theta_rads)],
                        [               0, 1,               0],
                        [-sin(theta_rads), 0, cos(theta_rads)],
                        ])
    return rotation

def X_rotation(theta_x):
    """Takes an angle in degrees to product a rotation matrix about z"""

    theta_rads = theta_x * pi / 180 
    rotation = np.array([[1,               0,               0],
                        [0,  cos(theta_rads), -sin(theta_rads)],
                        [0, sin(theta_rads), cos(theta_rads)],
                        ])
    return rotation

#----------------------------------------
# Joint Point Defintion
#----------------------------------------

J_intermediatepoint = [91.891013, -100.368856, 112.670462, -12.301607, -27.498987, -37.820000]
J_intermediatepoint2 = [102.045953, -59.293004, 103.190639, -43.897636, -17.344047, -37.820000]



#----------------------------------------
# Homogeneous Transforms Calculations
#----------------------------------------

# file = pd.read_excel('points.xlsx', sheet_name = 'robot_3')
# coords = points.get_points()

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

# Mazzer tool in TCP coordinates
TCP_T_MT = points.HT(Z_rotation(-50),np.zeros((3,1)))

# Mazzer lock left locked position in mazzer scale coordinates
MZRSCL_T_PB_CLOSE = points.HT(np.array([[-1,0,0],[0,0,1],[0,1,0]]).T, np.array([[41.5,-59.53, -15]]).T)

PB_T_PB_ANGLE = points.HT(X_rotation(30), (np.zeros(3)).T)

# Push button in the mazzer tool coordinates
MT_T_PB = points.HT(np.identity(3), (np.array([[0,0,103]])).T)

MZRSCL_T_PB_OPEN = points.HT(np.array([[-1,0,0],[0,0,1],[0,1,0]]).T, np.array([[-20.5,-59.53 ,-15]]).T)


#----------------------------------------
# HT Point Calculation
#----------------------------------------

T_point_A_np = UR_T_MZRSCL @ MZRSCL_T_PB_CLOSE @ PB_T_PB_ANGLE @ la.inv(MT_T_PB) @ la.inv(TCP_T_MT)

T_point_B_np = UR_T_MZRSCL @ MZRSCL_T_PB_OPEN @ PB_T_PB_ANGLE @ la.inv(MT_T_PB) @ la.inv(TCP_T_MT)




#----------------------------------------
# HT Point Conversion
#----------------------------------------

T_point_A = rm.Mat(T_point_A_np.tolist())


T_point_B = rm.Mat(T_point_B_np.tolist())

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

#pick up mazzer tool
tls.mazzer_tool_attach_l_ati()

time.sleep(1)

###### Task B ######

UR5.MoveJ(J_intermediatepoint, blocking=True)
UR5.MoveJ(J_intermediatepoint2, blocking=True)

time.sleep(1)

# UR5.MoveL(T_point_A, blocking=False)

# time.sleep(1)

# UR5.MoveL(T_point_B, blocking=False)

# time.sleep(1)

# UR5.MoveL(T_point_B, blocking=False)
