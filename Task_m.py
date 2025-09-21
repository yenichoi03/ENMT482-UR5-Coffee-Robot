# ----------------------------------------
# Initialisation
# ----------------------------------------
import numpy as np
import pandas as pd
from numpy import cos, sin, pi
import numpy.linalg as la
from time import sleep
from robodk.robolink import *
import robodk.robomath as rm

import tools
import points 



THETA = (90 * pi) / 180
# ----------------------------------------
# Rotation Matrices
# ----------------------------------------


def Z_rotation(theta_z):
    """Takes an angle in degrees to product a rotation matrix about z"""

    theta_z = theta_z * pi / 180
    rotation = np.array(
        [
            [cos(theta_z), -sin(theta_z), 0],
            [sin(theta_z), cos(theta_z), 0],
            [0, 0, 1],
        ]
    )
    return rotation


def Y_rotation(theta_y):
    """Takes an angle in degrees to product a rotation matrix about z"""

    theta_y = theta_y * pi / 180
    rotation = np.array(
        [
            [cos(theta_y), 0, sin(theta_y)],
            [0, 1, 0],
            [-sin(theta_y), 0, cos(theta_y)],
        ]
    )
    return rotation


def X_rotation(theta_x):
    """Takes an angle in degrees to product a rotation matrix about z"""

    theta_x = theta_x * pi / 180
    rotation = np.array(
        [
            [1, 0, 0],
            [0, cos(theta_x), -sin(theta_x)],
            [0, sin(theta_x), cos(theta_x)],
        ]
    )
    return rotation


# ----------------------------------------
# Intermediate Point
# ----------------------------------------
loc_pt_19 = np.array([-9.60, 70.80, -38.70]).T  
loc_pt_18 = np.array([-10.70, 70.70, -72.30]).T
t_offset = np.array([-589.90, -221.10, 212.90]).T   # Translation offset from CD_PRIME to UR base
# ----------------------------------------
# Homogeneous Transforms Calculations
# ----------------------------------------

# Cup dispenser prime in cup dispenser coordinates
CD_T_CD_PRIME = np.array([[0, 0, 1, 0], 
                          [0, 1, 0, 0], 
                          [-1, 0, 0, 0], 
                          [0, 0, 0, 1]])

# Cup dispenser prime in cup dispenser coordinates
CD_PRIME_T_CD = np.array([[0, 0, -1, 0], 
                          [0, 1, 0, 0], 
                          [1, 0, 0, 0], 
                          [0, 0, 0, 1]])

# Cup dispenser in UR coordinates
UR_T_CS = np.array([[0, 0, -1, -590], 
                    [0, 1, 0, -221], 
                    [1, 0, 0, 212], 
                    [0, 0, 0, 1]])

CDPRIME_T_pt19 = points.HT(np.array([[0,0,-1],[0,1,0],[1,0,0]]).T, loc_pt_19)
CDPRIME_T_pt18 = points.HT(np.array([[0,0,-1],[0,1,0],[1,0,0]]).T, loc_pt_18)

# Transform from CD_PRIME to UR frame
UR_T_CSPrime = points.HT(CD_PRIME_T_CD[:3,:3], np.zeros((3,1)))

# Add the offset in UR frame
UR_offset = points.HT(np.eye(3), t_offset)

# ----------------------------------------
# HT Point Calculation 
# ----------------------------------------
CSPrime_pt_19_HT = UR_T_CS @ UR_T_CSPrime @ CDPRIME_T_pt19 @ UR_offset
CSPrime_pt_18_HT = UR_T_CS @ UR_T_CSPrime @ CDPRIME_T_pt18 @ UR_offset

CSPrime_pt_19_RDK = rm.Mat(CSPrime_pt_19_HT.tolist())
CSPrime_pt_18_RDK = rm.Mat(CSPrime_pt_18_HT.tolist())


# ----------------------------------------
# Set Up Robot
# ----------------------------------------
RDK = Robolink()
RDK.setRunMode(RUNMODE_SIMULATE)
UR5 = RDK.Item("UR5", ITEM_TYPE_ROBOT)
tls = tools.Tools(RDK)

robot_program = RDK.Item("Reset_Simulation_R", ITEM_TYPE_PROGRAM)
robot_program.RunCode()
robot_program.WaitFinished()

# ----------------------------------------
# Task M
# ----------------------------------------

tls.mazzer_tool_attach_l_ati()
time.sleep(1)

###### Task M ######

UR5.MoveJ(CSPrime_pt_19_RDK, blocking=True)

# time.sleep(1)

# UR5.MoveL(T_point_A, blocking=False)

# time.sleep(1)

# UR5.MoveL(T_point_B, blocking=False)

# time.sleep(1)

# UR5.MoveL(T_point_B, blocking=False)
