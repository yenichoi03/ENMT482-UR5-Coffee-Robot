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



THETA = np.deg2rad(90)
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
J_pt = [-136.50, -105.00, -135.88, 50.83, 49.03, -139.79]

CD_P_SHUT = np.array([-9.60, 70.80, -38.70]).T  
CD_P_OPEN = np.array([-10.70, 70.70, -72.30]).T
t_offset = np.array([-589.90, -221.10, 212.90]).T   # Translation offset from CD_PRIME to UR base


# ----------------------------------------
# Homogeneous Transforms Calculations
# ----------------------------------------

# Cup dispenser in UR coordinates
UR_T_CD = np.array([[0, 0, -1, -589.90],
                    [0, 1,  0, -221.10],
                    [1, 0,  0,  212.90],
                    [0, 0,  0,    1.   ]])

# Cup dispenser prime in cup dispenser coordinates
CD_T_CD_PRIME = np.array([[0, 0, 1, 0],
                          [0, 1, 0, 0],
                          [-1,0, 0, 0],
                          [0, 0, 0, 1]])

# Cup dispenser prime in cup dispenser coordinates
CD_PRIME_T_CD = np.array([[0, 0, -1, 0],
                          [0, 1,  0, 0],
                          [1, 0,  0, 0],
                          [0, 0,  0, 1]])

# Mazzer tool in TCP coordinates
TCP_T_MT = points.HT(Z_rotation(-50),np.zeros((3,1)))

CD_PRIME_T_SHUT = points.HT(np.array([[0,0,1],[0,1,0],[-1,0,0]]).T, CD_P_SHUT) # Need to check the rotation matrices of this
CD_PRIME_T_OPEN = points.HT(np.array([[0,0,1],[0,1,0],[-1,0,0]]).T, CD_P_OPEN)

# Transform from CD_PRIME to UR frame
UR_T_CD_PRIME = points.HT(CD_PRIME_T_CD[:3,:3], t_offset)


# ----------------------------------------
# HT Point Calculation 
# ----------------------------------------

UR_T_TCP_SHUT = rm.Mat((UR_T_CD @ CD_T_CD_PRIME @ CD_PRIME_T_SHUT @ np.linalg.inv(TCP_T_MT)).tolist())
UR_T_TCP_OPEN = rm.Mat((UR_T_CD @ CD_T_CD_PRIME @ CD_PRIME_T_OPEN @ np.linalg.inv(TCP_T_MT)).tolist())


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


UR5.MoveJ(J_pt, blocking=True)
time.sleep(1)

UR5.MoveJ(UR_T_TCP_SHUT, blocking=False)
time.sleep(1)

UR5.MoveL(UR_T_TCP_OPEN, blocking=False)
time.sleep(1)

# UR5.MoveL(T_point_B, blocking=False)
