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
J_pt_1 = [118.73, -79.69, 27.53, -37.84, -90.00, -206.18]
J_pt_2 = [-1.40, -79.69, 27.53, -37.84, -90.00, -206.18]
J_pt_hover = [8.52, -91.54, 120.28, -29.54, 98.53, 75.30]
J_pt_shut = [7.22, -89.57, 123.30, -34.53, 97.23, 75.32]
J_pt_open = [7.93, -93.42, 127.10, -34.47, 97.95, 75.31]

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
TCP_T_MT = points.HT(Z_rotation(-50), np.zeros((3,1)))


# CD_PRIME_T_SHUT = points.HT(np.array([[0,0,1],[0,1,0],[-1,0,0]]).T, CD_P_SHUT) # Need to check the rotation matrices of this
# CD_PRIME_T_OPEN = points.HT(np.array([[0,0,1],[0,1,0],[-1,0,0]]).T, CD_P_OPEN)

CD_PRIME_T_CD_SHUT = CD_PRIME_T_CD @ points.HT(np.identity(3), CD_P_SHUT) # Need to check the rotation matrices of this
CD_PRIME_T_CD_OPEN = CD_PRIME_T_CD @ points.HT(np.identity(3), CD_P_OPEN)

# The point that the cup dispenser shuts in the mazzer tool frame 
MT_T_CD_SHUT = points.HT(np.identity(3), (np.array([[0,0,102.82]])).T)

# Transform from CD_PRIME to UR frame
UR_T_CD_PRIME = points.HT(np.identity(3), t_offset)


# ----------------------------------------
# HT Point Calculation 
# ----------------------------------------

UR_P_SHUT = rm.Mat((UR_T_CD_PRIME @ CD_PRIME_T_CD_SHUT @ np.linalg.inv(MT_T_CD_SHUT).tolist() @ np.linalg.inv(TCP_T_MT)).tolist())
UR_P_OPEN = rm.Mat((UR_T_CD_PRIME @ CD_PRIME_T_CD_OPEN @ np.linalg.inv(MT_T_CD_SHUT).tolist() @ np.linalg.inv(TCP_T_MT)).tolist())

# UR_P_SHUT = rm.Mat((UR_T_CD @ CD_T_CD_PRIME @ CD_PRIME_T_CD_SHUT @ np.linalg.inv(TCP_T_MT)).tolist())
# UR_P_OPEN = rm.Mat((UR_T_CD @ CD_T_CD_PRIME @ CD_PRIME_T_CD_OPEN @ np.linalg.inv(TCP_T_MT)).tolist())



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

tls.mazzer_tool_attach_r_ati()
time.sleep(1)


UR5.MoveJ(J_pt, blocking=True)
time.sleep(1)

UR5.MoveJ(UR_P_SHUT, blocking=False)
time.sleep(1)

UR5.MoveL(UR_P_OPEN, blocking=False)
time.sleep(1)



# ----------------------------------------
# Cheat way 
# ----------------------------------------
# UR5.MoveJ(J_pt_1, blocking=True)
# time.sleep(1)
# UR5.MoveJ(J_pt_2, blocking=True)
# time.sleep(1)
# UR5.MoveJ(J_pt_hover, blocking=True)
# time.sleep(1)
# UR5.MoveL(J_pt_shut, blocking=True)
# time.sleep(1)
# UR5.MoveL(J_pt_open, blocking=True)
# time.sleep(1)
