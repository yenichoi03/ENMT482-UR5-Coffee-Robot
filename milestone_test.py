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
                        [0,  cos(theta_rads), sin(theta_rads)],
                        [0, -sin(theta_rads), cos(theta_rads)],
                        ])
    return rotation



#----------------------------------------
# Retrieving Robot Coordinates
#----------------------------------------

# file = pd.read_excel('points.xlsx', sheet_name = 'robot_3')

coords = points.get_points()










# mazzerscale
Rotation_mazzerscale_world = points.coordinateFrameMatrix2point(coords[6], coords[7], coords[27], coords[28] , rotation_axis = 0)
T_mazzerscale_world = points.HomogeneousTransform(Rotation_mazzerscale_world.T, coords[6])

# mazzertool
mazzertool_rotation = points.get_rotation_matrix('z', 50)
T_mazzerpointer_mastertool = points.HomogeneousTransform(mazzertool_rotation, coords[51])

T_mazzerlockleverright_mazzerscale = points.HomogeneousTransform(np.identity(3), coords[31])

T_point_A_np = T_mazzerscale_world @ T_mazzerlockleverright_mazzerscale @ la.inv(T_mazzerpointer_mastertool)

T_point_A = rm.Mat(T_point_A_np.tolist())

print(T_point_A_np)
J_intermediatepoint = [-11.021151, -108.791889, -88.973377, -72.233102, 89.999439, -156.021151]


print(f"point A: {T_point_A}")
#----------------------------------------
# Set up Robot
#----------------------------------------
  

RDK = Robolink()
RDK.setRunMode(RUNMODE_SIMULATE)
UR5 = RDK.Item("UR5", ITEM_TYPE_ROBOT)

tls = tools.Tools(RDK)



# reset the sim
robot_program = RDK.Item("Reset_Simulation_R", ITEM_TYPE_PROGRAM)
robot_program.RunCode()
robot_program.WaitFinished()

#start code here

#pick up mazzer tool
tls.mazzer_tool_attach_r_ati()

time.sleep(1)

###### Task A ######

UR5.MoveJ(J_intermediatepoint, blocking=True)

time.sleep(1)

UR5.MoveL(T_point_A, blocking=False)

# [    -0.968397,     0.249412,     0.000026,   394.267550 ;
#       0.249412,     0.968397,    -0.000015,   298.130142 ;
#      -0.000029,    -0.000008,    -1.000000,   365.549240 ;
#       0.000000,     0.000000,     0.000000,     1.000000 ];
