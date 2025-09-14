"""
This is test code for completing the milestone 

"""
#----------------------------------------
# Initialisation
#----------------------------------------
import numpy as np
import pandas as pd
from numpy import cos, sin, pi
from time import sleep
from robodk.robolink import *
import robodk.robomath as rm

import tools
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



###### Task A ######
 
