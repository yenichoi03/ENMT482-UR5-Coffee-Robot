"""
This is test code for completing the milestone 

"""

# Initialisation

import numpy as np
from numpy import cos, sin, pi
from time import sleep
from robodk.robolink import *
import robodk.robomath as rm

import tools

RDK = Robolink()
RDK.setRunMode(RUNMODE_SIMULATE)
UR5 = RDK.Item("UR5", ITEM_TYPE_ROBOT)

tls = tools.Tools(RDK)

T_Master_Mazzer = np.array([[cos(50*pi/180), -sin(50*pi/180), 0, 0],
                            [sin(50*pi/180), cos(50*pi/180), 0, 0],
                            [0, 0, 1, 102.82],
                            [0,0,0,1]])


# reset the sim
robot_program = RDK.Item("Reset_Simulation_R", ITEM_TYPE_PROGRAM)
robot_program.RunCode()
robot_program.WaitFinished()

#start code here

#pick up mazzer tool
tls.mazzer_tool_attach_r_ati()



###### Task A ######
 
