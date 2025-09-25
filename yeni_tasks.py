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
# Joint Point Defintion
#----------------------------------------

# Task P 
J_point_P = [6.17, -78.80, -34.44, -155.36, 87.31, 5.75]
J_point2_P = [105.06, -78.79, -34.43, -155.35, 87.30, 5.75]
J_point3_P = [236.73, -78.79, -34.43, -155.35, 87.30, 270.00]
#----------------------------------------
# Homogeneous Transforms Calculations
#----------------------------------------


#----------------------------------------
# HT Point Calculation
#----------------------------------------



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


# Task O 
# Use the mazzer tool to unlock the rancilio scale 
tls.mazzer_tool_attach_r_ati()
UR5.MoveJ(J_point_P, blocking=True)
UR5.MoveJ(J_point2_P, blocking=True)
UR5.MoveJ(J_point3_P, blocking=True)


# UR5.MoveJ(RDK.Item("Home_R", ITEM_TYPE_TARGET), True)


# Task P
# Use the Mazzer tool to operate the Rancilio hot water switch until the scale reports
# 32±0.1g of water has been dispensed in the cup.


# tls.mazzer_tool_attach_r_ati()
# UR5.MoveJ(J_point_P, blocking=True)
# UR5.MoveJ(J_point2_P, blocking=True)
# UR5.MoveJ(J_point3_P, blocking=True)
# UR5.MoveJ(RDK.Item("Home_R", ITEM_TYPE_TARGET), True)


# Task Q
# Use the Mazzer tool to lock the Rancilio Scale.

# Task R
# Use the cup tool to carefully pick up the cup of coffee and place it in the customer zone.

# Task S
# Remove the Rancilio tool from the group head

# Task T
# Position the Rancilio tool over the Rancilio Tool Cleaner fixture silicone brush, and
# actuate for 5s.

# Task U
# Position the Rancilio tool over the Rancilio Tool Cleaner fixture bristle brush, and
# actuate for 5s.

# Task V
# Return the Rancilio tool to the tool stand 
