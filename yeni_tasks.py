import numpy as np
from numpy import cos, sin, pi
import numpy.linalg as la
from time import sleep
from robodk.robolink import *
import robodk.robomath as rm
import math

import tools
import points as pt
import frames as fr



#----------------------------------------
# Joint Point Defintion
#----------------------------------------

# Task O 
J_pt = [-28.29, -75.85, -50.91, -143.28, 89.85, -173.46]
J_pt2_O = [-113.46, -75.85, -50.91, -143.28, 89.85, -173.46]
J_pt3_O = [-96.65, -116.26, -121.87, -93.85, 7.00, -63.04]
#----------------------------------------
# Homogeneous Transforms Calculations
#----------------------------------------

# Mazzer tool in TCP coordinates
TCP_T_MT = pt.HT(fr.Z_rotation(-50),np.zeros((3,1)))

# Task O
theta_O = math.atan2(8.68, 0.5)
translation_O = np.array([[-385.80, -330.20 ,41.70]]).T
RS_R_LVR = np.array([[0,0,1],[-1,0,0],[0,-1,0]]).T

# UR_T_RS = pt.HT(fr.Z_rotation(theta_O), translation_O)
UR_T_RS = np.array([[-0.49670069, 0.8679219, 0., -385.8],
                    [-0.8679219, -0.49670069, 0., -330.2],
                    [0., 0.,                   1., 41.7, ],
                    [0.,  0.,                   0., 1., ]])

# Rancilio scale lock left locked position in rancilio scale coordinates
RS_T_LVR_CLOSE = pt.HT(RS_R_LVR, np.array([[41.5,21.53, -15]]).T)
RS_T_LVR_OPEN = pt.HT(RS_R_LVR, np.array([[-20.5,21.53,-15]]).T)

LVR_T_LVR_ANGLE = pt.HT(fr.X_rotation(30), (np.zeros(3)).T)

# Push button in the mazzer tool coordinates
MT_T_LVR = pt.HT(np.identity(3), (np.array([[0,0,102.82]])).T)

#----------------------------------------
# HT Point Calculation
#----------------------------------------
UR_T_TCP_O = rm.Mat((UR_T_RS @ RS_T_LVR_CLOSE @ LVR_T_LVR_ANGLE @ la.inv(MT_T_LVR) @ la.inv(TCP_T_MT)).tolist())

UR_T_TCP_O2 = rm.Mat((UR_T_RS @ RS_T_LVR_OPEN @ LVR_T_LVR_ANGLE @ la.inv(MT_T_LVR) @ la.inv(TCP_T_MT)).tolist())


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


"""Task O""" 
# Use the mazzer tool to unlock the rancilio scale 
tls.mazzer_tool_attach_r_ati()
UR5.MoveJ(J_pt2_O, blocking=True)
UR5.MoveJ(J_pt3_O, blocking=True)
UR5.MoveJ(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_O)), blocking=True)
# UR5.MoveL(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_O2)), blocking=True)




"""Task P""" 
# Use the Mazzer tool to operate the Rancilio hot water switch until the scale reports
# 32±0.1g of water has been dispensed in the cup.


# tls.mazzer_tool_attach_r_ati()
# UR5.MoveJ(J_point_P, blocking=True)
# UR5.MoveJ(J_point2_P, blocking=True)
# UR5.MoveJ(J_point3_P, blocking=True)
# UR5.MoveJ(RDK.Item("Home_R", ITEM_TYPE_TARGET), True)


"""Task Q""" 
# Use the Mazzer tool to lock the Rancilio Scale.

"""Task R""" 
# Use the cup tool to carefully pick up the cup of coffee and place it in the customer zone.

"""Task S""" 
# Remove the Rancilio tool from the group head

"""Task T""" 
# Position the Rancilio tool over the Rancilio Tool Cleaner fixture silicone brush, and
# actuate for 5s.

"""Task U""" 
# Position the Rancilio tool over the Rancilio Tool Cleaner fixture bristle brush, and
# actuate for 5s.

"""Task V""" 
# Return the Rancilio tool to the tool stand 
