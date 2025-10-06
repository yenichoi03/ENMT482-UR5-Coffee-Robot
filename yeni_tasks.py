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

RANCILIO_DEPTH = 21   # mm 
TC_ACTUATE_DEPTH = 3    # mm


# Setup Robot  
RDK = Robolink()
RDK.setRunMode(RUNMODE_SIMULATE)
UR5 = RDK.Item("UR5", ITEM_TYPE_ROBOT)

tls = tools.Tools(RDK)

robot_program = RDK.Item("Reset_Simulation_R", ITEM_TYPE_PROGRAM)
robot_program.RunCode()
robot_program.WaitFinished()



def taskO(dx=-385.8, dy=-330.2, dz=41.7, s=-0.868, c=-0.497):
    """Use the mazzer tool to unlock the rancilio scale""" 

    J_pt = [-147.080000, -60.560000, -106.460000, -102.660000, 90.500000, -248.060000]
    J_pt_2 = [-141.470000, -107.860000, -113.460000, -35.020000, 107.860000, -235.990000]

    UR_T_RS = pt.HT(np.array([[c, -s, 0], [s,  c, 0], [0,  0, 1]]), np.array([[dx, dy, dz]]).T)
    TCP_T_MT = pt.HT(fr.Z_rotation(50),np.zeros((3,1)))
    MT_T_LVR = pt.HT(np.identity(3), (np.array([[0,0,102.82]])).T)

    # Rancilio scale lock left locked position in rancilio scale coordinates
    RS_R_LVR = np.array([[0,1,0],[0,0,1],[1,0,0]])
    RS_T_LVR_HOVER = pt.HT(RS_R_LVR, np.array([[45,-59.53, -15]]).T)
    RS_T_LVR_PUSH = pt.HT(RS_R_LVR, np.array([[-5,-59.53, -15]]).T)
    RS_T_LVR_OPEN = pt.HT(RS_R_LVR, np.array([[-5,-59.53,-20]]).T)

    LVR_T_LVR_ANGLE = pt.HT(fr.X_rotation(-40) @ fr.Y_rotation(-70), (np.zeros(3)).T)

    # Homogeneous Transforms
    UR_T_TCP_HOVER = rm.Mat((UR_T_RS @ RS_T_LVR_HOVER @ LVR_T_LVR_ANGLE @ la.inv(MT_T_LVR) @ la.inv(TCP_T_MT)).tolist())
    UR_T_TCP_PUSH = rm.Mat((UR_T_RS @ RS_T_LVR_PUSH @ LVR_T_LVR_ANGLE @ la.inv(MT_T_LVR) @ la.inv(TCP_T_MT)).tolist())
    UR_T_TCP_OPEN = rm.Mat((UR_T_RS @ RS_T_LVR_OPEN @ LVR_T_LVR_ANGLE @ la.inv(MT_T_LVR) @ la.inv(TCP_T_MT)).tolist())
    
    # Perform task O
    tls.mazzer_tool_attach_r_ati()
    UR5.MoveJ(J_pt, blocking=True)
    UR5.MoveJ(J_pt_2, blocking=True)
    UR5.MoveJ(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_HOVER)), blocking=True)
    UR5.MoveL(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_PUSH)), blocking=True)
    UR5.MoveL(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_OPEN)), blocking=True)



def taskP(dx=-412, dy=-478.8, dz=348, s=0.868, c=0.497):
    """Use the Mazzer tool to operate the Rancilio hot water switch until the scale reports 32±0.1g of water has been dispensed in the cup."""
    
    J_pt = [-123.655045, -69.421193, -128.109122, -73.060485, 98.452829, -233.732016]
    J_pt_2 = [-115.950000, -68.640000, -141.480000, -147.080000, -85.930000, 57.480000]
    UR_T_RAN = pt.HT(np.array([[c, -s, 0], [s,  c, 0], [0,  0, 1]]), np.array([[dx, dy, dz]]).T)
    TCP_T_MT = pt.HT(fr.Z_rotation(10),np.zeros((3,1)))
    MT_T_SWTCH = pt.HT(np.identity(3), (np.array([[0,0,102.82]])).T)

    RAN_R_SWTCH = np.array([[0,0,-1],[0,1,0],[1,0,0]])
    RAN_T_SWTCH_HOVER = pt.HT(RAN_R_SWTCH, np.array([[60, 37.80, -52]]).T)
    RAN_T_SWTCH_OPEN = pt.HT(RAN_R_SWTCH, np.array([[42, 37.80, -52]]).T)
    RAN_T_SWTCH_CLOSE = pt.HT(RAN_R_SWTCH, np.array([[42, 37.80, -68]]).T)
    
    # Homogeneous Transforms
    UR_T_TCP_HOVER = rm.Mat((UR_T_RAN @ RAN_T_SWTCH_HOVER @ la.inv(MT_T_SWTCH) @ la.inv(TCP_T_MT)).tolist())
    UR_T_TCP_PUSH = rm.Mat((UR_T_RAN @ RAN_T_SWTCH_OPEN @ la.inv(MT_T_SWTCH) @ la.inv(TCP_T_MT)).tolist())
    UR_T_TCP_CLOSE = rm.Mat((UR_T_RAN @ RAN_T_SWTCH_CLOSE @ la.inv(MT_T_SWTCH) @ la.inv(TCP_T_MT)).tolist())

    # Perform task P
    UR5.MoveJ(J_pt, blocking=True)
    UR5.MoveJ(J_pt_2, blocking=True)
    UR5.MoveJ(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_HOVER)), blocking=True)
    UR5.MoveL(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_PUSH)), blocking=True)
    UR5.MoveJ(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_HOVER)), blocking=True)
    time.sleep(3)
    UR5.MoveL(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_CLOSE)), blocking=True)
    


def taskQ(dx=-385.8, dy=-330.2, dz=41.7, s=-0.868, c=-0.497):  
    """Use the Mazzer tool to lock the Rancilio Scale."""
    J_pt = [-147.080000, -60.560000, -106.460000, -102.660000, 90.500000, -248.060000]
    J_pt_2 = [-142.422352, -111.092046, -112.285134, -31.604641, 103.600427, -250.425086]
    J_pt_3 = [-142.420000, -68.640000, -147.080000, -31.600000, 103.600000, -250.420000]
    UR_T_RS = pt.HT(np.array([[c, -s, 0], [s,  c, 0], [0,  0, 1]]), np.array([[dx, dy, dz]]).T)
    TCP_T_MT = pt.HT(fr.Z_rotation(120),np.zeros((3,1)))
    MT_T_LVR = pt.HT(np.identity(3), (np.array([[0,0,102.82]])).T)

    # Rancilio scale lock left locked position in rancilio scale coordinates
    RS_R_LVR = np.array([[0,1,0],[0,0,1],[1,0,0]])
    RS_T_LVR_HOVER = pt.HT(RS_R_LVR, np.array([[-10,-59.53,-15]]).T)
    RS_T_LVR_PUSH = pt.HT(RS_R_LVR, np.array([[46,-59.53, -15]]).T)
    RS_T_LVR_CLOSE = pt.HT(RS_R_LVR, np.array([[46,-59.53,-20]]).T)

    LVR_T_LVR_ANGLE = pt.HT(fr.X_rotation(-70) @ fr.Y_rotation(-70), (np.zeros(3)).T)
    
    # Homogeneous Transforms
    UR_T_TCP_HOVER = rm.Mat((UR_T_RS @ RS_T_LVR_HOVER @ LVR_T_LVR_ANGLE @ la.inv(MT_T_LVR) @ la.inv(TCP_T_MT)).tolist())
    UR_T_TCP_PUSH = rm.Mat((UR_T_RS @ RS_T_LVR_PUSH @ LVR_T_LVR_ANGLE @ la.inv(MT_T_LVR) @ la.inv(TCP_T_MT)).tolist())
    UR_T_TCP_CLOSE = rm.Mat((UR_T_RS @ RS_T_LVR_CLOSE @ LVR_T_LVR_ANGLE @ la.inv(MT_T_LVR) @ la.inv(TCP_T_MT)).tolist())

    # Perform task Q
    UR5.MoveJ(J_pt, blocking=True)
    UR5.MoveJ(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_HOVER)), blocking=True)
    UR5.MoveL(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_PUSH)), blocking=True)
    UR5.MoveL(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_CLOSE)), blocking=True)
    UR5.MoveJ(J_pt_2, blocking=True)
    UR5.MoveJ(J_pt_3, blocking=True)
    tls.mazzer_tool_detach_r_ati()



def taskR(dx=-385.8, dy=-330.2, dz=41.7, s=-0.868, c=-0.497):
    """Use the cup tool to carefully pick up the cup of coffee and place it in the customer zone.""" 

    J_pt = [-100.860000, -46.230000, -133.070000, -132.470000, 26.960000, -117.700000]
    J_pt_2 = [-158.432910, -58.335301, -130.324943, -170.713769, -128.529875, 140.830660]
    J_pt_3 = [-233.083704, -55.122120, -152.945366, -151.171783, -142.768980, 140.890225]
    J_pt_4 = [-116.260000, -47.110000, -135.230000, -176.800000, -141.720000, 143.28]
    J_pt_zone = [-198.212656, -59.051435, -143.662733, -157.039215, -107.954827, 140.531521]

    UR_T_RS = pt.HT(np.array([[c, -s, 0], [s,  c, 0], [0,  0, 1]]), np.array([[dx, dy, dz]]).T)
    TCP_T_CT = pt.HT(fr.Z_rotation(-50),np.zeros((3,1)))
    CT_OPEN_T_CUP = pt.HT(np.identity(3),np.array([[-104.50, 0, 186.62]]).T)
  
    RS_R_CUP = np.array([[0,0,1],[0,-1,0],[1,0,0]])
    
    RS_T_CUP_HOVER = pt.HT(RS_R_CUP, np.array([[0,-19, 47]]).T)
    RS_T_CUP_HOLD = pt.HT(RS_R_CUP, np.array([[157.52, -19, 47]]).T)
    RS_T_CUP_PICK = pt.HT(RS_R_CUP, np.array([[157.52, -19, 52]]).T)
    
    # Customer zone in UR coordinates 
    UR_R_ZONE = np.array([[0,0,-1],[0,1,0],[1,0,0]])
    UR_T_ZONE = pt.HT(UR_R_ZONE, np.array([[-420, 150, 65]]).T)
    UR_T_PLACE = pt.HT(UR_R_ZONE, np.array([[-420, 150, 51]]).T)

    # Homogeneous Transforms
    UR_T_TCP_HOVER_OPEN = rm.Mat((UR_T_RS @ RS_T_CUP_HOVER @ la.inv(CT_OPEN_T_CUP) @ la.inv(TCP_T_CT)).tolist())
    UR_T_TCP_HOLD = rm.Mat((UR_T_RS @ RS_T_CUP_HOLD @ la.inv(CT_OPEN_T_CUP) @ la.inv(TCP_T_CT)).tolist())
    UR_T_TCP_PICK = rm.Mat((UR_T_RS @ RS_T_CUP_PICK @ la.inv(CT_OPEN_T_CUP) @ la.inv(TCP_T_CT)).tolist())

    UR_T_TCP_ZONE = rm.Mat((UR_T_ZONE @ la.inv(CT_OPEN_T_CUP) @ la.inv(TCP_T_CT)).tolist())
    UR_T_TCP_PLACE = rm.Mat((UR_T_PLACE @ la.inv(CT_OPEN_T_CUP) @ la.inv(TCP_T_CT)).tolist())
    
    # Perform task R
    tls.cup_tool_attach_r_ati()
    UR5.MoveJ(J_pt, blocking=True)
    UR5.MoveJ(J_pt_2, blocking=True)
    UR5.MoveJ(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_HOVER_OPEN)), blocking=True)
    tls.cup_tool_open_ur5()
    UR5.MoveJ(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_HOLD)), blocking=True)
    tls.cup_tool_shut_ur5()
    UR5.MoveJ(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_PICK)), blocking=True)
    UR5.MoveJ(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_HOVER_OPEN)), blocking=True)

    # Move to the customer zone and put the cup tool away
    # UR5.MoveJ(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_ZONE)), blocking=True)     # If this doesn't work then use the J_pt_zone
    UR5.MoveJ(J_pt_zone, blocking=True)
    UR5.MoveJ(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_PLACE)), blocking=True)
    tls.cup_tool_open_ur5()
    UR5.MoveJ(J_pt_3, blocking=True)
    tls.cup_tool_shut_ur5()
    UR5.MoveJ(J_pt_4, blocking=True)
    tls.cup_tool_detach_r_ati()
    

def taskS():
    """Remove the Rancilio tool from the group head"""
    tls.rancilio_tool_attach_r_ati()


 
def taskT(dx=-150.80, dy=-542.10, dz=179):
    """Position the Rancilio tool over the Rancilio Tool Cleaner fixture silicone brush, and actuate for 5s.""" 
    J_pt = [-124.641357, -86.814640, -150.719514, 58.225214, 124.612023, -219.690128]
    UR_T_TC = pt.HT(np.identity(3), np.array([[dx, dy, dz]]).T)
    TCP_T_RT = pt.HT(fr.Z_rotation(-50), np.zeros((3,1)))
    RT_T_BRUSH = pt.HT(np.identity(3), (np.array([[28.70,0,146.30]])).T)

    TC_R_BRUSH = np.array([[0,1,0],[0,0,-1],[-1,0,0]])
    TC_T_HOVER = pt.HT(TC_R_BRUSH, np.array([[-45,-51.20, 15.20]]).T)
    TC_T_PRESS = pt.HT(TC_R_BRUSH, np.array([[-45,-51.20, 8.2 - RANCILIO_DEPTH - TC_ACTUATE_DEPTH]]).T)

    # Homogeneous Transforms
    UR_T_TCP_HOVER = rm.Mat((UR_T_TC @ TC_T_HOVER @ la.inv(RT_T_BRUSH) @ la.inv(TCP_T_RT)).tolist())
    UR_T_TCP_HOLD = rm.Mat((UR_T_TC @ TC_T_PRESS @ la.inv(RT_T_BRUSH) @ la.inv(TCP_T_RT)).tolist())
    
    # Perform task T
    tls.rancilio_tool_attach_r_ati()
    UR5.MoveJ(J_pt, blocking=True)
    UR5.MoveJ(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_HOVER)), blocking=True)
    UR5.MoveJ(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_HOLD)), blocking=True)
    time.sleep(5)
    UR5.MoveJ(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_HOVER)), blocking=True)


def taskU(dx=-150.80, dy=-542.10, dz=179):
    """Position the Rancilio tool over the Rancilio Tool Cleaner fixture bristle brush, and actuate for 5s.""" 
    J_pt = [-98.071097, -94.463748, -140.430370, 54.884207, 97.587863, -219.780057]
    J_pt_2 = [-91.050000, -60.230000, -99.460000, -110.460000, 90.300000, -198.150000]

    UR_T_TC = pt.HT(np.identity(3), np.array([[dx, dy, dz]]).T)
    TCP_T_RT = pt.HT(fr.Z_rotation(-50), np.zeros((3,1)))
    RT_T_BRUSH = pt.HT(np.identity(3), (np.array([[28.70,0,146.30]])).T)

    TC_R_BRUSH = np.array([[0,1,0],[0,0,-1],[-1,0,0]])
    TC_T_HOVER = pt.HT(TC_R_BRUSH, np.array([[45,-51.20, 15.20]]).T)
    TC_T_PRESS = pt.HT(TC_R_BRUSH, np.array([[45,-51.20, 8.2 - RANCILIO_DEPTH - TC_ACTUATE_DEPTH]]).T)

    # Homogeneous Transforms
    UR_T_TCP_HOVER = rm.Mat((UR_T_TC @ TC_T_HOVER @ la.inv(RT_T_BRUSH) @ la.inv(TCP_T_RT)).tolist())
    UR_T_TCP_HOLD = rm.Mat((UR_T_TC @ TC_T_PRESS @ la.inv(RT_T_BRUSH) @ la.inv(TCP_T_RT)).tolist())
 
    # Perform task U
    UR5.MoveJ(J_pt, blocking=True)
    UR5.MoveJ(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_HOVER)), blocking=True)
    UR5.MoveJ(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_HOLD)), blocking=True)
    time.sleep(5)
    UR5.MoveJ(rm.UR_2_Pose(rm.Pose_2_UR(UR_T_TCP_HOVER)), blocking=True)
    UR5.MoveJ(J_pt, blocking=True)
    UR5.MoveJ(J_pt_2, blocking=True)


def taskV():
    """Return the Rancilio tool to the tool stand."""

    # Perform task V
    tls.rancilio_tool_detach_r_ati()
    UR5.MoveJ(RDK.Item("Home_R", ITEM_TYPE_TARGET), True)


if __name__ == "__main__":
    
    # All working tasks
    taskO()
    taskP()
    taskQ()

    # Non working tasks (TCP rotations are wrong)
    taskR()
    taskT()
    taskU()
    taskV()
    