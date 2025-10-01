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
from frames import Robot, Pose, Z_rotation, Y_rotation, X_rotation

from modbus_scale_client import modbus_scale_client


IP_MAZZER_3 = "192.168.22.3"
COFFEE_GROUND_WEIGHT = 19.5 #g


# Defining all the Local Frames

# Mazzer Transform in UR Coordinates
UR_T_MZR = np.array([[ -0.862,  0.205, -0.456,  502.1],
                    [ -0.507, -0.348,  0.776, -420.4],
                    [ 0,  0.900,  0.404,  317.4],
                    [ 0,  0,  0,  1]])


# Mazzer Scale Transform in UR Coordinates
UR_T_MZRSCL = np.array([[   0.492,    0.871,    0.,     440.9  ],
                        [  -0.871,    0.492,   0.,    -274.4  ],
                        [   0.,       0.,       1.,      41.7  ],
                        [   0.,       0.,       0.,       1.   ]])


#----------------------------------------
# Points of Interest
#----------------------------------------

TaskA1 = [94.210000, -133.070000, 105.060000, -62.570000, -270.350000, -225.530000]
TaskA2 = [108.104230, -128.007069, 99.968622, 27.626995, -256.446115, -215.098803]
TaskA3 = [157.966039, -114.414043, 120.644714, -6.800904, -232.105347, -215.543000]
TaskA4 = [151.393328, -86.975284, 136.727423, -50.271936, -238.666671, -219.999610]
TaskA5 = [140.444406, -78.144846, 127.430178, -49.758982, -249.615185, -219.894288]

TaskA6 = Pose(UR_T_MZRSCL, points.HT(np.array([[0,0,1],[0,-1,0],[1,0,0]]).T, np.array([-11.9, -18.6, 10.5])))
TaskA6.HTPoseLocal(rotation=Y_rotation(1.2))

TaskA7 = [156.865232, -86.750351, 143.143817, -56.620883, -231.396617, -220.254289]
TaskA8 = [157.487562, -110.565918, 106.842314, 3.719365, -231.208466, -219.947756]
TaskB1 = [91.891013, -100.368856, 112.670462, -12.301607, -27.498987, -37.820000]
TaskB2 = [102.045953, -59.293004, 103.190639, -43.897636, -17.344047, -37.820000]
TaskB3 = Pose(UR_T_MZRSCL, points.HT(np.array([[-1,0,0],[0,0,1],[0,1,0]]).T, np.array([[41.5,-59.53, -15]]).T))
TaskB3.HTPoseLocal(rotation=X_rotation(30))
TaskB4 = [88.250000, -102.260000, 127.470000, -91.160000, -39.870000, 93.720000]
TaskB5 = [180.000000, -90.000000, 90.000000, -90.000000, -90.000000, -90.000000]
TaskB6 = [-0.000000, -90.000000, -90.000000, -90.000000, 90.000000, -0.000000]

TaskC1 = [-42.849194, -95.698290, -113.471427, -60.584526, 90.142564, -42.589968]
TaskC2 = Pose(UR_T_MZR, points.HT(np.array([[0,1,0],[1,0,0],[0,0,-1]]) , np.array([92, -190.3, -140.4])))
TaskC2.HTPoseLocal(X_rotation(40))

TaskC3 = Pose(UR_T_MZR, points.HT(np.array([[0,1,0],[1,0,0],[0,0,-1]]) , np.array([96, -184.6, -155.5])))
TaskC3.HTPoseLocal(translation=np.array([2,2,7]))
TaskC3.HTPoseLocal(X_rotation(45))
TaskC4 = [-52.800000, -68.640000, -149.880000, 29.420000, 91.050000, -36.100000]
TaskC5 = [-52.800000, -32.220000, -149.880000, -9.810000, 91.050000, -36.100000]
TaskC6 = [101.440000, -149.880000, 144.280000, -266.570000, -88.250000, -310.510000]

TaskD1 = [101.444992, -70.379942, 158.430375, -266.579645, -70.862726, -310.514475]
TaskD2 = [114.136301, -50.841598, 107.451488, -235.299191, -83.437184, -310.117521]

TaskE1 = [91.891013, -100.368856, 112.670462, -12.301607, -27.498987, -37.820000]
TaskE2 = Pose(UR_T_MZRSCL, points.HT(np.array([[-1,0,0],[0,0,1],[0,1,0]]).T, np.array([[41.5,-59.53, -15]]).T))
TaskE2.HTPoseLocal(rotation=X_rotation(30))
TaskE2.HTPoseLocal(translation=np.array([35,0,0]))
TaskE3 = [97.926005, -71.661993, 115.527057, -102.854941, -35.249664, 102.911954]
TaskE4 = [97.920000, -121.870000, 144.280000, -138.680000, -88.250000, 102.910000]

TaskF1 = [147.140000, -120.330000, 142.780000, -112.160000, -89.900000, -194.710000]
TaskF2 = [151.393328, -86.975284, 136.727423, -50.271936, -238.666671, -219.999610]
TaskF3 = [140.444406, -78.144846, 127.430178, -49.758982, -249.615185, -219.894288]

TaskF4 = Pose(UR_T_MZRSCL, points.HT(np.array([[0,0,1],[0,-1,0],[1,0,0]]).T, np.array([-11.9, -18.6, 10.5])))
TaskF4.HTPoseLocal(translation=np.array([0,0,-30]))

TaskF5 = Pose(UR_T_MZRSCL, points.HT(np.array([[0,0,1],[0,-1,0],[1,0,0]]).T, np.array([-11.9, -18.6, 10.5])))

#----------------------------------------
# Defining the Robot Class
#----------------------------------------
robot = Robot()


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

def pullDoseBar():


    client = modbus_scale_client.ModbusScaleClient(host = IP_MAZZER_3)
    if client.server_exists() == False:
        RDK.ShowMessage("No scale detected, output will be simulated.")

    scale_weight = 0
    while (1):
        TaskD3 = Pose(UR_T_MZR, points.HT(np.array([[1,0,0],[0,-1,0],[0,0,-1]]), np.array([84.7,-131.3,-85])))
        TaskD3.HTPoseLocal(X_rotation(24.5),np.array([-4,-20,2]))
        #Lever Point 1
        UR5.MoveL(robot.getCoordinates(TaskD3), blocking = True)

        scale_weight = client.read()
        print(f"Current Weight: {scale_weight}")
        if (scale_weight > COFFEE_GROUND_WEIGHT):
            print(f"Accepted Weight Reached")
            break
        time.sleep(0.5)
        #lever point 2
        TaskD3.HTPoseLocal(translation=np.array([0,0,-25]))
        UR5.MoveL(robot.getCoordinates(TaskD3), blocking = True)
        
        #check weight
        scale_weight = client.read()
        print(f"Current Weight: {scale_weight}")
        if (scale_weight > COFFEE_GROUND_WEIGHT):
            print(f"Accepted Weight Reached")
            break

        time.sleep(0.5)
        #lever point 3
        TaskD3.HTPoseLocal(translation=np.array([0,0,-25]))
        UR5.MoveL(robot.getCoordinates(TaskD3), blocking = True)

        #check weight
        scale_weight = client.read()
        print(f"Current Weight: {scale_weight}")
        if (scale_weight > COFFEE_GROUND_WEIGHT):
            print(f"Accepted Weight Reached")
            break

        time.sleep(0.5)
        #lever point 4 
        TaskD3.HTPoseLocal(translation=np.array([0,0,-25]))
        UR5.MoveL(robot.getCoordinates(TaskD3), blocking = True)

        #check weight
        scale_weight = client.read()
        print(f"Current Weight: {scale_weight}")
        if (scale_weight > COFFEE_GROUND_WEIGHT):
            print(f"Accepted Weight Reached")
            break

        time.sleep(0.5)
        #lever point 5
        TaskD3.HTPoseLocal(translation=np.array([0,0,-25]))
        UR5.MoveL(robot.getCoordinates(TaskD3), blocking = True)

        #check weight
        scale_weight = client.read()
        print(f"Current Weight: {scale_weight}")
        if (scale_weight > COFFEE_GROUND_WEIGHT):
            print(f"Accepted Weight Reached")
            break

        #go back to beginning
        print("Moving back to start position")
        TaskD3.HTPoseLocal(translation=np.array([30,0,0]))
        UR5.MoveL(robot.getCoordinates(TaskD3), blocking = True)
        UR5.MoveJ(TaskD2)

    TaskD3.HTPoseLocal(translation=np.array([30,0,0]))
    UR5.MoveL(robot.getCoordinates(TaskD3), blocking = True)
    UR5.MoveJ(TaskD1)

##### Task A #####

# tls.rancilio_tool_attach_l_ati()
# robot.attach_tool("rancilio")
# UR5.MoveJ(TaskA1, blocking=True)
# UR5.MoveJ(TaskA2, blocking=True)
# UR5.MoveJ(TaskA3, blocking=True)
# UR5.MoveJ(TaskA4, blocking=True)
# UR5.MoveJ(TaskA5, blocking=True)
# UR5.MoveL(robot.getCoordinates(TaskA6), blocking=True)
# tls.student_tool_detach()
# time.sleep(1)
# TaskA6.HTPoseLocal(translation=np.array([0,0,-100]))
# UR5.MoveL(robot.getCoordinates(TaskA6), blocking=True)
# # UR5.MoveJ(TaskA7, blocking=True)
# UR5.MoveJ(TaskA8, blocking=True)

# # #### Task B #####

# tls.mazzer_tool_attach_l_ati()
# robot.attach_tool("mazzer_tip")
# time.sleep(1)
# UR5.MoveJ(TaskB1, blocking=True)
# time.sleep(1)
# UR5.MoveJ(TaskB2, blocking=True)
# # time.sleep(1)s
# UR5.MoveL(robot.getCoordinates(TaskB3), blocking=True)
# time.sleep(1)
# TaskB3.HTPoseLocal(translation=np.array([28,2,-2]))
# time.sleep(1)
# UR5.MoveL(robot.getCoordinates(TaskB3), blocking=True)
# time.sleep(1)
# TaskB3.HTPoseLocal(translation=np.array([10,-13,13]))
# time.sleep(1)
# UR5.MoveL(robot.getCoordinates(TaskB3), blocking=True)
# UR5.MoveJ(TaskB4, blocking=True)
# UR5.MoveJ(TaskB5, blocking=True)
# UR5.MoveJ(TaskB6, blocking=True)

# # ##### Task C #####

# KEEP COMMENTED OUT UNLESS SPOTCHECK
# tls.mazzer_tool_attach_l_ati()

# robot.attach_tool("mazzer_tip")
# UR5.MoveJ(TaskC1, blocking=True)
# #PUSH ON BUTTON
# UR5.MoveL(robot.getCoordinates(TaskC2), blocking=True)
# TaskC2.HTPoseLocal(translation=np.array([0,0,10]))
# UR5.MoveL(robot.getCoordinates(TaskC2), blocking=True)
# time.sleep(0.5)
# TaskC2.HTPoseLocal(translation=np.array([0,0,-14]))
# UR5.MoveL(robot.getCoordinates(TaskC2), blocking=True)
# #WAIT
# time.sleep(3)
# #PUSH OFF BUTTON
# UR5.MoveL(robot.getCoordinates(TaskC3), blocking=True)
# TaskC3.HTPoseLocal(translation=np.array([2,3,10]))
# UR5.MoveL(robot.getCoordinates(TaskC3), blocking=True)
# time.sleep(0.5)
# TaskC3.HTPoseLocal(translation=np.array([-2,-3,-14]))
# UR5.MoveL(robot.getCoordinates(TaskC3), blocking=True)
# time.sleep(0.5)
# TaskC3.HTPoseLocal(translation=np.array([-20]))
# UR5.MoveL(robot.getCoordinates(TaskC3), blocking=True)
# UR5.MoveJ(TaskC4)
# UR5.MoveJ(TaskC5)
# UR5.MoveJ(TaskC6)

##### Task D #####

# KEEP COMMENTED OUT UNLESS SPOTCHECK
# tls.mazzer_tool_attach_l_ati()

# robot.attach_tool("mazzer_dose_bar")
# UR5.MoveJ(TaskD1)
# UR5.MoveJ(TaskD2)

# pullDoseBar()

##### Task E #####


# robot.attach_tool("mazzer_tip")
# UR5.MoveJ(TaskE1, blocking=True)
# UR5.MoveL(robot.getCoordinates(TaskE2), blocking=True)
# time.sleep(0.5)
# TaskE2.HTPoseLocal(translation=np.array([-33, 0, 0,]))
# UR5.MoveL(robot.getCoordinates(TaskE2), blocking=True)
# time.sleep(0.5)
# TaskE2.HTPoseLocal(translation=np.array([-10, -9, 9,]))
# UR5.MoveL(robot.getCoordinates(TaskE2), blocking=True)
# time.sleep(0.5)
# UR5.MoveJ(TaskE3)
# UR5.MoveJ(TaskE4)



##### Task F #####

# tls.mazzer_tool_detach_l_ati()
tls.rancilio_tool_attach_l_ati()


robot.attach_tool("rancilio")
UR5.MoveJ(TaskF1)
time.sleep(0.5)
UR5.MoveJ(TaskF2)
time.sleep(0.5)
# UR5.MoveJ(TaskF3)
time.sleep(0.5)
UR5.MoveL(robot.getCoordinates(TaskF4), blocking=True)
time.sleep(0.5)
UR5.MoveL(robot.getCoordinates(TaskF5), blocking=True)
tls.student_tool_attach()

##### Task G #####

##### Task H #####

##### Task I #####

##### Task J #####

##### Task K #####

##### Task L #####

##### Task M #####

##### Task N #####

##### Task O #####

##### Task P #####

##### Task Q #####

##### Task R #####

##### Task S #####

##### Task T #####

##### Task U #####

##### Task V #####