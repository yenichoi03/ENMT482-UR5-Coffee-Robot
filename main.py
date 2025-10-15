#----------------------------------------
# Initialisation
#----------------------------------------
import numpy as np
import numpy.linalg as la
from numpy.linalg import inv
import pandas as pd
from time import sleep
from robodk.robolink import *
import yeni_tasks as yc


import tools
import points
from frames import Robot, Pose, Z_rotation, Y_rotation, X_rotation
from find_frames import transform

from modbus_scale_client import modbus_scale_client

RANC_BASE_ANGLE = 1.7

IP_MAZZER_3 = "192.168.22.3"
COFFEE_GROUND_WEIGHT = 19.5 #g
CUP_HEIGHT = 60 #mm
RANCILIO_GROUPHEAD_ANGLE = 15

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

UR_T_WDT = np.array([[-9.99999571e-01,  9.25926397e-04,  0.00000000e+00,  5.89500000e+02],
                     [-9.25926397e-04, -9.99999571e-01, -0.00000000e+00, -9.99000000e+01],
                     [-0.00000000e+00,  0.00000000e+00,  1.00000000e+00,  8.60000000e+01],
                     [ 0.00000000e+00,  0.00000000e+00,  0.00000000e+00,  1.00000000e+00]])

UR_T_PUQ = np.array([[ -0.70710655,   0.70710702,   0.,         384.9       ],
                     [ -0.70710702,  -0.70710655,  -0.,          83.6       ],
                     [ -0.,           0.,           1.,         270.9       ],
                     [  0.,           0.,           0.,           1.        ]])

UR_T_RANC = np.array([[ 4.99880957e-01, -8.66094122e-01,  8.33350603e-08, -4.12000000e+02],
                        [ 8.66094122e-01,  4.99880957e-01, -4.80982478e-08, -4.79800000e+02],
                        [ 6.61744490e-24,  9.62194040e-08,  1.00000000e+00,  3.48000000e+02],
                        [ 0.,              0.,              0.,              1.        ]])


UR_T_RS = np.array([
    [-0.49669412,  0.86792566,  0.0,   -385.8],
    [-0.86792566, -0.49669412, -0.0,   -330.2],
    [-0.0,         0.0,         1.0,     41.7],
    [ 0.0,         0.0,         0.0,      1.0]
])

UR_P_CDIS = points.get_point(1)
UR_T_CDIS = transform([0, -90, 0], UR_P_CDIS)


#----------------------------------------
# Points of Interest
#----------------------------------------


#----------------------------------------
# Defining the Robot Class
#----------------------------------------
robot = Robot(RUNMODE_SIMULATE)

RDK, UR5, tls = robot.get_robot_objects()

#----------------------------------------
# Reset Robot
#----------------------------------------


#----------------------------------------
# Start Code here
#----------------------------------------



##### Task A #####

def rancilioToScale():

    TaskA1 = [152.680000, -101.020000, 73.590000, -62.580000, 90.000000, -230.790000]
    TaskA2 = [152.680000, -101.020000, 73.590000, 27.420000, 90.000000, -220.000000]
    TaskA3 = [141.810000, -103.450000, 109.800000, -6.450000, 79.840000, -219.930000]
    TaskA4 = [144.394079, -72.875336, 116.403388, -43.581263, 82.721026, -220.101657]
    TaskA5 = [144.970546, -91.289835, 136.484606, -45.245806, 113.103074, -220.090828]

    TaskA6 = Pose(UR_T_MZRSCL, points.HT(np.array([[0,0,1],[0,-1,0],[1,0,0]]).T, np.array([-11.9, -18.6, 10.5])))
    TaskA6.HTPoseLocal(rotation=Y_rotation(1.2))
    TaskA6.HTPoseLocal(translation=np.array([10,0,0]))

    TaskA7 = [156.865232, -86.750351, 143.143817, -56.620883, -231.396617, -220.254289]
    TaskA8 = [157.490000, -110.570000, 106.840000, 3.720000, 128.790000, -219.950000]
    tls.rancilio_tool_attach_l_ati()
    robot.attach_tool("rancilio")
    UR5.MoveJ(TaskA1, blocking=True)
    UR5.MoveJ(TaskA2, blocking=True)
    UR5.MoveJ(TaskA3, blocking=True)
    UR5.MoveJ(TaskA4, blocking=True)
    UR5.MoveJ(TaskA5, blocking=True)
    UR5.MoveL(robot.getCoordinates2(TaskA6), blocking=True)
    TaskA6.HTPoseLocal(translation=np.array([-10,0,0]))
    UR5.MoveL(robot.getCoordinates2(TaskA6), blocking=True)
    tls.student_tool_detach()
    time.sleep(0.5)
    TaskA6.HTPoseLocal(translation=np.array([0,0,-100]))
    UR5.MoveL(robot.getCoordinates2(TaskA6), blocking=True)
    # UR5.MoveJ(TaskA7, blocking=True)
    UR5.MoveJ(TaskA8, blocking=True)

###### Task B #####

def unlockMazScale():

    TaskB1 = [91.891013, -100.368856, 112.670462, -12.301607, -27.498987, -37.820000]
    TaskB2 = [102.045953, -59.293004, 103.190639, -43.897636, -17.344047, -37.820000]
    TaskB3 = Pose(UR_T_MZRSCL, points.HT(np.array([[-1,0,0],[0,0,1],[0,1,0]]).T, np.array([[41.5,-59.53, -15]]).T))
    TaskB3.HTPoseLocal(rotation=X_rotation(30))
    TaskB4 = [88.250000, -102.260000, 127.470000, -91.160000, -39.870000, 93.720000]
    TaskB5 = [180.000000, -90.000000, 90.000000, -90.000000, -90.000000, -90.000000]
    TaskB6 = [-0.000000, -90.000000, -90.000000, -90.000000, 90.000000, -0.000000]
    tls.mazzer_tool_attach_l_ati()
    robot.attach_tool("mazzer_tip")
    time.sleep(0.5)
    UR5.MoveJ(TaskB1, blocking=True)
    time.sleep(0.5)
    UR5.MoveJ(TaskB2, blocking=True)
    UR5.MoveL(robot.getCoordinates2(TaskB3), blocking=True)
    time.sleep(0.5)
    TaskB3.HTPoseLocal(translation=np.array([28,2,-2]))
    time.sleep(0.5)
    UR5.MoveL(robot.getCoordinates2(TaskB3), blocking=True)
    time.sleep(0.5)
    TaskB3.HTPoseLocal(translation=np.array([10,-13,13]))
    time.sleep(0.5)
    UR5.MoveL(robot.getCoordinates2(TaskB3), blocking=True)
    UR5.MoveJ(TaskB4, blocking=True)
    UR5.MoveJ(TaskB5, blocking=True)
    UR5.MoveJ(TaskB6, blocking=True)

####### Task C #####

def turnMazzerOn():
    # KEEP COMMENTED OUT UNLESS SPOTCHECK
    # tls.mazzer_tool_attach_l_ati()
    
    TaskC1 = [-42.849194, -95.698290, -113.471427, -60.584526, 90.142564, -42.589968]
    TaskC2 = Pose(UR_T_MZR, points.HT(np.array([[0,1,0],[1,0,0],[0,0,-1]]) , np.array([92, -190.3, -140.4])))
    TaskC2.HTPoseLocal(X_rotation(40))

    TaskC3 = Pose(UR_T_MZR, points.HT(np.array([[0,1,0],[1,0,0],[0,0,-1]]) , np.array([100, -181.6, -157.5])))
    TaskC3.HTPoseLocal(translation=np.array([2,2,7]))
    TaskC3.HTPoseLocal(X_rotation(45))
    TaskC4 = [-52.800000, -68.640000, -149.880000, 29.420000, 91.050000, -36.100000]
    TaskC5 = [-12.610000, -32.220000, -149.880000, -9.810000, 91.050000, -36.100000]
    TaskC6 = [-12.610000, -133.070000, 116.260000, -9.810000, 91.050000, -36.100000]

    robot.attach_tool("mazzer_tip")
    UR5.MoveJ(TaskC1, blocking=True)
    #PUSH ON BUTTON
    UR5.MoveL(robot.getCoordinates2(TaskC2), blocking=True)
    TaskC2.HTPoseLocal(translation=np.array([0,0,10]))
    UR5.MoveL(robot.getCoordinates2(TaskC2), blocking=True)
    time.sleep(0.5)
    TaskC2.HTPoseLocal(translation=np.array([0,0,-14]))
    UR5.MoveL(robot.getCoordinates2(TaskC2), blocking=True)
    #WAIT
    time.sleep(15)
    #PUSH OFF BUTTON
    UR5.MoveL(robot.getCoordinates2(TaskC3), blocking=True)
    TaskC3.HTPoseLocal(translation=np.array([2,3,10]))
    UR5.MoveL(robot.getCoordinates2(TaskC3), blocking=True)
    time.sleep(0.5)
    TaskC3.HTPoseLocal(translation=np.array([-2,-3,-14]))
    UR5.MoveL(robot.getCoordinates2(TaskC3), blocking=True)
    time.sleep(0.5)
    TaskC3.HTPoseLocal(translation=np.array([-20]))
    UR5.MoveL(robot.getCoordinates2(TaskC3), blocking=True)
    UR5.MoveJ(TaskC4)
    UR5.MoveJ(TaskC5)
    UR5.MoveJ(TaskC6)

##### Task D #####

def pullDoseBar():

    # KEEP COMMENTED OUT UNLESS SPOTCHECK
    # tls.mazzer_tool_attach_l_ati()

    TaskD1 = [101.444992, -70.379942, 158.430375, -266.579645, -70.862726, -310.514475]
    TaskD2 = [114.136301, -50.841598, 107.451488, -235.299191, -83.437184, -310.117521]

    robot.attach_tool("mazzer_dose_bar")
    UR5.MoveJ(TaskD1)
    UR5.MoveJ(TaskD2)

    client = modbus_scale_client.ModbusScaleClient(host = IP_MAZZER_3)
    if client.server_exists() == False:
        RDK.ShowMessage("No scale detected, output will be simulated.")
        
    client.tare()

    scale_weight = 0
    while (1):
        TaskD3 = Pose(UR_T_MZR, points.HT(np.array([[1,0,0],[0,-1,0],[0,0,-1]]), np.array([84.7,-131.3,-85])))
        TaskD3.HTPoseLocal(X_rotation(24.5),np.array([-4,-20,2]))
        #Lever Point 1
        UR5.MoveL(robot.getCoordinates2(TaskD3), blocking = True)

        scale_weight = client.read()
        print(f"Current Weight: {scale_weight}")
        if (scale_weight > COFFEE_GROUND_WEIGHT):
            print(f"Accepted Weight Reached")
            break
        time.sleep(0.2)
        #lever point 2
        TaskD3.HTPoseLocal(translation=np.array([0,0,-25]))
        UR5.MoveL(robot.getCoordinates2(TaskD3), blocking = True)
        
        #check weight
        scale_weight = client.read()
        print(f"Current Weight: {scale_weight}")
        if (scale_weight > COFFEE_GROUND_WEIGHT):
            print(f"Accepted Weight Reached")
            break

        time.sleep(0.2)
        #lever point 3
        TaskD3.HTPoseLocal(translation=np.array([0,0,-25]))
        UR5.MoveL(robot.getCoordinates2(TaskD3), blocking = True)

        #check weight
        scale_weight = client.read()
        print(f"Current Weight: {scale_weight}")
        if (scale_weight > COFFEE_GROUND_WEIGHT):
            print(f"Accepted Weight Reached")
            break

        time.sleep(0.2)
        #lever point 4 
        TaskD3.HTPoseLocal(translation=np.array([-5,0,-30]))
        UR5.MoveL(robot.getCoordinates2(TaskD3), blocking = True)

        #check weight
        scale_weight = client.read()
        print(f"Current Weight: {scale_weight}")
        if (scale_weight > COFFEE_GROUND_WEIGHT):
            print(f"Accepted Weight Reached")
            break

        time.sleep(0.2)
        #lever point 5
        TaskD3.HTPoseLocal(translation=np.array([-10,0,-30]))
        UR5.MoveL(robot.getCoordinates2(TaskD3), blocking = True)

        #check weight
        scale_weight = client.read()
        print(f"Current Weight: {scale_weight}")
        if (scale_weight > COFFEE_GROUND_WEIGHT):
            print(f"Accepted Weight Reached")
            break

        #go back to beginning
        print("Moving back to start position")
        TaskD3.HTPoseLocal(translation=np.array([30,0,0]))
        UR5.MoveL(robot.getCoordinates2(TaskD3), blocking = True)
        UR5.MoveJ(TaskD2)

    TaskD3.HTPoseLocal(translation=np.array([30,0,0]))
    UR5.MoveL(robot.getCoordinates2(TaskD3), blocking = True)
    UR5.MoveJ(TaskD1)
    

##### Task E #####

def lockMazScale():
    

    TaskE1 = [91.891013, -100.368856, 112.670462, -12.301607, -27.498987, -37.820000]
    TaskE1a = [88.414389, -71.995392, 116.088075, -47.164454, -31.124382, -35.069312]
    TaskE2 = Pose(UR_T_MZRSCL, points.HT(np.array([[-1,0,0],[0,0,1],[0,1,0]]).T, np.array([[41.5,-59.53, -15]]).T))
    TaskE2.HTPoseLocal(rotation=X_rotation(30))
    TaskE2.HTPoseLocal(translation=np.array([35,0,0]))
    TaskE3 = [97.926005, -71.661993, 115.527057, -102.854941, -35.249664, 102.911954]
    TaskE4 = [93.726724, -109.503783, 131.043542, -137.671425, -86.399892, 99.143979]

    robot.attach_tool("mazzer_tip")
    UR5.MoveJ(TaskE1, blocking=True)
    UR5.MoveJ(TaskE1a, blocking=True)
    UR5.MoveL(robot.getCoordinates2(TaskE2), blocking=True)
    TaskE2.HTPoseLocal(translation=np.array([-33, 0, 0,]))
    UR5.MoveL(robot.getCoordinates2(TaskE2), blocking=True)
    time.sleep(0.5)
    TaskE2.HTPoseLocal(translation=np.array([-10, -9, 9,]))
    UR5.MoveL(robot.getCoordinates2(TaskE2), blocking=True)
    time.sleep(0.5)
    UR5.MoveJ(TaskE3)
    UR5.MoveJ(TaskE4)

##### Task F #####

def removeRancMaz():

    tls.mazzer_tool_detach_l_ati()


    # # COMMENT OUT USUALLY
    # tls.rancilio_tool_attach_l_ati()
    
    TaskF3 = Pose(UR_T_MZRSCL, points.HT(np.array([[0,0,1],[0,-1,0],[1,0,0]]).T, np.array([-11.9, -18.6, 10.5])))
    TaskF3.HTPoseLocal(translation=np.array([0,0,-30]))
    TaskF4 = Pose(UR_T_MZRSCL, points.HT(np.array([[0,0,1],[0,-1,0],[1,0,0]]).T, np.array([-11.9, -18.6, 10.5])))

    robot.attach_tool("rancilio")

    TaskF1 = [149.946987, -98.579907, 128.048888, -29.199352, 119.936276, -219.935088]
    TaskF2 = [149.774620, -85.566114, 137.023133, -51.266059, 119.913678, -220.092291]
    UR5.MoveJ(TaskF1)
    UR5.MoveJ(TaskF2)
    UR5.MoveL(robot.getCoordinates2(TaskF3), blocking=True)
    time.sleep(0.5)
    UR5.MoveL(robot.getCoordinates2(TaskF4), blocking=True)
    time.sleep(0.5)
    tls.student_tool_attach()
    time.sleep(1)
    TaskF4.HTPoseLocal(translation=np.array([28, 0, 0]))
    UR5.MoveL(robot.getCoordinates2(TaskF4), blocking=True)

##### Task G #####

def placeRancWDT():

    TaskG1 = [140.880000, -77.330000, 126.430000, -49.070000, 71.440000, -219.750000]
    TaskG2 = [142.734961, -83.484909, 133.072035, -54.924018, 53.259946, -216.549003]
    TaskG3 = Pose(UR_T_WDT, points.HT(np.array([[0,0,1],[0,1,0],[-1,0,0]]).T, np.array([108,0,-42.3])))
    TaskG3.HTPoseLocal(rotation=Y_rotation(1.7))
    TaskG3.HTPoseLocal(translation=np.array([5.5,0,-8.5]))

    robot.attach_tool("rancilio")
    tls.wdt_open()
    UR5.MoveJ(TaskG1)
    UR5.MoveJ(TaskG2)
    time.sleep(1)
    UR5.MoveL(robot.getCoordinates(TaskG3)) 
    
##### Task H #####

def lockWDT():

    TaskH1 = Pose(UR_T_WDT, points.HT(np.array([[0,0,1],[0,1,0],[-1,0,0]]).T, np.array([108,0,-42.3])))
    TaskH1.HTPoseLocal(rotation=Y_rotation(1.7))
    TaskH1.HTPoseLocal(translation=np.array([5.5,0,-8.5]))
    TaskH1.HTPoseLocal(translation=np.array([0,0,-60]))

    TaskH2 = [2.133484, -74.917273, -92.554855, -188.442647, 272.072664, -219.659144]

    robot.attach_tool("rancilio")
    time.sleep(1)
    tls.wdt_shut()
    time.sleep(1)
    tls.student_tool_detach()
    time.sleep(1)
    UR5.MoveL(robot.getCoordinates2(TaskH1))
    TaskH1.HTPoseLocal(translation=np.array([200,0,0]))
    time.sleep(0.5)
    UR5.MoveL(robot.getCoordinates2(TaskH1))

##### Task I #####

def turnWDT():
    tls.mazzer_tool_attach_l_ati()
    robot.attach_tool("mazzer_tip")
    WDT_P_WDT_ROTOR = points.get_point(46)
    
    start_angle = 20.5
    rotations = np.linspace(start_angle, 360 + start_angle, num=10)
    
    def get_wdt_transform(angle):
        WDT_P_WDT_ROTATION = transform([angle], np.zeros(4), rstr="z") @ WDT_P_WDT_ROTOR
        return transform([0,-180,0], WDT_P_WDT_ROTATION, rstr="xyz")
        
    robot.MoveL(robot.getCoordinates(Pose(UR_T_WDT, get_wdt_transform(0))))
    
    # get transforms around circle by rotating around z axis
    WDT_T_WDT_ROTATIONS = []
    for angle in rotations:
        WDT_T_WDT_ROTATIONS.append(get_wdt_transform(angle))
    
    # rotate 5 times
    for i in range(5):
        for T in WDT_T_WDT_ROTATIONS:
            robot.MoveL(robot.getCoordinates(Pose(UR_T_WDT, T)))
            
    robot.MoveL(robot.getCoordinates(Pose(UR_T_WDT, get_wdt_transform(0))))
##### Task J #####

def unlockWDT():

    TaskJ1 = [158.615976, -79.991641, 79.578291, -89.306287, -89.430864, -61.455180]
    TaskJ2 = [2.280000, -91.960000, -133.900000, -136.210000, 273.150000, -217.3500006]
    TaskJ3 = Pose(UR_T_WDT, points.HT(np.array([[0,0,1],[0,1,0],[-1,0,0]]).T, np.array([108,0,-42.3])))
    TaskJ3.HTPoseLocal(rotation=Y_rotation(1.7))
    TaskJ3.HTPoseLocal(translation=np.array([5.5,0,-8.5]))
    TaskJ3.HTPoseLocal(translation=np.array([0,0,-40]))

    robot.attach_tool("rancilio")
    UR5.MoveJ(TaskJ1)

    #COMMENT OUT USUALLY
    # tls.rancilio_tool_attach_r_ati()

    tls.mazzer_tool_detach_r_ati()

    UR5.MoveJ(TaskJ2)
    UR5.MoveL(robot.getCoordinates2(TaskJ3))
    TaskJ3.HTPoseLocal(translation=np.array([0,0,40]))
    time.sleep(1)
    UR5.MoveL(robot.getCoordinates2(TaskJ3))
    tls.student_tool_attach()
    time.sleep(1)
    tls.wdt_open()
    TaskJ3.HTPoseLocal(translation=np.array([45,0,0]))
    UR5.MoveL(robot.getCoordinates2(TaskJ3))

##### Task K #####

def insertRancilloIntoPUQ():
    robot.set_tool("rancilio_base")
    robot.set_frame(UR_T_PUQ)
    
    J_PUQ = [-26.408258, -86.174665, -149.019980, -123.736948, 199.07, -218.904732]

    PUQ_P_PUQ_CLAMP = points.get_point(34)
    PUQ_T_PUQ_CLAMP = transform([-0, -90 + RANC_BASE_ANGLE, 0], PUQ_P_PUQ_CLAMP + np.array([-3, 0, 0, 0]), rstr="xyz")
    PUQ_T_PUQ_CLAMP_HOVER = transform([-0, -90 + RANC_BASE_ANGLE, 0], PUQ_P_PUQ_CLAMP + np.array([10,0,0,0]), rstr="xyz")
    
    robot.tls.wdt_shut()

    robot.MoveJ(J_PUQ)
    robot.MoveLFrame(PUQ_T_PUQ_CLAMP_HOVER)
    robot.MoveLFrame(PUQ_T_PUQ_CLAMP)
    sleep(2)
    robot.MoveLFrame(PUQ_T_PUQ_CLAMP_HOVER)
    
    robot.MoveJ(J_PUQ)
    
##### Task L #####

def insertRancilloIntoGroupHead():
    # transition joint moves
    J = [-110.400000, -76.170000, -149.010000, -123.730000, 249.070000, -218.900000]
    robot.MoveJ(J)
    J_2 = [-86.400000, -96.160000, -139.010000, -123.730000, 329.060000, -218.900000]
    robot.MoveJ(J_2)
    
    robot.set_tool("rancilio_base")
    robot.set_frame(UR_T_RANC)
    
    # J_RANC = [-131.550000, -75.490000, -142.920000, -139.920000, -98.940000, 140.440000]
    
    RANC_P_GROUPHEAD = points.get_point(38)
    
    print(UR_T_RANC)
    
    angles = np.linspace(-45, -RANCILIO_GROUPHEAD_ANGLE, num=15)
    # robot.MoveJ(J_RANC)

    RANC_T_GROUPHEAD_HOVER = transform([0, -90 + RANC_BASE_ANGLE, angles[0]], RANC_P_GROUPHEAD + np.array([0,0,-30,0]), rstr="xyz")
    robot.MoveLFrame(RANC_T_GROUPHEAD_HOVER)
    
    RANC_T_GROUPHEAD_HOVER_FINAL = transform([0, -90 + RANC_BASE_ANGLE, angles[-1]], RANC_P_GROUPHEAD, rstr="xyz")
    
    for angle in angles:
        RANC_T_GROUPHEAD_ROTATED = transform([0, -90 + RANC_BASE_ANGLE, angle], RANC_P_GROUPHEAD, rstr="xyz")
        robot.MoveLFrame(RANC_T_GROUPHEAD_ROTATED)
        
    robot.tls.student_tool_detach()
    
    tool_transform = transform(np.zeros(3), np.array([0, 0, 100]))
    robot.MoveLFrame(RANC_T_GROUPHEAD_HOVER_FINAL, tool_transform=tool_transform)

    # robot.MoveJ(J_RANC)

##### Task M #####

def dispenseCup():
    SLEEP_TIME = 1
    robot.set_tool("mazzer_tip")
    robot.set_frame(UR_T_CDIS)
    cup_disp_p_disp_open = points.get_point(18)
    cup_disp_p_disp_shut = points.get_point(19)

    OPEN_FUDGE_FACTOR = -5
    r_cup_disp = [0, 0, -180]
    cup_disp_T_disp_open = transform(np.zeros(3), [0, 0, OPEN_FUDGE_FACTOR, 1]) @ transform(r_cup_disp, cup_disp_p_disp_open)
    cup_disp_T_disp_shut =  transform(r_cup_disp, cup_disp_p_disp_shut)
    cup_disp_T_disp_shut_hover = transform(np.zeros(3), [15, 0, 0, 1]) @ cup_disp_T_disp_shut
    
    
    # J_rancillo = [-115.000000, -65.000000, -90.000000, -90.000000, 90.000000, 0.000000]
    
    # J_rancillo = [-131.880000, -75.520000, -136.280000, -28.530000, 71.410000, 90.360000]
    
    robot.tls.mazzer_tool_attach_r_ati()
    sleep(SLEEP_TIME)
    
    
    J_cup_disp_inter = [10.000000, -110.000000, 133.000000, -19.990000, 99.000000, -89.990000]
    
    robot.MoveJ(J_cup_disp_inter)
    sleep(SLEEP_TIME)
    
    J_cup_disp = [10.000000, -100.000000, 120.000000, -19.990000, 99.000000, -89.990000]
    robot.MoveJ(J_cup_disp)
    sleep(SLEEP_TIME)
    
    robot.MoveLFrame(cup_disp_T_disp_shut_hover)
    sleep(SLEEP_TIME)
    
    robot.MoveLFrame(cup_disp_T_disp_shut)
    sleep(SLEEP_TIME)
    
    robot.MoveLFrame(cup_disp_T_disp_open)
    sleep(SLEEP_TIME)

    robot.MoveLFrame(cup_disp_T_disp_shut)
    sleep(SLEEP_TIME)

    robot.MoveLFrame(cup_disp_T_disp_shut_hover)
    sleep(SLEEP_TIME)
    
    robot.MoveJ(J_cup_disp)
    
    sleep(SLEEP_TIME)
    robot.MoveJ(J_cup_disp_inter)
    
    robot.tls.mazzer_tool_detach_r_ati()
    
##### Task N #####

def pickupCup():
    robot.set_tool("cup_tool_shut")
    robot.tls.cup_tool_attach_r_ati()
    robot.set_frame(UR_T_CDIS)
    CUP_DISP_P_CUP = points.get_point(20)
    
    r_cup = [0, 0, 0]
    
    robot.MoveJ([-107.520000, -71.610000, -141.390000, -126.960000, -10.000000, -242.520000])
    
    CUP_OFFSET = 31
    UR_T_CUP_HOVER = transform(r_cup, CUP_DISP_P_CUP + np.array([CUP_OFFSET, 0, -60, 0]), rstr="xyz")
    UR_T_CUP = transform(r_cup, CUP_DISP_P_CUP + np.array([CUP_OFFSET,0,0,0]), rstr="xyz")
    UR_T_CUP_UP = transform(r_cup, CUP_DISP_P_CUP + np.array([50,0,0,0]), rstr="xyz")
    UR_T_CUP_UP_HOVER = transform(r_cup, CUP_DISP_P_CUP + np.array([50,0,-100,0]), rstr="xyz")
    UR_T_CUP_UP_HOVER_UP = transform(r_cup, CUP_DISP_P_CUP + np.array([100,0,-100,0]), rstr="xyz")

    robot.MoveLFrame(UR_T_CUP_HOVER) # hover
    robot.tls.cup_tool_open_ur5()
    robot.MoveLFrame(UR_T_CUP) # toward cup
    robot.tls.cup_tool_shut_ur5()
    robot.MoveLFrame(UR_T_CUP_UP) # up
    robot.MoveLFrame(UR_T_CUP_UP_HOVER) # up and back
    robot.MoveLFrame(UR_T_CUP_UP_HOVER_UP) # up and back more
    
    robot.set_frame(UR_T_RS)
    
    # print(UR_T_RS)
    
    RS_P_CUP = points.get_point(41)
    
    r_cup = [30, -90, 180]
    
    RS_T_CUP = transform(r_cup, RS_P_CUP + np.array([0, 0, CUP_HEIGHT + 15, 0]), rstr="xyz")
    
    print(UR_T_RS @ RS_T_CUP)

    robot.MoveJ([-136.730000, -75.680000, -133.040000, -154.500000, -79.980000, -222.560000])
    
    robot.MoveLFrame(RS_T_CUP)
    
    robot.tls.cup_tool_open_ur5()
    
    tt = transform(np.zeros(3), np.array([0,0,100]))
    robot.MoveLFrame(RS_T_CUP, tt)
    robot.tls.cup_tool_shut_ur5()
    
    r_cup_leave = [30, -90, 180]
    RS_T_CUP_LEAVE = transform(r_cup_leave, RS_P_CUP + np.array([0, 0, CUP_HEIGHT - 30, 0]), rstr="xyz")
    
    tt = transform(np.zeros(3), np.array([0,0,100]))
    robot.MoveLFrame(RS_T_CUP_LEAVE, tt)
    
    r_cup_leave2 = [0, -90, 180]
    RS_T_CUP_LEAVE = transform(r_cup_leave2, RS_P_CUP + np.array([0, 0, CUP_HEIGHT - 30, 0]), rstr="xyz")
    tt_leave2 = transform(np.zeros(3), np.array([0,0,200]))
    robot.MoveLFrame(RS_T_CUP_LEAVE, tt_leave2)
    
    robot.MoveJ([-148.400000, -76.090000, -145.400000, -137.060000, -38.410000, -219.560000])
    
    robot.MoveJ([-148.400000, -66.090000, -105.400000, -137.060000, 91.590000, -219.560000])
    robot.tls.cup_tool_detach_r_ati()
    
    
def removeRancilioTool():
    # transition joint moves
    J = [-110.400000, -76.170000, -149.010000, -123.730000, 249.070000, -218.900000]
    robot.MoveJ(J)
    J_2 = [-86.400000, -96.160000, -139.010000, -123.730000, 329.060000, -218.900000]
    robot.MoveJ(J_2)
    
    robot.set_tool("rancilio_base")
    robot.set_frame(UR_T_RANC)
    
    # J_RANC = [-131.550000, -75.490000, -142.920000, -139.920000, -98.940000, 140.440000]
    
    RANC_P_GROUPHEAD = points.get_point(38)
    
    print(UR_T_RANC)
    
    angles = np.linspace(-RANCILIO_GROUPHEAD_ANGLE, -45, num=15)
    # robot.MoveJ(J_RANC)

    RANC_T_GROUPHEAD_HOVER = transform([0, -90 + RANC_BASE_ANGLE, angles[0]], RANC_P_GROUPHEAD + np.array([0,0,0,0]), rstr="xyz")
    tool_transform = transform(np.zeros(3), np.array([0, 0, 100]))
    robot.MoveLFrame(RANC_T_GROUPHEAD_HOVER, tool_transform=tool_transform)
    
    RANC_T_GROUPHEAD_ROTATED = transform([0, -90 + RANC_BASE_ANGLE, angles[0]], RANC_P_GROUPHEAD, rstr="xyz")
    robot.MoveLFrame(RANC_T_GROUPHEAD_ROTATED)
    
    robot.tls.student_tool_attach()
    
    for angle in angles:
        RANC_T_GROUPHEAD_ROTATED = transform([0, -90 + RANC_BASE_ANGLE, angle], RANC_P_GROUPHEAD, rstr="xyz")
        robot.MoveLFrame(RANC_T_GROUPHEAD_ROTATED)
        
    RANC_T_GROUPHEAD_HOVER_FINAL = transform([0, -90 + RANC_BASE_ANGLE, angles[-1]], RANC_P_GROUPHEAD + np.array([0, 0, -25, 0]), rstr="xyz")
    robot.MoveLFrame(RANC_T_GROUPHEAD_HOVER_FINAL)
    tool_transform = transform(np.zeros(3), np.array([0, 0, 100]))
    robot.MoveLFrame(RANC_T_GROUPHEAD_HOVER_FINAL, tool_transform=tool_transform)
    
    RANC_T_GROUPHEAD_LEAVE = transform([0, -90 + RANC_BASE_ANGLE, angles[0]], RANC_P_GROUPHEAD + np.array([0, 0, -25, 0]), rstr="xyz")
    tool_transform = transform(np.zeros(3), np.array([0, 0, 200]))
    robot.MoveLFrame(RANC_T_GROUPHEAD_LEAVE, tool_transform=tool_transform)
    
    # robot.MoveJ([-111.580000, -71.650000, -111.650000, -124.920000, 290.810000, -220.280000])
    
    # robot.MoveJ([-111.580000, -71.650000, -111.640000, -124.910000, 290.810000, -40.000000])
    
    robot.MoveJ([-101.580000, -91.650000, -121.640000, -124.910000, 260.810000, -219])
    robot.MoveJ([-101.580000, -91.650000, -121.640000, -124.910000, 260.810000, -40])
    
    # robot.MoveJ(J_RANC)




if __name__ == "__main__":
    # robot.run_program("Reset_Simulation_R")

    # rancilioToScale()
    # unlockMazScale()
    # turnMazzerOn()
    # pullDoseBar()
    # lockMazScale()
    removeRancMaz()
    placeRancWDT()
    # lockWDT()
    # turnWDT()
    # unlockWDT()
    # insertRancilloIntoPUQ()
    # insertRancilloIntoGroupHead()
    # dispenseCup()
    # pickupCup()

    # Yeni's Tasks
    # yc.taskO()
    # yc.taskP()
    # yc.taskQ()
    # robot.tls.rancilio_tool_attach_l_ati()
    # removeRancilioTool()
    # yc.taskT()
    # yc.taskU()
    # yc.taskV()
    # yc.taskR() # Robot may go out of bounds. Need to verify this with a TA




