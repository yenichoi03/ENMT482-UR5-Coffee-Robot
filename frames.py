import numpy as np
from numpy import cos, sin, pi
import robodk.robomath as rm
import numpy.linalg as la
from robodk.robolink import *
from robodk import *
import tools
# Importing the UR5 pose conversion functions



#---------------------------------------------------
# Helper Functions
#---------------------------------------------------

def HT(rotation_F2_F1: np.ndarray , translation_F2_F1: np.ndarray) -> np.ndarray:
    """
    Takes a rotation matrix and translation vector for moving from frame 1 to frame 2
    rotation_F2_F1 is a 3,3 matrix
    translation_F2_F1 is a 3,1 vector
    """

    # Rotation 
    transform = np.zeros((4,4))
    transform[0:3,0:3] = rotation_F2_F1
    transform[-1,-1] = 1

    # Translation
    shape = np.shape(translation_F2_F1)
    if (shape == (3,1)):
        transform[0:3,3] = translation_F2_F1.T
    elif (shape == (3,) or shape == (3,)):
        transform[0:3,3] = translation_F2_F1.T
    return transform 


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
                        [0,  cos(theta_rads), -sin(theta_rads)],
                        [0, sin(theta_rads), cos(theta_rads)],
                        ])
    return rotation

#---------------------------------------------------
# Classes
#---------------------------------------------------
class Robot:
    def __init__(self, runmode):
        self.robotPose = HT(np.identity(3), np.zeros(3))
        self.tool = "none"
        self.coordinates = None
        self.frame = np.identity(4)
        
        self.RDK = Robolink()

        self.RDK.setRunMode(runmode)

        self.UR5 = self.RDK.Item("UR5", ITEM_TYPE_ROBOT)
        self.tls = tools.Tools(self.RDK)
        
    def get_robot_objects(self):
        """Gets the robot objects from the RoboDK station tree"""
        return self.RDK, self.UR5, self.tls
        
    def MoveJ(self, J, wait=True):
        self.UR5.MoveJ(J, wait)
        
    def MoveL(self, mat, wait=True):
        if isinstance(mat, rm.Mat):
            roboDk_mat = mat
        elif isinstance(mat, list):
            roboDk_mat = rm.Mat(mat)
        elif isinstance(mat, np.ndarray):
            roboDk_mat = rm.Mat(mat.tolist())
        else:
            raise TypeError("mat must be of type rm.Mat, list, or np.ndarray")
        self.UR5.MoveL(roboDk_mat, wait)

    def MoveLFrame(self, mat, tool_transform=np.identity(4), wait=True):
        pose = self.getCoordinates(Pose(self.frame, mat), tool_transform=tool_transform)
        try:
            self.MoveL(pose, wait)
        except TargetReachError:
            print("Target is out of reach")
            print("Pose: ")
            print(pose)
        
    def MoveTo(self, target_name, wait=True):
        target = self.RDK.Item(target_name, ITEM_TYPE_TARGET)
        self.UR5.MoveJ(target, wait)
        
    def run_program(self, name):
        robot_program = self.RDK.Item(name, ITEM_TYPE_PROGRAM)
        robot_program.RunCode()
        
    def pose(self):
        """Returns the pose"""
        return self.robotPose 

    def info(self):
        """Prints info about the robot"""
        print(f"Current Robot Tool: {self.tool}" )
        print(f"Current Robot Relative Pose:")
        print(self.robotPose)
        
    def set_tool(self, tool: str):
        self.attach_tool(tool)
        
    def set_frame(self, frame: np.ndarray):
        """ Sets the frame HT"""
        self.frame = frame

    def attach_tool(self, tool: str):
        """Attaches tool head to the robot class and updates the relative pose of the TCP"""
        self.TCP_T_TOOL = HT(Z_rotation(-50), np.zeros(3))
        self.tool = tool

        if (tool == "mazzer_tip"):
            TOOL_T_MAZZER_TIP = HT(np.identity(3), np.array([0,0,102.82]))
            self.robotPose = self.TCP_T_TOOL @ TOOL_T_MAZZER_TIP

        elif (tool == "mazzer_dose_bar"):
            TOOL_T_MAZZER_DOSE_BAR = HT(np.identity(3), np.array([-50, 0, 67.06]))
            self.robotPose = self.TCP_T_TOOL @ TOOL_T_MAZZER_DOSE_BAR

        #rancilio tool adaptor
        elif (tool == "rancilio"):
            TOOL_T_RANCILIO = HT(np.identity(3), np.array([-32., 0, 28.07]))
            self.robotPose = self.TCP_T_TOOL @ TOOL_T_RANCILIO
            
        elif (tool == "rancilio_base"):
            TOOL_T_RANCILIO_BASE = HT(np.identity(3), np.array([28.7, 0., 146.3]))
            self.robotPose = self.TCP_T_TOOL @ TOOL_T_RANCILIO_BASE

        elif (tool == "rancilio_2"):
            TOOL_T_RANCILIO_2 = HT(np.identity(3), np.array([-32., 0, 28.07]))
            TOOL_T_RANCILIO_ROTATION = HT(Y_rotation(-1.7), np.zeros(3))
            self.robotPose = self.TCP_T_TOOL  @ TOOL_T_RANCILIO_ROTATION @ TOOL_T_RANCILIO_2

        elif (tool == "cup_tool_open"):
            TOOL_T_CUP_OPEN = HT(np.identity(3), np.array([-104.5, 0, 186.62]))
            self.robotPose = self.TCP_T_TOOL @ TOOL_T_CUP_OPEN

        elif (tool == "cup_tool_shut"):
            TOOL_T_CUP_CLOSE = HT(np.identity(3), np.array([-53.5, 0, 186.62]))
            self.robotPose = self.TCP_T_TOOL @ TOOL_T_CUP_CLOSE
        elif (tool == "none"):
            self.robotPose = HT(np.identity(3), np.zeros(3))

        else:
            raise ValueError("Invalid Tool, Check Spelling")



    def getCoordinates(self, pose, tool_transform=np.identity(4)):
        robot_coordinates = pose.globalPose() @ la.inv(tool_transform) @ la.inv(self.robotPose)

        return UR_2_Pose(Pose_2_UR(rm.Mat(robot_coordinates.tolist())))
    
    def getCoordinates2(self, pose):

        robot_coordinates = pose.globalPose() @ la.inv(self.robotPose)

        return UR_2_Pose(Pose_2_UR(robot_coordinates))

# class Frame:
#     """
#     This class is used for the different points of interest around the area
#     the pose will be of the form UR5_T_local

#     """
#     def __init__(self, localRotation, localTranslation):
#         self.localFrame = HT(localRotation, localTranslation)

    

class Pose:
    """
    This class is used to define a pose of a point which is defined in a local coordinate space 
    """
    def __init__(self, localframe, localpose):
        self.localframe = localframe
        self.localpose = localpose
        self.globalpose = localframe @ localpose

    def globalPose(self):
        """
        This function is used to get the global pose of the desired point 
        """
        return self.globalpose

    def HTPoseLocal(self, rotation=np.identity(3), translation=np.zeros(3)):

        self.localpose = self.localpose @ HT(rotation, translation)
        self.globalpose = self.localframe @ self.localpose

