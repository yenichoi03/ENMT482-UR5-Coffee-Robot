import numpy as np
from numpy import cos, sin, pi
import robodk.robomath as rm
import numpy.linalg as la
import math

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
    rotation = np.array([[cos(theta_z), -sin(theta_z), 0],
                        [sin(theta_z),  cos(theta_z), 0],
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

def arctangent_deg(sine, cosine):
    """Returns the arctangent in degrees"""
    return math.degrees(math.atan2(sine, cosine))
#---------------------------------------------------
# Classes
#---------------------------------------------------

class Robot:
    """
    This class defines the reference frame for the robot which can be updated depending on the tool
    """
    def __init__(self):
        self.robotPose = HT(np.identity(3), np.zeros(3))
        self.tool = "none"
        self.coordinates = None

    def pose(self):
        """Returns the pose"""
        return self.robotPose 

    def info(self):
        """Prints info about the robot"""
        print(f"Current Robot Tool: {self.tool}" )
        print(f"Current Robot Relative Pose:")
        print(self.robotPose)

    def attach_tool(self, tool: str):
        """Attaches tool head to the robot class and updates the relative pose of the TCP"""
        TCP_T_TOOL = HT(Z_rotation(-50), np.zeros(3))
        self.tool = tool

        if (tool == "mazzer_tip"):
            TOOL_T_MAZZER_TIP = HT(np.identity(3), np.array([0,0,102.82]))
            self.robotPose = TCP_T_TOOL @ TOOL_T_MAZZER_TIP

        elif (tool == "mazzer_dose_bar"):
            TOOL_T_MAZZER_DOSE_BAR = HT(np.identity(3), np.array([-50, 0, 67.06]))
            self.robotPose = TCP_T_TOOL @ TOOL_T_MAZZER_DOSE_BAR

        #rancilio tool adaptor
        elif (tool == "rancilio"):
            TOOL_T_RANCILIO = HT(np.identity(3), np.array([-32, 0, 28.07]))
            self.robotPose = TCP_T_TOOL @ TOOL_T_RANCILIO

        elif (tool == "cup_tool_open"):
            TOOL_T_CUP_OPEN = HT(np.identity(3), np.array([-104.5, 0, 186.62]))
            self.robotPose = TCP_T_TOOL @ TOOL_T_CUP_OPEN

        elif (tool == "cup_tool_shut"):
            TOOL_T_CUP_CLOSE = HT(np.identity(3), np.array([-53.5, 0, 186.62]))
            self.robotPose = TCP_T_TOOL @ TOOL_T_CUP_CLOSE

        
        elif (tool == "none"):
            self.robotPose = HT(np.identity(3), np.zeros(3))
        else:
            print("Invalid Tool, Check Spelling")


    def getCoordinates(self, pose):
        
        robot_coordinates = pose.globalPose() @ la.inv(self.robotPose)
        return rm.Mat(robot_coordinates.tolist())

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

