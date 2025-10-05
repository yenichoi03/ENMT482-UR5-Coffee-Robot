import numpy as np
import pandas as pd
import numpy.linalg as la

"""
This file is used to get the points from the points excel sheet
"""

points = pd.read_excel('points.xlsx', sheet_name='robot_3', index_col=None)

def get_point(key):
    p = points[points["Key"] == key]
    return np.array([p["X"].values[0], p["Y"].values[0], p["Z"].values[0], 1])

def get_points():
    file = pd.read_excel("points.xlsx", sheet_name = "robot_3")
    points_array = file.to_numpy()
    points_dict = {}
    for i in range(len(points_array[:,0])):
        points_dict[points_array[i,0]] = points_array[i,[4,5,6]].reshape(-1, 1)
    
    return points_dict



def coordinateFrameMatrix(F1P1, F1P2, F1P3, F2P1, F2P2, F2P3):
    """
    Converts between two different coordinate systems provided, three point points are known in both systems 
    F1 -> frame 1, P1 -> point 1.
    """
    # Ensure inputs are float numpy arrays
    F1P1, F1P2, F1P3 = map(lambda x: np.asarray(x, dtype=float), [F1P1, F1P2, F1P3])
    F2P1, F2P2, F2P3 = map(lambda x: np.asarray(x, dtype=float), [F2P1, F2P2, F2P3])

    # Create direction vectors in each frame
    F1V1 = (F1P2 - F1P1).reshape(-1, 1)
    F1V2 = (F1P3 - F1P1).reshape(-1, 1)
    F1V3 = np.cross(F1V1.ravel(), F1V2.ravel()).reshape(-1, 1)  # Ensure orthogonality

    F2V1 = (F2P2 - F2P1).reshape(-1, 1)
    F2V2 = (F2P3 - F2P1).reshape(-1, 1)
    F2V3 = np.cross(F2V1.ravel(), F2V2.ravel()).reshape(-1, 1)

    # Build orthonormal basis matrices (if needed, you can normalize)
    F1Basis = np.concatenate((F1V1, F1V2, F1V3), axis=1)
    F2Basis = np.concatenate((F2V1, F2V2, F2V3), axis=1)

    # If the vectors are orthonormal, use transpose instead of inverse
    # Otherwise, use np.linalg.inv (but ensure they're full rank!)
    try:
        R_F1_F2 = F2Basis @ la.inv(F1Basis)
    except la.LinAlgError:
        raise ValueError("F1Basis is not invertible. Make sure the points are not colinear.")

    return R_F1_F2

def get_rotation_matrix(axis: str, angle_degrees: float) -> np.ndarray:
    """
    Returns the 3x3 rotation matrix for a rotation around the specified axis.
    
    Parameters:
        axis (str): One of 'x', 'y', or 'z' indicating the rotation axis.
        angle_degrees (float): The rotation angle in degrees.
    
    Returns:
        np.ndarray: A 3x3 rotation matrix.
    """
    angle_radians = np.deg2rad(angle_degrees)
    c = np.cos(angle_radians)
    s = np.sin(angle_radians)

    if axis.lower() == 'x':
        return np.array([
            [1,  0,  0],
            [0,  c, -s],
            [0,  s,  c]
        ])
    elif axis.lower() == 'y':
        return np.array([
            [ c, 0, s],
            [ 0, 1, 0],
            [-s, 0, c]
        ])
    elif axis.lower() == 'z':
        return np.array([
            [c, -s, 0],
            [s,  c, 0],
            [0,  0, 1]
        ])
    else:
        raise ValueError("Axis must be 'x', 'y', or 'z'.")


def coordinateFrameMatrix3point(F1P1, F1P2, F1P3):
    """
    Converts from one coordinate system to another assuming you know which points to correctly plug in for the direction vector of the new system
    """
    X_F2_F1 = ((F1P2 - F1P1)/(la.norm(F1P2 - F1P1)))# the x axis transformation of frame 2 in terms of frame 1 
    # print(f"X transform : {X_F2_F1}")
    Y_F2_F1 = ((F1P3 - F1P1)/(la.norm(F1P3 - F1P1)))
    # print(f"Y transform : {Y_F2_F1}")
    Z_F2_F1 = (la.cross(Y_F2_F1.T, X_F2_F1.T)).T
    # print(f"Y transform : {Z_F2_F1}")

    F2_transform = np.concatenate((X_F2_F1, Y_F2_F1, Z_F2_F1), axis=1)
    # print (f"Rotation matrix: {F2_transform}")
    return F2_transform


def coordinateFrameMatrix2point(F1P1, F1P2, F2P1, F2P2 , rotation_axis = 0):
    """
    finds the rotation matrix between a two frames given two points of relation between the two coordinate frames
    axis = 0 means rotation about x, axis = 1 means rotation about y, axis = 2 means rotation about z. 
    a.b = |a|*|b|cos(theta)
    """
    vector_a = (F1P2 - F1P1)
    vector_b = (F2P2 - F2P1)

    cos_theta = (vector_a.T @ vector_b / (la.norm(vector_b) * la.norm(vector_a)))
    # print(cos_theta)
    theta = np.arccos(cos_theta[0,0]) * 180 / np.pi
    F2_transform = get_rotation_matrix('z', theta)
    return F2_transform


def HT(rotation_F2_F1: np.ndarray , translation_F2_F1: np.ndarray) -> np.ndarray:
    """
    Takes a rotation matrix and translation vector for moving from frame 1 to frame 2

    rotation_F2_F1 is a 3,3 matrix
    translation_F2_F1 is a 3,1 vector
    """
    transform = np.zeros((4,4))
    transform[0:3,0:3] = rotation_F2_F1
    transform[-1,-1] = 1
    # print (translation_F2_F1)
    transform[0:3,3] = translation_F2_F1.T
    # print(f"waa{ transform[0:3,3]}")
    # print(f"transform matrix: ")
    # print(transform)
    return transform 

def resize3to4(point):
    """Reshapes a point to have 4 dimensionality such that homogeneous transform works"""
    resize = np.zeros((4,1))
    resize[0:3,0] = point.T
    resize[-1,0] = 1
    return resize


# points = get_points()

# Rotation_mazzer_world  = coordinateFrameMatrix3point(points[3], points[4], points[5])

# Rotation_mazzerscale_world = coordinateFrameMatrix2point(points[6], points[7], points[27], points[28] , rotation_axis = 0)

# T_mazzer_world = HomogeneousTransform(Rotation_mazzer_world, points[3])

# T_mazzerscale_world = HomogeneousTransform(Rotation_mazzerscale_world.T, points[6])

# print(np.round(T_mazzerscale_world, 3))



# print(point_23)

# print(T_mazzer_world @ point_23)
# print(T_mazzerscale_world @ point_28)
# print(f"39->40{points[40]-points[39]}")
# print(f"7->8{points[8]-points[7]}")