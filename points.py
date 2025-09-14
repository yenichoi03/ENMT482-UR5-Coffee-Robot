import numpy as np
import pandas as pd
import numpy.linalg as la

"""
This file is used to get the points from the points excel sheet
"""

def get_points():
    file = pd.read_excel("points.xlsx", sheet_name = "robot_3")
    points_array = file.to_numpy()
    points_dict = {}
    for i in range(len(points_array[:,0])):
        points_dict[points_array[i,0]] = points_array[i,[4,5,6]]
    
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


def coordinateFrameMatrix3point(F1P1, F1P2, F1P3):
    """
    Converts from one coordinate system to another assuming you know which points to correctly plug in for the direction vector of the new system
    """
    X_F2_F1 = ((F1P2 - F1P1)/(la.norm(F1P2 - F1P1))).reshape(-1,1)# the x axis transformation of frame 2 in terms of frame 1 
    # print(f"X transform : {X_F2_F1}")
    Y_F2_F1 = ((F1P3 - F1P1)/(la.norm(F1P3 - F1P1))).reshape(-1,1)
    # print(f"Y transform : {Y_F2_F1}")
    Z_F2_F1 = (la.cross(Y_F2_F1.T, X_F2_F1.T)).T
    # print(f"Y transform : {Z_F2_F1}")

    F2_transform = np.concatenate((X_F2_F1, Y_F2_F1, Z_F2_F1), axis=1)
    # print (f"Rotation matrix: {F2_transform}")
    return F2_transform



points = get_points()

Rotation_mazzer_world  = coordinateFrameMatrix3point(points[3], points[4], points[5])


