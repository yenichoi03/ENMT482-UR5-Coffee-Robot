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

points = get_points()

rotation  = coordinateFrameMatrix(points[23], points[21], points[22], points[5], points[3], points[4])

transform = np.zeros((4,4))

transform[0:3,0:3] = rotation

transform[0:3,3:] = points[3].reshape(-1,1)

transform[-1:-1] = 1 

print (points[23] @ rotation + points[3]) 



