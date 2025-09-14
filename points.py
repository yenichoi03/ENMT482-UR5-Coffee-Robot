import numpy as np
import pandas as pd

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
    """



print(get_points())