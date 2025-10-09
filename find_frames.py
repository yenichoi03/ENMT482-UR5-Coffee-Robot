import pandas as pd
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import minimize
from points import get_point

def transform(r, t, rstr="xyz"):
    if len(t) == 3:
        tx, ty, tz = t
    elif len(t) == 4:
        tx, ty, tz, _ = t
    else:
        raise ValueError("t must be length 3 or 4")
    
    R = Rotation.from_euler(rstr, r, degrees=True).as_matrix()
    # sometimes R has shape (3,3,1), sometimes (3,3)
    if len(np.shape(R)) == 3:
        R = R[0]
        
    return np.array([
        [R[0, 0], R[0, 1], R[0, 2], tx],
        [R[1, 0], R[1, 1], R[1, 2], ty],
        [R[2, 0], R[2, 1], R[2, 2], tz],
        [0,       0,       0,       1]
    ])
    
    
def find_transform(A_p_origin, A_p, B_p, A_p2=None, B_p2=None, rstr="xyz"):
    ''' Finds a transformation T such that T @ B_p = A_p and T @ B_p2 = A_p2 (if provided)
    use rstr to restrict rotation search space'''
    def objective(x):
        T = transform(x, A_p_origin, rstr)
        est_A_p = T @ B_p
        result = np.sum((est_A_p - A_p)**2)
        if A_p2 is not None:
            est_A_p2 = T @ B_p2
            result += np.sum((est_A_p2 - A_p2)**2)
        return result
    
    x0 = np.zeros(len(rstr))
    res = minimize(objective, x0, method="SLSQP", bounds=[(-180, 180)]*len(rstr))
    return transform(res.x, A_p_origin, rstr), res.x

def main():
    UR_P_MAZZER = get_point(3)

    UR_P_MAZZER_DOSE_HOPPER_LID_EDGE = get_point(4)
    MAZZER_P_MAZZER_DOSE_HOPPER_LID_EDGE = get_point(22)

    UR_P_MAZZER_BEAN_HOPPER_APEX = get_point(5)
    MAZZER_P_MAZZER_BEAN_HOPPER_APEX = get_point(23)

    UR_T_MAZZER, r = find_transform(UR_P_MAZZER, UR_P_MAZZER_DOSE_HOPPER_LID_EDGE, MAZZER_P_MAZZER_DOSE_HOPPER_LID_EDGE, UR_P_MAZZER_BEAN_HOPPER_APEX, MAZZER_P_MAZZER_BEAN_HOPPER_APEX)
    
    print("UR_T_MAZZER = ")
    print(UR_T_MAZZER)
    print("r = ", r)
    
    UR_P_WDT = get_point(14)
    UR_P_WDT_DT_PLATE = get_point(15)
    
    WDT_P_WDT_DT_PLATE = get_point(45)
    
    UR_T_WDT, r = find_transform(UR_P_WDT, UR_P_WDT_DT_PLATE, WDT_P_WDT_DT_PLATE, rstr="z")
    print("UR_T_WDT = ")
    print(UR_T_WDT)
    print("r = ", r)
    
    UR_P_PUQ = get_point(8)
    UR_P_PUQ_LID = get_point(9)
    PUQ_P_PUQ_LID = get_point(33)
    
    UR_T_PUQ, r = find_transform(UR_P_PUQ, UR_P_PUQ_LID, PUQ_P_PUQ_LID, rstr="z")
    print("UR_T_PUQ = ")
    print(UR_T_PUQ)
    print("r = ", r)
    
    print(get_point(55))
    print(get_point(54))
    
    UR_P_RANCILLO = get_point(10)
    UR_P_RANCILLO_EXTRA = get_point(11)
    RANCILLO_P_EXTRA = get_point(36)

    UR_T_RANC, r = find_transform(UR_P_RANCILLO, UR_P_RANCILLO_EXTRA, RANCILLO_P_EXTRA)

    print("UR_T_RANC = ")
    print(UR_T_RANC)
    print("r = ", r)
    
    
    UR_P_RS = get_point(12)
    UR_P_RS_TOP_COVER = get_point(13)
    RS_P_RS_TOP_COVER = get_point(40)
    
    UR_T_RS, r = find_transform(UR_P_RS, UR_P_RS_TOP_COVER, RS_P_RS_TOP_COVER, rstr="z")
    print("UR_T_RS = ")
    print(UR_T_RS)
    print("r = ", r)
    

if __name__ == "__main__":
    main()
    
