#*****************************************************************************
#
#   Module:         robodk_basics.py
#   Project:        UC-02-2024 Coffee Cart Modifications
#
#   Repository:     robodk_stations 
#   Target:         N/A 
#
#   Author:         Rodney Elliott
#   Date:           19 June 2025 
#
#   Description:    Example code showing basic use of the RoboDK Python API.
#
#*****************************************************************************
#
#   Copyright:      (C) 2025 Rodney Elliott
#
#   This file is part of Coffee Cart Modifications.
#
#   Coffee Cart Modifications is free software: you can redistribute it and/or
#   modify it under the terms of the GNU General Public License as published by
#   the Free Software Foundation, either version 3 of the license, or (at your
#   option) any later version.
#
#   Coffee Cart Modifications is distributed in the hope that it will be useful,
#   but WITHOUT ANY WARRANTY; without even the implied warranty of
#   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the GNU General
#   Public License for more details.
#
#   You should of received a copy of the GNU General Public License along with
#   Coffee Cart Modifications. If not, see <https://www.gnu.org/licenses/>.
#
#*****************************************************************************

##
#   @file robodk_basics.py
#
#   @brief Example code showing basic use of the RoboDK Python API.
#
#   __robodk_basics__ provides a basic Python framework that students may use
#   as a starting point for their manipulator assignment.

#*****************************************************************************
#   Modules
#*****************************************************************************

from time import sleep
from robodk.robolink import *  # type: ignore
import pandas as pd
import numpy as np
import robodk.robomath as rm
from scipy.spatial.transform import Rotation
from scipy.optimize import minimize
from numpy.linalg import inv

import tools


IS_SIMULATED = True

SLEEP_TIME = 1 if IS_SIMULATED else 0

class Robot:
    def __init__(self, runmode):
        self.RDK = Robolink()

        self.RDK.setRunMode(runmode)
        # RDK.setRunMode(RUNMODE_RUN_ROBOT)

        self.UR5 = self.RDK.Item("UR5", ITEM_TYPE_ROBOT)
        self.tls = tools.Tools(self.RDK)
        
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
        
    def MoveTo(self, target_name, wait=True):
        target = self.RDK.Item(target_name, ITEM_TYPE_TARGET)
        self.UR5.MoveJ(target, wait)
        
    def run_program(self, name):
        robot_program = self.RDK.Item(name, ITEM_TYPE_PROGRAM)
        robot_program.RunCode()
        
        



#*****************************************************************************
#   Code 
#*****************************************************************************

points = pd.read_excel('points.xlsx', sheet_name='robot_3', index_col=None)

def get_point(key):
    p = points[points["Key"] == key]
    return np.array([p["X"].values[0], p["Y"].values[0], p["Z"].values[0], 1])

def transform(r, t):
    theta, phi, psi = r 
    tx, ty, tz, _ = t
    R = Rotation.from_euler('xyz', [theta, phi, psi], degrees=True).as_matrix()
    return np.array([
        [R[0, 0], R[0, 1], R[0, 2], tx],
        [R[1, 0], R[1, 1], R[1, 2], ty],
        [R[2, 0], R[2, 1], R[2, 2], tz],
        [0,       0,       0,       1]
    ])
    
    
def find_transform(A_p_origin, A_p, B_p, A_p2=None, B_p2=None):
    def objective(x):
        T = transform(x, A_p_origin)
        est_A_p = T @ B_p
        result = np.sum((est_A_p - A_p)**2)
        if A_p2 is not None:
            est_A_p2 = T @ B_p2
            result += np.sum((est_A_p2 - A_p2)**2)
        return result
    
    x0 = [0, 0, 60]
    res = minimize(objective, x0, method="SLSQP")
    return transform(res.x, A_p_origin), res.x

tcp_T_mazzer_tool = transform([0, 0, 0], get_point(51))

robot = Robot(RUNMODE_SIMULATE) if IS_SIMULATED else Robot(RUNMODE_RUN_ROBOT)

# robot.run_program("Reset_Simulation_R")

def mazzer_start_stop():
    ur_p_mazzer = get_point(3)

    ur_p_mazzer_dose_hopper_lid_edge = get_point(4)
    mazzer_p_mazzer_dose_hopper_lid_edge = get_point(22)

    ur_p_mazzer_bean_hopper_apex = get_point(5)
    mazzer_p_mazzer_bean_hopper_apex = get_point(23)

    ur_T_mazzer, r = find_transform(ur_p_mazzer, ur_p_mazzer_dose_hopper_lid_edge, mazzer_p_mazzer_dose_hopper_lid_edge, ur_p_mazzer_bean_hopper_apex, mazzer_p_mazzer_bean_hopper_apex)


    FUDGE_FACTOR_1 = -12
    mazzer_p_mazzer_on_button = get_point(26)
    mazzer_T_mazzer_on_button =  transform([0, 0, 0], [FUDGE_FACTOR_1, 0, FUDGE_FACTOR_1, 1]) @ transform([-180, 40, 0], mazzer_p_mazzer_on_button)
    ur_T_tcp_mazzer_on_button = ur_T_mazzer @ mazzer_T_mazzer_on_button @ np.linalg.inv(tcp_T_mazzer_tool)
    
    mazzer_T_mazzer_on_button_hover = transform(np.zeros(3), [15, 0, 0, 1]) @ mazzer_T_mazzer_on_button
    ur_T_tcp_mazzer_on_button_hover = ur_T_mazzer @ mazzer_T_mazzer_on_button_hover @ np.linalg.inv(tcp_T_mazzer_tool)

    mazzer_p_mazzer_off_button = get_point(25)
    mazzer_T_mazzer_off_button = transform([0, 0, 0], [FUDGE_FACTOR_1, 10, FUDGE_FACTOR_1, 1]) @ transform([-180, 55, 0], mazzer_p_mazzer_off_button)
    ur_T_tcp_mazzer_off_button = ur_T_mazzer @ mazzer_T_mazzer_off_button @ np.linalg.inv(tcp_T_mazzer_tool)
    
    mazzer_T_mazzer_off_button_hover = transform(np.zeros(3), [15, 0, 0, 1]) @ mazzer_T_mazzer_off_button
    ur_T_tcp_mazzer_off_button_hover = ur_T_mazzer @ mazzer_T_mazzer_off_button_hover @ np.linalg.inv(tcp_T_mazzer_tool)

    # robot.tls.mazzer_tool_attach_r_ati()

    sleep(SLEEP_TIME)

    # J_buttons = [-56.030500, -117.089200, -100.871400, -148.954200, 226.778500, 2.644000]
    J_buttons_inter = [-56.030500, -77.089200, -100.871400, -148.954200, 226.778500, 2.644000]
    J_buttons = [-50.976358, -118.397060, -93.308330, -169.621931, 238.026248, -175.252800]

    robot.MoveJ(J_buttons_inter)

    robot.MoveJ(J_buttons)
    
    robot.MoveL(ur_T_tcp_mazzer_on_button_hover)

    # robot.MoveL(ur_T_mazzer @ transform([-180, 0, 0], [0, 0, 0, 1]))
    robot.MoveL(ur_T_tcp_mazzer_on_button)
    
    robot.MoveL(ur_T_tcp_mazzer_on_button_hover)

    robot.MoveJ(J_buttons)
    robot.MoveL(ur_T_tcp_mazzer_off_button_hover)

    robot.MoveL(ur_T_tcp_mazzer_off_button)
    
    robot.MoveL(ur_T_tcp_mazzer_off_button_hover)
    
    sleep(SLEEP_TIME)

    robot.MoveJ(J_buttons)

    robot.MoveJ(J_buttons_inter)

    robot.MoveTo("Home_R")

def rancillo_start_stop():
    
    ur_p_rancillo = get_point(10)
    ur_p_rancillo_extra = get_point(11)
    rancillo_p_extra = get_point(36)

    T_ur_rancillo, x = find_transform(ur_p_rancillo, ur_p_rancillo_extra, rancillo_p_extra)

    rancillo_p_switch = get_point(37)
    rancillo_p_switch_on = rancillo_p_switch + np.array([0, 0, 10, 0])

    rancillo_T_switch_on = transform([0, -90, 0], rancillo_p_switch_on)
    ur_T_switch = T_ur_rancillo @ rancillo_T_switch_on

    ur_T_tcp_rancillo_on = ur_T_switch @ np.linalg.inv(tcp_T_mazzer_tool)

    ur_T_tcp_reversed_rancillo_on = T_ur_rancillo @ transform([0, 0, 0], [10, 0, 0, 1]) @ rancillo_T_switch_on @ np.linalg.inv(tcp_T_mazzer_tool)
    
    # RUN CODE

    robot.tls.mazzer_tool_attach_r_ati()
    
    J_rancillo = [-115.000000, -65.000000, -90.000000, -90.000000, 90.000000, 0.000000]

    robot.MoveJ(J_rancillo)
    sleep(SLEEP_TIME)
    

    J_rancillo_button = [-125.000000, -95.000000, -125.000000, 30.000000, 90.000000, 0.000000]

    sleep(SLEEP_TIME)

    # robot.MoveJ(J_rancillo_button)
    # sleep(SLEEP_TIME)

    robot.MoveL(ur_T_tcp_reversed_rancillo_on)
    sleep(SLEEP_TIME)

    # linear move to above button 1
    robot.MoveL(ur_T_tcp_rancillo_on)
    sleep(SLEEP_TIME)

    robot.MoveL(ur_T_tcp_reversed_rancillo_on)
    sleep(SLEEP_TIME)

    robot.MoveJ(J_rancillo)
    sleep(SLEEP_TIME)
    
    robot.MoveTo("Home_R")
    sleep(SLEEP_TIME)
    # Wait two seconds.
    
def cup_dispensor():
    
    ur_p_cup_disp = get_point(1)
    ur_p_cup_disp_1345 = get_point(2)
    cup_disp_p_cup_disp_1345 = get_point(17)
    
    cup_disp_p_disp_open = get_point(18)
    cup_disp_p_disp_shut = get_point(19)
    
    ur_T_cup_disp = transform([0, -90, 0], ur_p_cup_disp)
    
    OPEN_FUDGE_FACTOR = -5
    r_cup_disp = [0, 0, -180]
    cup_disp_T_disp_open = transform(np.zeros(3), [0, 0, OPEN_FUDGE_FACTOR, 1]) @ transform(r_cup_disp, cup_disp_p_disp_open)
    cup_disp_T_disp_shut =  transform(r_cup_disp, cup_disp_p_disp_shut)
    cup_disp_T_disp_shut_hover = transform(np.zeros(3), [15, 0, 0, 1]) @ cup_disp_T_disp_shut
    
    
    # J_rancillo = [-115.000000, -65.000000, -90.000000, -90.000000, 90.000000, 0.000000]
    
    # J_rancillo = [-131.880000, -75.520000, -136.280000, -28.530000, 71.410000, 90.360000]
    
    robot.MoveTo("Home_R")
    
    robot.tls.mazzer_tool_attach_r_ati()
    sleep(SLEEP_TIME)
    
    
    J_cup_disp_inter = [10.000000, -110.000000, 133.000000, -19.990000, 99.000000, -89.990000]
    
    robot.MoveJ(J_cup_disp_inter)
    
    sleep(SLEEP_TIME)
    
    J_cup_disp = [10.000000, -100.000000, 120.000000, -19.990000, 99.000000, -89.990000]
    robot.MoveJ(J_cup_disp)
    
    sleep(SLEEP_TIME)
    
    
    ur_T_tcp_cup_disp_open = ur_T_cup_disp @ cup_disp_T_disp_open @ inv(tcp_T_mazzer_tool)
    ur_T_tcp_cup_disp_shut = ur_T_cup_disp @ cup_disp_T_disp_shut @ inv(tcp_T_mazzer_tool)
    
    ur_T_tcp_cup_disp_shut_hover = ur_T_cup_disp @ cup_disp_T_disp_shut_hover @ inv(tcp_T_mazzer_tool)
    
    robot.MoveL(ur_T_tcp_cup_disp_shut_hover)
    
    sleep(SLEEP_TIME)
    
    
    robot.MoveL(ur_T_tcp_cup_disp_shut)
    
    sleep(SLEEP_TIME)
    
    robot.MoveL(ur_T_tcp_cup_disp_open)
    
    sleep(SLEEP_TIME)
    
    robot.MoveL(ur_T_tcp_cup_disp_shut)
    
    sleep(SLEEP_TIME)
    
    robot.MoveL(ur_T_tcp_cup_disp_shut_hover)
    
    sleep(SLEEP_TIME)
    
    robot.MoveJ(J_cup_disp)
    
    sleep(SLEEP_TIME)
    robot.MoveJ(J_cup_disp_inter)
    
    robot.tls.mazzer_tool_detach_r_ati()
    
    robot.MoveTo("Home_R")
    
def mazzer_scale_flip():
    ur_T_ms = np.array([[   0.492,    0.871,    0.,     440.9  ],
                        [  -0.871,    0.492,   0.,    -274.4  ],
                        [   0.,       0.,       1.,      41.7  ],
                        [   0.,       0.,       0.,       1.   ]])

    ms_p_ms_flip_right = get_point(31)
    ms_T_ms_flip_right = transform([0, 180, 180], ms_p_ms_flip_right)
    ms_T_ms_flip_right_flipped = transform(np.zeros(3), [-30, 0, 0, 1]) @ ms_T_ms_flip_right
    
    
    ur_T_tcp_ms_flip_right = ur_T_ms @ ms_T_ms_flip_right @ inv(tcp_T_mazzer_tool)
    ur_T_tcp_ms_flip_right_flipped = ur_T_ms @ ms_T_ms_flip_right_flipped @ inv(tcp_T_mazzer_tool)

    print(ur_T_tcp_ms_flip_right)
    
    # robot.tls.mazzer_tool_attach_r_ati()
    
    robot.MoveTo("Home_R")
     
    # J_ms = [-20.065233, -103.685675, -118.395698, -47.910312, 89.859727, 0.258660]
    J_ms = [-27.232556, -101.954064, -111.137469, -56.908467, 90.000000, -56.693269]
    # J_ms = [-39.283736, -106.467728, -120.710936, -30.859044, 117.978019, -65.353533]
    
    J_ms_after = [-25.283644, -98.462890, -115.432930, -56.104181, 90.000000, -54.744357]
    
    robot.MoveJ(J_ms)
    
    sleep(SLEEP_TIME)
    
    robot.MoveL(ur_T_tcp_ms_flip_right)

    sleep(SLEEP_TIME)

    robot.MoveL(ur_T_tcp_ms_flip_right_flipped)

    sleep(SLEEP_TIME)

    robot.MoveJ(J_ms_after)

    sleep(SLEEP_TIME)

    robot.MoveTo("Home_R")

# rancillo_start_stop()
mazzer_start_stop()
# cup_dispensor()
# mazzer_scale_flip()

# # Open the cup tool.
# tls.cup_tool_open_ur5()

# # Wait two seconds.
# sleep(2)

# # Close the cup tool.
# tls.cup_tool_shut_ur5()

# # Wait two seconds.
# sleep(2)

# # Return the cup tool to the tool stand and detach it from the robot.
# tls.cup_tool_detach_r_ati()

# # Wait two seconds.
# sleep(2)

# # Move back to the home position.
# UR5.MoveJ(RDK.Item("Home_R", ITEM_TYPE_TARGET), True)

