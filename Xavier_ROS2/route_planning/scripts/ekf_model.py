#!/usr/bin/env python3
"""
ekf_model.py – EKF model for route planning
Exact copy from ROS1: bulldog01/catkin_ws/src/dev/route_planning/scripts/ekf_model.py
"""
import numpy as np
import utm

def run_ekf_on_sequence(imu_data, odom_data, gps_data, dt=0.1, init_lat=None, init_lon=None):
    Q = np.diag([1.0, np.deg2rad(1.0)])**2
    R = np.diag([1000,1000,0.1])**2
    # Initial state as offsets from initial UTM
    if init_lat is None or init_lon is None:
        raise ValueError('init_lat and init_lon must be provided')
    init_utm = utm.from_latlon(init_lat, init_lon)
    init_easting = init_utm[0]
    init_northing = init_utm[1]
    xEst = np.zeros((4, 1))  # x, y, yaw, v (all offsets)
    xEst[2,0] = imu_data[0]['yaw']
    PEst = np.eye(4)
    results = []
    for i in range(len(imu_data)):
        v = odom_data[i]['v']
        a = imu_data[i]['acc']
        w = imu_data[i]['w']
        # Observation: use GPS if available, else None
        if gps_data[i] is not None:
            x, y, *_ = utm.from_latlon(gps_data[i]['lat'], gps_data[i]['lon'])
            z = np.array([[x - init_easting],[y - init_northing],[v]])
        else:
            z = np.array([[xEst[0,0]], [xEst[1,0]], [v]])
        u = np.array([[a],[w]])
        # EKF prediction step
        yaw = xEst[2,0]
        F = np.array([
            [1.0, 0.0, 0.0, np.cos(yaw) * dt],
            [0.0, 1.0, 0.0, np.sin(yaw) * dt],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ])
        B = np.array([
            [0.0, 0.0],
            [0.0, 0.0],
            [0.0, dt],
            [dt, 0.0]
        ])
        xPred = np.dot(F, xEst) + np.dot(B, u)
        jF = np.array([
            [1.0, 0.0, -dt * np.sin(yaw) * xEst[3,0], dt * np.cos(yaw)],
            [0.0, 1.0, dt * np.cos(yaw) * xEst[3,0], dt * np.sin(yaw)],
            [0.0, 0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0, 1.0]
        ])
        jB = np.array([
            [0, 0],
            [0, 0],
            [0, dt],
            [dt, 0]
        ])
        PPred = np.dot(jF, np.dot(PEst, jF.T)) + np.dot(jB, np.dot(Q, jB.T))
        # EKF update step
        H = np.array([
            [1, 0, 0, 0],
            [0, 1, 0, 0],
            [0, 0, 0, 1]
        ])
        zPred = np.dot(H, xPred)
        y_res = z - zPred
        S = np.dot(H, np.dot(PPred, H.T)) + R
        K = np.dot(PPred, np.dot(H.T, np.linalg.inv(S)))
        xEst = xPred + np.dot(K, y_res)
        PEst = np.dot((np.eye(len(xEst)) - np.dot(K, H)), PPred)
        results.append((xEst[0,0], xEst[1,0], xEst[2,0], xEst[3,0]))
    return results, init_easting, init_northing 
