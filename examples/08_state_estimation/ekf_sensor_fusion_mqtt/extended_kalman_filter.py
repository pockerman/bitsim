"""

Extended kalman filter (EKF) localization sample

author: Atsushi Sakai (@Atsushi_twi)

This file is edited from
https://github.com/AtsushiSakai/PythonRobotics/blob/master/Localization/extended_kalman_filter/extended_kalman_filter.py
"""

import time
import json
import paho.mqtt.client as mqtt
from collections import namedtuple

import math
import matplotlib.pyplot as plt
import numpy as np

from plot import plot_covariance_ellipse

BROKER = "localhost"
PORT = 1883
# The topics of the bitsim MQTT convention (doc/mqtt.md) for the robot "odysseus": its GPS
# receiver, the motion its wheels measure, and the estimate the C++ program sends back
GPS_TOPIC = "odysseus/gps/data"
INPUT_TOPIC = "odysseus/drive/data"
STATE_TOPIC = "odysseus/ekf/data"

# Where x = y = 0 is, the same as in ekf_sensor_fusion_mqtt.cpp: latitude and longitude
# [degrees], altitude [m]
ORIGIN = (51.477928, -0.001545, 46.0)

# The WGS84 ellipsoid
WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3


def to_geodetic(east: float, north: float) -> tuple:
    """
    The latitude and longitude [degrees] of a point east and north of ORIGIN [m], with the radii
    of curvature of the ellipsoid at ORIGIN: within a few hundred metres of it, as close as
    bitsim's LocalTangentPlane, which the C++ program turns them back with
    """
    lat0 = math.radians(ORIGIN[0])
    w = math.sqrt(1.0 - WGS84_E2 * math.sin(lat0) ** 2)
    meridian = WGS84_A * (1.0 - WGS84_E2) / w ** 3  # north-south
    normal = WGS84_A / w  # east-west
    return (ORIGIN[0] + math.degrees(north / meridian),
            ORIGIN[1] + math.degrees(east / (normal * math.cos(lat0))))
SHOW_ANIMATION = False

INPUT_NOISE = np.diag([1.0, np.deg2rad(30.0)]) ** 2
GPS_NOISE = np.diag([0.5, 0.5]) ** 2
DT = 0.1  # time tick [s]
SIM_TIME = 50.0  # simulation time [s]

# EKF matrices

# Jacobian matrix
F = np.array([[1.0, 0, 0, 0],
              [0, 1.0, 0, 0],
              [0, 0, 1.0, 0],
              [0, 0, 0, 0]])

H = np.array([
    [1, 0, 0, 0],
    [0, 1, 0, 0]
])

# Covariance for EKF simulation
Q = np.diag([
    0.1,  # variance of location on x-axis
    0.1,  # variance of location on y-axis
    np.deg2rad(1.0),  # variance of yaw angle
    1.0  # variance of velocity
]) ** 2  # predict state covariance
R = np.diag([1.0, 1.0]) ** 2  # Observation x,y position covariance

#  Simulation parameter
INPUT_NOISE = np.diag([1.0, np.deg2rad(30.0)]) ** 2
GPS_NOISE = np.diag([0.5, 0.5]) ** 2

DT = 0.1  # time tick [s]
SIM_TIME = 50.0  # simulation time [s]




def get_u() -> list[float]:
    v = 1.0  # [m/s]
    yawrate = 0.1  # [rad/s]
    u = np.array([[v], [yawrate]])
    return u


def motion_model(x: list[float], u: list[float]) -> list[float]:
    B = np.array([[DT * math.cos(x[2, 0]), 0],
                  [DT * math.sin(x[2, 0]), 0],
                  [0.0, DT],
                  [1.0, 0.0]])

    x = F @ x + B @ u
    return x


def jacob_f(x: list[float], u: list[float]) -> list[float]:
    """
    Jacobian of Motion Model

    motion model
    x_{t+1} = x_t+v*dt*cos(yaw)
    y_{t+1} = y_t+v*dt*sin(yaw)
    yaw_{t+1} = yaw_t+omega*dt
    v_{t+1} = v{t}
    so
    dx/dyaw = -v*dt*sin(yaw)
    dx/dv = dt*cos(yaw)
    dy/dyaw = v*dt*cos(yaw)
    dy/dv = dt*sin(yaw)
    """
    yaw = x[2, 0]
    v = u[0, 0]
    jF = np.array([
        [1.0, 0.0, -DT * v * math.sin(yaw), DT * math.cos(yaw)],
        [0.0, 1.0, DT * v * math.cos(yaw), DT * math.sin(yaw)],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0]])

    return jF


def observation_model(x: list[float]) -> list[float]:
    z = H @ x
    return z


ObservationOutput = namedtuple(typename='ObservationOutput',
                               field_names=['x_true', 'gps_sensor', 'xd', 'ud'])


def observation(xTrue: list[float], xd: list[float],
                u: list[float]) -> ObservationOutput:
    # update the true state according to
    # the model and the given output
    xTrue = motion_model(xTrue, u)

    # add noise to gps x-y
    gps_sensor = observation_model(xTrue) + GPS_NOISE @ np.random.randn(2, 1)

    # add noise to input
    ud = u + INPUT_NOISE @ np.random.randn(2, 1)

    # make a state prediction
    xd = motion_model(xd, ud)

    return ObservationOutput(x_true=xTrue, gps_sensor=gps_sensor,
                             xd=xd, ud=ud)


def jacob_h():
    # Jacobian of Observation Model
    jH = np.array([
        [1, 0, 0, 0],
        [0, 1, 0, 0]
    ])

    return jH


EKFEstimationOutput = namedtuple(typename='EKFEstimationOutput',
                                 field_names=['x_est', 'p_est'])


def ekf_estimation(xEst, PEst, z, u) -> EKFEstimationOutput:
    #  Predict the state and update the
    # process covariance matrix
    xPred = motion_model(xEst, u)
    jF = jacob_f(xEst, u)
    PPred = jF @ PEst @ jF.T + Q

    #  Update
    jH = jacob_h()
    zPred = observation_model(xPred)
    y = z - zPred
    S = jH @ PPred @ jH.T + R
    K = PPred @ jH.T @ np.linalg.inv(S)
    xEst = xPred + K @ y
    PEst = (np.eye(len(xEst)) - K @ jH) @ PPred
    return EKFEstimationOutput(x_est=xEst, p_est=PEst)


def main():
    print(__file__ + " start!!")

    # The state we receive from C++ driver
    last_state = None
    def on_message(client, userdata, msg) -> None:
        nonlocal last_state
        try:
            values = json.loads(msg.payload.decode())
            last_state = values
        except Exception as e:
            print("Decode error:", e)

    # we will be sending sensor data here:
    # paho-mqtt 2 asks which callback API to use; 1.x has no such choice. on_message is the same
    api = getattr(mqtt, "CallbackAPIVersion", None)
    client = mqtt.Client(api.VERSION2) if api else mqtt.Client()
    client.connect(BROKER, PORT, 60)
    client.subscribe(STATE_TOPIC)
    client.on_message = on_message
    client.loop_start() # enable message reception

    sim_time = 0.0
    seq = 0

    # State Vector [x y yaw v]'
    xEst = np.zeros((4, 1))
    xTrue = np.zeros((4, 1))
    PEst = np.eye(4)

    xDR = np.zeros((4, 1))  # Dead reckoning

    # history
    hxEst = xEst
    hxTrue = xTrue
    hxDR = xTrue
    hz = np.zeros((2, 1))

    while SIM_TIME >= sim_time:
        sim_time += DT
        u = get_u()

        observation_result = observation(xTrue, xDR, u)

        xTrue = observation_result.x_true
        z = observation_result.gps_sensor
        xDR = observation_result.xd
        ud = observation_result.ud

        # publish the GPS fix and the measured motion of the step, with the same seq
        lat, lon = to_geodetic(float(z[0, 0]), float(z[1, 0]))
        fix = {"seq": seq, "t": round(sim_time, 3), "fix": 1, "lat": lat, "lon": lon,
               "alt": ORIGIN[2]}
        client.publish(topic=GPS_TOPIC, payload=json.dumps(fix))
        motion = {"seq": seq, "t": round(sim_time, 3), "v": float(ud[0, 0]), "w": float(ud[1, 0])}
        client.publish(topic=INPUT_TOPIC, payload=json.dumps(motion))
        seq += 1

        # compute the estimation here
        # so that we can compare with the estimation
        # from the sensor fusion module
        ekf_estimation_result = ekf_estimation(xEst, PEst, z, ud)
        xEst = ekf_estimation_result.x_est
        PEst = ekf_estimation_result.p_est

        if last_state is not None:
            print(f"X   (est/received): {xEst[0][0]}/{last_state['x']}")
            print(f"Y   (est/received): {xEst[1][0]}/{last_state['y']}")
            print(f"YAW (est/received): {xEst[2][0]}/{last_state['yaw']}")
            print(f"V   (est/received): {xEst[3][0]}/{last_state['v']}")
        else:
            print(f"X   (est/received): {xEst[0][0]}/<no data yet>")
            print(f"Y   (est/received): {xEst[1][0]}/<no data yet>")
            print(f"YAW (est/received): {xEst[2][0]}/<no data yet>")
            print(f"V   (est/received): {xEst[3][0]}/<no data yet>")

        # store data history
        hxEst = np.hstack((hxEst, xEst))
        hxDR = np.hstack((hxDR, xDR))
        hxTrue = np.hstack((hxTrue, xTrue))
        hz = np.hstack((hz, z))

        if SHOW_ANIMATION:
            plt.cla()
            # for stopping simulation with the esc key.
            plt.gcf().canvas.mpl_connect('key_release_event',
                                         lambda event: [exit(0) if event.key == 'escape' else None])
            plt.plot(hz[0, :], hz[1, :], ".g")
            plt.plot(hxTrue[0, :].flatten(),
                     hxTrue[1, :].flatten(), "-b")
            plt.plot(hxDR[0, :].flatten(),
                     hxDR[1, :].flatten(), "-k")
            plt.plot(hxEst[0, :].flatten(),
                     hxEst[1, :].flatten(), "-r")
            plot_covariance_ellipse(xEst[0, 0], xEst[1, 0], PEst)
            plt.axis("equal")
            plt.grid(True)
            plt.pause(0.001)

        time.sleep(DT)  # in real time
    client.loop_stop()

if __name__ == '__main__':
    main()
