"""
Communication constants definitions.
电机常量表定义

This file contains the definitions of the constants used in communicating with the Robstride motors.
"""


import numpy as np


MODEL_MIT_POSITION_TABLE = {
    "rs-00": 4 * np.pi,
    "rs-01": 4 * np.pi,
    "rs-02": 4 * np.pi,
    "rs-03": 4 * np.pi,
    "rs-04": 4 * np.pi,
    "rs-05": 4 * np.pi,
    "rs-06": 4 * np.pi,
}
"""Position scaling range for MIT frame, in rad"""


# CAN 2.0 Type 1 and Type 2 wire scales, RobStride manuals §4.1.
MODEL_MIT_VELOCITY_TABLE = {
    "rs-00": 33,
    "rs-01": 44,
    "rs-02": 44,
    "rs-03": 20,
    "rs-04": 15,
    "rs-05": 50,
    "rs-06": 50,
}
"""Velocity scaling range for MIT frame, in rad/s"""


MODEL_MIT_TORQUE_TABLE = {
    "rs-00": 14,
    "rs-01": 17,
    "rs-02": 17,
    "rs-03": 60,
    "rs-04": 120,
    "rs-05": 5.5,
    "rs-06": 36,
}
"""Torque scaling range for MIT frame, in Nm"""


MODEL_MIT_KP_TABLE = {
    "rs-00": 500.0,
    "rs-01": 500.0,
    "rs-02": 500.0,
    "rs-03": 5000.0,
    "rs-04": 5000.0,
    "rs-05": 500.0,
    "rs-06": 5000.0,
}
"""KP scaling range for MIT frame, in Nm/rad"""


MODEL_MIT_KD_TABLE = {
    "rs-00": 5.0,
    "rs-01": 5.0,
    "rs-02": 5.0,
    "rs-03": 100.0,
    "rs-04": 100.0,
    "rs-05": 5.0,
    "rs-06": 100.0,
}
"""KD scaling range for MIT frame, in Nm/rad/s"""
