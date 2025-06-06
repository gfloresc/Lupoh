#!/usr/bin/env python3


import numpy as np
from enum import Enum

class BehaviorState(Enum):
    REST = 0
    TROT = 1
    TROT_GLOBAL = 2
    CH_CONF = 3

class State(object):
    def __init__(self,default_height):
        self.velocity = np.array([0., 0.])
        self.yaw_rate = 0.
        self.robot_height = -default_height

        self.foot_locations = np.zeros((3,4))

        self.body_local_position = np.array([0., 0., 0.])
        self.body_local_orientation = np.array([0., 0., 0.])
        
        self.imu_roll = 0.
        self.imu_pitch = 0.

        self.real_imu_roll = 0.
        self.real_imu_pitch = 0.
        
        self.ticks = 0
        self.behavior_state = BehaviorState.REST
        self.last_joint_angles = np.array([0,0,0,0,0,0,0,0,0,0,0,0])

class Command(object):
    def __init__(self,default_height):
        self.velocity = np.array([0., 0.])
        self.yaw_rate = 0.
        self.robot_height = -default_height

        self.trot_event = False
        self.rest_event = False
        self.conflegs = "<<"
        self.ch_conf_event = False
