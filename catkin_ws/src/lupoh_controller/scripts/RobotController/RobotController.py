#!/usr/bin/evn python3

import numpy as np
import tf
import time

from . StateCommand import State, Command, BehaviorState
from . RestController import RestController
from . TrotGaitController import TrotGaitController
from . GlobalTrotGaitController import GlobalTrotGaitController
#from . GlobalPoseYawController import GlobalPoseYawController


class Robot(object):
    def __init__(self, body, legs, defpos, trot_time_par, imu, conflegs):
        self.body = body
        self.legs = legs
        
        self.delta_x = self.body[0] * 0.5
        self.delta_y = self.body[1] * 0.5 + self.legs[1]
        self.x_shift_front  = defpos[1]
        self.x_shift_back   = defpos[2]
        self.default_height = defpos[0] #altura incial
        self.conflegs = conflegs
        #self.x_shift_front = 0.015#0.02
        #self.x_shift_back = -0.015#-0.1
        #self.default_height = 0.27 #altura incial

        self.trotGaitController = TrotGaitController(self.default_stance,
            stance_time = trot_time_par[0], swing_time = trot_time_par[1], time_step = trot_time_par[2],
            use_imu = imu)

        self.GlobaltrotGaitController = GlobalTrotGaitController(self.default_stance,
            stance_time = trot_time_par[0], swing_time = trot_time_par[1], time_step = trot_time_par[2],
            use_imu = imu)


        self.restController = RestController(self.default_stance)

        self.currentController = self.restController
        self.state = State(self.default_height)
        self.state.foot_locations = self.default_stance
        self.command = Command(self.default_height)

    def change_controller(self):
        
        if self.command.trot_event:
            if self.state.behavior_state == BehaviorState.REST:
                self.state.behavior_state = BehaviorState.TROT
                self.currentController = self.trotGaitController
                self.currentController.pid_controller.reset()
                self.state.ticks = 0
            self.command.trot_event = False
            
        elif self.command.ch_conf_event:
            #self.command.ch_conf_event = False
            self.command.conflegs = self.conflegs

        elif self.command.rest_event:
            self.state.behavior_state = BehaviorState.REST
            self.currentController = self.restController
            self.currentController.pid_controller.reset()
            self.command.rest_event = False

        elif self.command.global_trot_event:
            if self.state.behavior_state == BehaviorState.REST:
                self.state.behavior_state = BehaviorState.TROT_GLOBAL
                self.currentController = self.GlobaltrotGaitController
                self.currentController.pid_controller.reset()
                self.currentController.pid_controller_xy_yaw.reset()
                self.state.ticks = 0
                #////////////////////////////////////////////////////////
                self.command.yaw = self.state.body_global_orientation_yaw
                #////////////////////////////////////////////////////////
            self.command.global_trot_event = False
            
            
        #print(self.currentController)

    def joystick_command(self,msg):
        if msg.buttons[0]: # rest
            self.command.trot_event = False
            self.command.rest_event = True
            
        elif msg.buttons[1]: # trot marcha con respecto al frame local
            self.command.trot_event = True
            self.command.rest_event = False

        elif msg.buttons[2]: # trot marcha con respecto al frame global
            self.command.global_trot_event = True
            self.command.rest_event = False

       
        elif msg.buttons[3]: # cambiar configuracion piernas
            if self.command.ch_conf_event == False:
                if self.conflegs == "<<":
                    self.conflegs = "<>"
                elif  self.conflegs == "<>":
                    self.conflegs = ">>"
                elif  self.conflegs == ">>":
                    self.conflegs = "><"
                elif  self.conflegs == "><":
                    self.conflegs = "<<"
                #time.sleep (0.05)
                self.command.ch_conf_event = True

      
        self.currentController.updateStateCommand(msg, self.state, self.command)

    def imu_orientation(self,msg):
        q = msg.orientation
        rpy_angles = tf.transformations.euler_from_quaternion([q.x,q.y,q.z,q.w])
        self.state.imu_roll = rpy_angles[0]
        self.state.imu_pitch = rpy_angles[1]

    def real_imu_orientation(self,msg):
        roll = msg.x
        pitch= msg.y
        self.state.real_imu_roll  = roll
        self.state.real_imu_pitch = pitch

    def lupoh_global_pose(self,msg):
        global_position=msg.pose.pose.position
        global_orientation=msg.pose.pose.orientation
        self.state.body_global_position_x = global_position.x
        self.state.body_global_position_y = global_position.y
        self.state.body_global_position_z = global_position.z
        self.state.body_global_orientation_yaw = global_orientation.z
        #print("lupo_pose", global_position.x, global_position.y, global_orientation.z)


    def run(self):
        return self.currentController.run(self.state, self.command)

    @property
    def default_stance(self):
        # FR, FL, RR, RL
        return np.array([[self.delta_x + self.x_shift_front,self.delta_x + self.x_shift_front,-self.delta_x + self.x_shift_back,-self.delta_x + self.x_shift_back],
                         [-self.delta_y                    ,self.delta_y                     ,-self.delta_y                    , self.delta_y                    ],
                         [0                                ,0                                ,0                                ,0                                ]])
