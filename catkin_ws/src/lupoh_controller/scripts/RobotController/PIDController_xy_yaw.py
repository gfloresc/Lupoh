#!/usr/bin/env python3

import rospy
import numpy as np
import math

class PID_controller_xy_yaw(object):
    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd

        # posicion x,y y yaw deceada
        self.desired_x_y_yaw = np.array([0.0,0.0,0.0])

        self.I_term = np.array([0.0,0.0,0.0])
        self.D_term = np.array([0.0,0.0,0.0])

        # TODO: Tune max_I
        self.max_I = 0.1 #0.2 reaccion
        self.last_error = np.array([0.0,0.0,0.0])
        self.goal_tolerance = 0.2  # metros
        self.yaw_tolerance = 5    
        #self.last_time = 0

    def angular_error(objetivo, real):
        error = (objetivo - real + np.pi) % (2 * np.pi) - np.pi
        return error

    def run(self, posx, posy, posyaw, dx=0, dy=0, dyaw=0):
        # determine error
        self.desired_x_y_yaw = np.array([dx,dy,dyaw])
        #error = self.desired_x_y_yaw - np.array([posx, posy, posyaw])
        #print('error x y yaw',error)
        #//////////////////////////////////////////////////////////////
        # Error en marco global
        posyaw = np.pi*posyaw
        dyaw = np.pi*dyaw
        egx = dx - posx
        egy = dy - posy
        distance = math.hypot(egx, egy)

        # Error en marco del cuerpo
        ex = math.cos(posyaw) * egx + math.sin(posyaw) * egy
        ey = -math.sin(posyaw) * egx + math.cos(posyaw) * egy

        # Control de yaw
        yaw_error = dyaw - posyaw
        yaw_error = math.atan2(math.sin(yaw_error), math.cos(yaw_error))
        #//////////////////////////////////////////////////////////////
        error = np.array([ex, ey, yaw_error])

        # Detenerse si estamos en el objetivo
        print("error",np.array([ex, ey, yaw_error]))
        #print("a",distance, abs(math.degrees(yaw_error)))
        if distance < self.goal_tolerance and abs(math.degrees(yaw_error)) < self.yaw_tolerance:
            error = np.array([0, 0, 0])
            return np.array([0, 0, 0])

        
        # determine time step
        t_now = rospy.Time.now()
        step = (t_now - self.last_time).to_sec()

        # I term update
        self.I_term = self.I_term + error * step

        # anti-windup
        for i in range(2):
            if(self.I_term[i] < -self.max_I):
                self.I_term[i] = -self.max_I
            elif(self.I_term[i] > self.max_I):
                self.I_term[i] = self.max_I

        # approximate first derivate
        self.D_term = (error - self.last_error) / step

        # update last values 
        self.last_time = t_now
        self.last_error = error

        # compute return values
        P_ret = self.kp * error
        I_ret = self.I_term * self.ki
        D_ret = self.D_term * self.kd
        

        return P_ret + I_ret + D_ret

    def reset(self):
        self.last_time = rospy.Time.now()
        self.I_term = np.array([0.0,0.0,0.0])
        self.D_term = np.array([0.0,0.0,0.0])
        self.last_error = np.array([0.0,0.0,0.0])

    #def desired_RP_angles(des_roll, des_pitch):
    #    # set desired roll and pitch angles
    #    self.desired_roll_pitch = np.array([des_roll, des_pitch])
