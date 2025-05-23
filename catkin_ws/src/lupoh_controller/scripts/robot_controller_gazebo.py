#!/usr/bin/env python3


import rospy
from sensor_msgs.msg import Joy,Imu
from geometry_msgs.msg import Pose2D
from RobotController import RobotController
from InverseKinematics import robot_IK
from std_msgs.msg import Float64


def tic():
    #Homemade version of matlab tic and toc functions
    import time
    global startTime_for_tictoc
    startTime_for_tictoc = time.time()
def toc():
    import time
    if 'startTime_for_tictoc' in globals():
        print ("Elapsed time is " + str(time.time() - startTime_for_tictoc) + "seconds.")
    else:
        print ("Toc: start time not set")

#/////////////////////////////////////////////////////////////////
#parametros
RobBodLen = rospy.get_param('RobBodLen', '0.350')
RobBodWid = rospy.get_param('RobBodWid', '0.190')
RobLegFS = rospy.get_param('RobLegFS', '0.078')
RobLegFF = rospy.get_param('RobLegFF', '0.177')
RobLegFT = rospy.get_param('RobLegFT', '0.175')

RobLegBS = rospy.get_param('RobLegBS', '0.078')
RobLegBF = rospy.get_param('RobLegBF', '0.177')
RobLegBT = rospy.get_param('RobLegBT', '0.175')

default_height = rospy.get_param('default_height', '0.27')
dfx= rospy.get_param('dfx', '0.015')
dbx= rospy.get_param('dbx', '0.015')

USE_IMU = rospy.get_param('USE_IMU', 'True')
USE_REAL_IMU = rospy.get_param('USE_REAL_IMU', 'False')#default False

stance_time= rospy.get_param('stance_time', '0.8')
swing_time= rospy.get_param('swing_time', '0.2')
time_step= rospy.get_param('time_step', '0.02')
trot_time_par = [stance_time, swing_time, time_step]
#//////////////////////////////////////////////////////////////////

#USE_IMU = True
#USE_REAL_IMU = False
#USE_IMU = False
#RATE = 120
RATE = 180

rospy.init_node("Robot_Controller")

# robot dimensions
body = [RobBodLen, RobBodWid]
legs = [0.0, RobLegFS, RobLegFF, RobLegFT] 
legsF = [0.0, RobLegFS, RobLegFF, RobLegFT] 
legsB = [0.0, RobLegBS, RobLegBF, RobLegBT] 
#Default position
#defpos = [default_height,deplacement_x_front,deplacement_x_back] in meters
defpos = [default_height,dfx,dbx]
#body = [0.350, 0.190]
#legs = [0.0, 0.078, 0.177, 0.175] 

lupoh_robot = RobotController.Robot(body, legsF, defpos, trot_time_par, USE_IMU)
inverseKinematics = robot_IK.InverseKinematics(body, legsF, legsB)

command_topics = ["/lupoh_controller/FR_H/command",
                  "/lupoh_controller/FR_F/command",
                  "/lupoh_controller/FR_T/command",
                  "/lupoh_controller/FL_H/command",
                  "/lupoh_controller/FL_F/command",
                  "/lupoh_controller/FL_T/command",
                  "/lupoh_controller/BR_H/command",
                  "/lupoh_controller/BR_F/command",
                  "/lupoh_controller/BR_T/command",
                  "/lupoh_controller/BL_H/command",
                  "/lupoh_controller/BL_F/command",
                  "/lupoh_controller/BL_T/command"]

publishers = []
for i in range(len(command_topics)):
    publishers.append(rospy.Publisher(command_topics[i], Float64, queue_size = 0))

if USE_IMU:
    rospy.Subscriber("lupoh_imu/base_link_orientation",Imu,lupoh_robot.imu_orientation)
if USE_REAL_IMU:
    rospy.Subscriber("angulo_lupoh_real",Pose2D,lupoh_robot.real_imu_orientation)
rospy.Subscriber("lupoh_joy/joy_ramped",Joy,lupoh_robot.joystick_command)

rate = rospy.Rate(RATE)
cont=0

del body
del legs
del command_topics
del USE_IMU
del RATE

while not rospy.is_shutdown():
    leg_positions = lupoh_robot.run()
    #print("leg_positions",leg_positions)
    
    lupoh_robot.change_controller()

    dx = lupoh_robot.state.body_local_position[0]
    dy = lupoh_robot.state.body_local_position[1]
    dz = lupoh_robot.state.body_local_position[2]
    
    roll = lupoh_robot.state.body_local_orientation[0]
    pitch = lupoh_robot.state.body_local_orientation[1]
    yaw = lupoh_robot.state.body_local_orientation[2]

    try:
        #tic()

        joint_angles = inverseKinematics.inverse_kinematics(leg_positions,dx, dy, dz, roll, pitch, yaw)
        
        #toc()

        #print("joint angles",joint_angles)
	
        for i in range(len(joint_angles)):
            publishers[i].publish(joint_angles[i])

        #secuencia para contar tiempo de procesamiento
        # if cont == 1:
        #     toc()
        #     cont=0


        # if cont == 0:
        #     tic()
        #     cont=1

    except:
        pass

    rate.sleep()
