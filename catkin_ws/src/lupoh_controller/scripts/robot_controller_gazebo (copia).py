#!/usr/bin/env python3

import rospy
from sensor_msgs.msg import Joy, Imu
from geometry_msgs.msg import Pose2D
from std_msgs.msg import Float64
import numpy as np


from RobotController import RobotController
from InverseKinematics import robot_IK
import time

# === Tic/Toc para medicion de tiempo =======================================

def tic():
    global start_time
    start_time = time.time()

def toc():
    if 'start_time' in globals():
        elapsed = time.time() - start_time
        print(f"Elapsed time: {elapsed:.6f} seconds")
    else:
        print("Toc called before tic")

# Estado persistente para reproduccion de secuencia de pasos 
trajectory_state = {
    'active': False,
    'step_idx': 0,
    'steps': []}

def apply_predefined_trajectory(last_angles, target_angles):
    global trajectory_state
    last_angles = np.array(last_angles)
    target_angles = np.array(target_angles)

    if trajectory_state['active']:
        if trajectory_state['step_idx'] < len(trajectory_state['steps']):
            step = trajectory_state['steps'][trajectory_state['step_idx']]
            trajectory_state['step_idx'] += 1
            return last_angles + step
        else:
            trajectory_state['active'] = False
            lupoh_robot.command.ch_conf_event = False
            return target_angles

    diff = target_angles - last_angles
    if np.any(np.abs(diff) > 1.0):
        trajectory_state['steps'] = generate_soft_trajectory(last_angles, target_angles)
        trajectory_state['step_idx'] = 0
        trajectory_state['active'] = True
        return last_angles + trajectory_state['steps'][0]
    else:
        # Movimiento pequeno, usar clip directo
        step = np.clip(diff, -0.1, 0.1)
        return last_angles + step

def generate_soft_trajectory(last_angles, target_angles, max_step=0.01):
    last_angles = np.array(last_angles)
    target_angles = np.array(target_angles)
    steps = []

    # === Fase 1: De last_angles a 0 ===
    diff1 = -last_angles
    max_displacement1 = np.max(np.abs(diff1))
    if max_displacement1 > 0:
        N1 = int(np.ceil(max_displacement1 / max_step))
        step_to_zero = diff1 / N1  # cada articulacion llega a 0 en N1 pasos
        for _ in range(N1):
            steps.append(step_to_zero.copy())

    # === Fase 2: De 0 a target_angles ===
    diff2 = target_angles
    max_displacement2 = np.max(np.abs(diff2))
    if max_displacement2 > 0:
        N2 = int(np.ceil(max_displacement2 / max_step))
        step_to_target = diff2 / N2  # cada articulacion llega a target en N2 pasos
        for _ in range(N2):
            steps.append(step_to_target.copy())

    return steps
# === Inicializacion de nodo ROS ===========================================

rospy.init_node("Robot_Controller")

# === Parametros del robot =================================================

RobBodLen = rospy.get_param('RobBodLen', 0.350)
RobBodWid = rospy.get_param('RobBodWid', 0.190)

RobLegFS = rospy.get_param('RobLegFS', 0.078)
RobLegFF = rospy.get_param('RobLegFF', 0.177)
RobLegFT = rospy.get_param('RobLegFT', 0.175)

RobLegBS = rospy.get_param('RobLegBS', 0.078)
RobLegBF = rospy.get_param('RobLegBF', 0.177)
RobLegBT = rospy.get_param('RobLegBT', 0.175)

default_height = rospy.get_param('default_height', 0.27)
dfx = rospy.get_param('dfx', 0.015)
dbx = rospy.get_param('dbx', 0.015)

USE_IMU = rospy.get_param('USE_IMU', True)
USE_REAL_IMU = rospy.get_param('USE_REAL_IMU', False)

stance_time = rospy.get_param('stance_time', 0.8)
swing_time = rospy.get_param('swing_time', 0.2)
time_step = rospy.get_param('time_step', 0.02)
trot_time_par = [stance_time, swing_time, time_step]

# === Configuracion de las patas (<< <> >> ><) =============================

conflegs="<<"

# === Configuracion de estructuras del robot ===============================

body = [RobBodLen, RobBodWid]
legsF = [0.0, RobLegFS, RobLegFF, RobLegFT]
legsB = [0.0, RobLegBS, RobLegBF, RobLegBT]
defpos = [default_height, dfx, dbx]

# === Inicializacion de clases del robot ===================================

lupoh_robot = RobotController.Robot(body, legsF, defpos, trot_time_par, USE_IMU,conflegs)
inverseKinematics = robot_IK.InverseKinematics(body, legsF, legsB, conflegs)

# === Publicadores de articulaciones =======================================

legs = ["FR", "FL", "BR", "BL"]
joints = ["H", "F", "T"]  # Hombro, Femur, Tibia
command_topics = [f"/lupoh_controller/{leg}_{joint}/command" for leg in legs for joint in joints]
publishers = [rospy.Publisher(topic, Float64, queue_size=1) for topic in command_topics]

# === Subscriptores ========================================================

rospy.Subscriber("lupoh_joy/joy_ramped", Joy, lupoh_robot.joystick_command)

if USE_IMU:
    rospy.Subscriber("lupoh_imu/base_link_orientation", Imu, lupoh_robot.imu_orientation)

if USE_REAL_IMU:
    rospy.Subscriber("angulo_lupoh_real", Pose2D, lupoh_robot.real_imu_orientation)

# === Bucle principal ======================================================

RATE = 180
rate = rospy.Rate(RATE)
measure_time = False

while not rospy.is_shutdown():
    try:
        
        leg_positions = lupoh_robot.run()
        lupoh_robot.change_controller()

        # Obtener estado del cuerpo
        dx, dy, dz = lupoh_robot.state.body_local_position
        roll, pitch, yaw = lupoh_robot.state.body_local_orientation
        conflegs = lupoh_robot.command.conflegs

        # Calcular cinematica inversa
        #tic()
        joint_angles = inverseKinematics.inverse_kinematics(leg_positions, dx, dy, dz, roll, pitch, yaw, conflegs)

        last_joint_angles = lupoh_robot.state.last_joint_angles
        joint_angles = apply_predefined_trajectory(last_joint_angles, joint_angles)
        #if trajectory_state['active'] == False:
        #    lupoh_robot.command.ch_conf_event = False

        lupoh_robot.state.last_joint_angles = joint_angles

        # === evitar movimientos bruscos  ===================================
        #last_joint_angles = lupoh_robot.state.last_joint_angles
        #diff = joint_angles - last_joint_angles
        #step = np.clip(diff, -0.1, 0.1)
        #joint_angles = last_joint_angles + step
        #lupoh_robot.state.last_joint_angles = joint_angles
        # ===================================================================
        #toc()
         
        # Publicar angulos articulares
        for i, angle in enumerate(joint_angles):
            publishers[i].publish(angle)

        # Mostrar tiempo de ejecucion 
        if measure_time:
            toc()
            measure_time = False
        else:
            tic()
            measure_time = True

    except Exception as e:
        rospy.logwarn(f"Excepcion en bucle principal: {e}")

    rate.sleep()
