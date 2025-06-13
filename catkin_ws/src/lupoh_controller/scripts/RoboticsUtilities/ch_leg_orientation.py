#!/usr/bin/env python3
import numpy as np

# Estado persistente para reproduccion de secuencia de pasos
trajectory_state = {
    'active': False,
    'step_idx': 0,
    'steps': []
}

def generate_soft_trajectory(last_angles, target_angles, max_step=0.01):

    last_angles = np.array(last_angles)
    target_angles = np.array(target_angles)
    steps = []

    # Fase 1: De last_angles a 0
    diff1 = -last_angles
    max_displacement1 = np.max(np.abs(diff1))
    if max_displacement1 > 0:
        N1 = int(np.ceil(max_displacement1 / max_step))
        step_to_zero = diff1 / N1
        for _ in range(N1):
            steps.append(step_to_zero.copy())

    # Fase 2: De 0 a target_angles
    diff2 = target_angles
    max_displacement2 = np.max(np.abs(diff2))
    if max_displacement2 > 0:
        N2 = int(np.ceil(max_displacement2 / max_step))
        step_to_target = diff2 / N2
        for _ in range(N2):
            steps.append(step_to_target.copy())

    return steps

def apply_soft_trajectory(last_angles, target_angles, lupoh_robot):
    #from . import ch_leg_orientation  # Prevent circular import if needed
    global trajectory_state
    max_step=0.1
    last_angles = np.array(last_angles)
    target_angles = np.array(target_angles)

    #if np.all(np.abs(last_angles - target_angles) <= max_step) and not(trajectory_state['active']):
        #print('entroi')
    #    return target_angles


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
    if np.any(np.abs(diff) > 1.0) and (lupoh_robot.command.ch_conf_event == True):
        trajectory_state['steps'] = generate_soft_trajectory(last_angles, target_angles)
        trajectory_state['step_idx'] = 0
        trajectory_state['active'] = True
        return last_angles + trajectory_state['steps'][0]
    else:
        step = np.clip(diff, -0.1, 0.1)
        return last_angles + step