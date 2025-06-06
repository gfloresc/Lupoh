#!/usr/bin/env python3
import numpy as np
from math import sqrt, atan2, sin, cos, pi
from RoboticsUtilities.Transformations import homog_transform, homog_transform_inverse


class InverseKinematics:
    def __init__(self, body_dims, leg_dims_front, leg_dims_back, conflegs):
        # Dimensiones del cuerpo
        self.body_length = body_dims[0]
        self.body_width = body_dims[1]
        self.conflegs = conflegs

        # Dimensiones de piernas frontales
        self.Fl1, self.Fl2, self.Fl3, self.Fl4 = leg_dims_front
        # Dimensiones de piernas traseras
        self.Bl1, self.Bl2, self.Bl3, self.Bl4 = leg_dims_back

    def get_local_positions(self, leg_positions, dx, dy, dz, roll, pitch, yaw):
        """
        Transforma las posiciones del extremo de cada pierna desde el marco global al marco local del hombro (punto de montaje de la pierna).
        """

        # Homogeneizar y transponer para multiplicacion
        leg_positions_h = np.vstack((leg_positions, [1, 1, 1, 1])).T
        # Transformacion global a base_link
        T_base = homog_transform(dx, dy, dz, roll, pitch, yaw)
        # Posiciones relativas de los hombros (FR, FL, RR, RL)
        shoulder_offsets = {
            "FR": [+0.5 * self.body_length, -0.5 * self.body_width],
            "FL": [+0.5 * self.body_length, +0.5 * self.body_width],
            "RR": [-0.5 * self.body_length, -0.5 * self.body_width],
            "RL": [-0.5 * self.body_length, +0.5 * self.body_width],
        }

        local_positions = []

        for i, key in enumerate(["FR", "FL", "RR", "RL"]):
            x_off, y_off = shoulder_offsets[key]
            T_shoulder = np.dot(T_base, homog_transform(x_off, y_off, 0, pi/2, -pi/2, 0))
            pos_local = np.dot(homog_transform_inverse(T_shoulder), leg_positions_h[i])
            local_positions.append(pos_local[:3])  # descartar componente homogenea

        return np.array(local_positions)


    def inverse_kinematics(self, leg_positions, dx, dy, dz, roll, pitch, yaw, conflegs="><"):
        """
        Configuraciones disponibles:
            ">>", "<<", "<>", "><"
        """

        positions = self.get_local_positions(leg_positions, dx, dy, dz, roll, pitch, yaw)
        joint_angles = []

        # Mapeo de configuración a signo de theta4
        config_sign_map = {
            ">>": +1,
            "<<": -1,
            "<>": {"front": +1, "back": -1},
            "><": {"front": -1, "back": +1}
        }

        if conflegs not in config_sign_map:
            raise ValueError(f"Configuracion invalida: '{conflegs}'")

        # Proceso para cada pierna
        for i in range(4):  # 0: FR, 1: FL, 2: RR, 3: RL
            x, y, z = positions[i]

            if i < 2:  # Piernas frontales
                l1, l2, l3, l4 = self.Fl1, self.Fl2, self.Fl3, self.Fl4
                group = "front"
            else:      # Piernas traseras
                l1, l2, l3, l4 = self.Bl1, self.Bl2, self.Bl3, self.Bl4
                group = "back"

            # Geometria
            F = sqrt(x**2 + y**2 - l2**2)
            G = F - l1
            H = sqrt(G**2 + z**2)

            theta1 = atan2(y, x) + atan2(F, l2 * (-1) ** i)
            D = (H**2 - l3**2 - l4**2) / (2 * l3 * l4)
            D = max(min(D, 1.0), -1.0)  # evitar errores por redondeo

            # Determinar signo del angulo theta4 segun configuracion
            sign = (
                config_sign_map[conflegs][group]
                if isinstance(config_sign_map[conflegs], dict)
                else config_sign_map[conflegs]
            )
            theta4 = sign * atan2(sqrt(1 - D**2), D)
            theta3 = atan2(z, G) - atan2(l4 * sin(theta4), l3 + l4 * cos(theta4))

            joint_angles += [theta1, theta3, theta4]

        #print (leg_positions)
        #print (joint_angles)

        return joint_angles