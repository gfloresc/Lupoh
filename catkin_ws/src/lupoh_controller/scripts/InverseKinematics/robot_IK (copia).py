#!/usr/bin/env python3

import numpy as np
from math import sqrt, atan2, sin, cos, pi
from RoboticsUtilities.Transformations import homog_transform_inverse,homog_transform

class InverseKinematics(object):
    def __init__(self, bodyDimensions, legDimensionsF, legDimensionsB):

        # Body dimensions
        self.bodyLength = bodyDimensions[0]
        self.bodyWidth = bodyDimensions[1]

        # Leg dimensions
        self.Fl1 = legDimensionsF[0]
        self.Fl2 = legDimensionsF[1]
        self.Fl3 = legDimensionsF[2]
        self.Fl4 = legDimensionsF[3]

        self.Bl1 = legDimensionsB[0]
        self.Bl2 = legDimensionsB[1]
        self.Bl3 = legDimensionsB[2]
        self.Bl4 = legDimensionsB[3]

    def get_local_positions(self,leg_positions,dx,dy,dz,roll,pitch,yaw):
        """
        Compute the positions of the end points in the shoulder frames.
        """

        leg_positions = (np.block([[leg_positions],[np.array([1,1,1,1])]])).T

        # Transformation matrix, base_link_world => base_link
        T_blwbl = homog_transform(dx,dy,dz,roll,pitch,yaw)

        # Transformation matrix, base_link_world => FR1
        T_blwFR1 = np.dot(T_blwbl, homog_transform(+0.5*self.bodyLength,
                          -0.5*self.bodyWidth,0,pi/2,-pi/2,0))

        # Transformation matrix, base_link_world => FL1
        T_blwFL1 = np.dot(T_blwbl, homog_transform(+0.5*self.bodyLength,
                          +0.5*self.bodyWidth,0,pi/2,-pi/2,0))

        # Transformation matrix, base_link_world => RR1
        T_blwRR1 = np.dot(T_blwbl, homog_transform(-0.5*self.bodyLength,
                          -0.5*self.bodyWidth,0,pi/2,-pi/2,0))

        # Transformation matrix, base_link_world => RL1
        T_blwRL1 = np.dot(T_blwbl, homog_transform(-0.5*self.bodyLength,
                          +0.5*self.bodyWidth,0,pi/2,-pi/2,0))

        # Local coordinates
        pos_FR = np.dot(homog_transform_inverse(T_blwFR1),leg_positions[0])
        pos_FL = np.dot(homog_transform_inverse(T_blwFL1),leg_positions[1])
        pos_RR = np.dot(homog_transform_inverse(T_blwRR1),leg_positions[2])
        pos_RL = np.dot(homog_transform_inverse(T_blwRL1),leg_positions[3])

        return(np.array([pos_FR[:3],pos_FL[:3],pos_RR[:3],pos_RL[:3]]))

    def inverse_kinematics(self,leg_positions,dx,dy,dz,roll,pitch,yaw):
        """
        Compute the inverse kinematics for all the legs.
        """
        positions = self.get_local_positions(leg_positions,dx,dy,dz,
                                                            roll,pitch,yaw)
        angles = []

        for i in range(2):

            x = positions[i][0]
            y = positions[i][1]
            z = positions[i][2]

            F = sqrt(x**2 + y**2 - self.Fl2**2)
            G = F - self.Fl1
            H = sqrt(G**2 + z**2)

            theta1 = atan2(y,x) + atan2(F,self.Fl2 * (-1)**i)
 
            D = (H**2 - self.Fl3**2 - self.Fl4**2)/(2*self.Fl3*self.Fl4)

            theta4 = -atan2((sqrt(1-D**2)),D)

            theta3 = atan2(z,G) - atan2(self.Fl4*sin(theta4),
                                          self.Fl3 + self.Fl4*cos(theta4))

            angles.append(theta1)
            angles.append(theta3)
            angles.append(theta4)


        for i in range(2,4):

            x = positions[i][0]
            y = positions[i][1]
            z = positions[i][2]

            F = sqrt(x**2 + y**2 - self.Bl2**2)
            G = F - self.Bl1
            H = sqrt(G**2 + z**2)

            theta1 = atan2(y,x) + atan2(F,self.Bl2 * (-1)**i)
 
            D = (H**2 - self.Bl3**2 - self.Bl4**2)/(2*self.Bl3*self.Bl4)

            theta4 = -atan2((sqrt(1-D**2)),D)

            theta3 = atan2(z,G) - atan2(self.Bl4*sin(theta4),
                                          self.Bl3 + self.Bl4*cos(theta4))

            angles.append(theta1)
            angles.append(theta3)
            angles.append(theta4)
       
        # Return joint angles in radians - FR, FL, RR, RL
        return angles

    def inverse_kinematics_2(self, leg_positions, dx, dy, dz, roll, pitch, yaw):
        """
        Calcula los angulos articulares de cada pierna dados los extremos deseados. Devuelve una lista de angulos en el orden:
        [FR_H, FR_F, FR_T, FL_H, FL_F, FL_T, RR_H, RR_F, RR_T, RL_H, RL_F, RL_T]
        """

        positions = self.get_local_positions(leg_positions, dx, dy, dz, roll, pitch, yaw)
        joint_angles = []
        configuration=">>"#configuraciones (<<) (>>) (<>) (><)

        # ------------------ Piernas frontales (FR, FL) (>>) ------------------
        if configuration=="<<":
            for i in range(2):  # 0: FR, 1: FL
                x, y, z = positions[i]

                F = sqrt(x**2 + y**2 - self.Fl2**2)
                G = F - self.Fl1
                H = sqrt(G**2 + z**2)

                theta1 = atan2(y, x) + atan2(F, self.Fl2 * (-1)**i)

                D = (H**2 - self.Fl3**2 - self.Fl4**2) / (2 * self.Fl3 * self.Fl4)
                theta4 = -atan2(sqrt(1 - D**2), D)
                theta3 = atan2(z, G) - atan2(self.Fl4 * sin(theta4),
                                            self.Fl3 + self.Fl4 * cos(theta4))

                joint_angles += [theta1, theta3, theta4]

            # ------------------ Piernas traseras (RR, RL) (>>) ------------------
            for i in range(2, 4):  # 2: RR, 3: RL
                x, y, z = positions[i]

                F = sqrt(x**2 + y**2 - self.Bl2**2)
                G = F - self.Bl1
                H = sqrt(G**2 + z**2)

                theta1 = atan2(y, x) + atan2(F, self.Bl2 * (-1)**i)

                D = (H**2 - self.Bl3**2 - self.Bl4**2) / (2 * self.Bl3 * self.Bl4)
                theta4 = -atan2(sqrt(1 - D**2), D)
                theta3 = atan2(z, G) - atan2(self.Bl4 * sin(theta4),
                                            self.Bl3 + self.Bl4 * cos(theta4))

                joint_angles += [theta1, theta3, theta4]
        if configuration==">>":
            for i in range(2):  # 0: FR, 1: FL
                x, y, z = positions[i]

                F = sqrt(x**2 + y**2 - self.Fl2**2)
                G = F - self.Fl1
                H = sqrt(G**2 + z**2)

                theta1 = atan2(y, x) + atan2(F, self.Fl2 * (-1)**i)

                D = (H**2 - self.Fl3**2 - self.Fl4**2) / (2 * self.Fl3 * self.Fl4)
                theta4 = atan2(sqrt(1 - D**2), D)
                theta3 = atan2(z, G) - atan2(self.Fl4 * sin(theta4),
                                            self.Fl3 + self.Fl4 * cos(theta4))

                joint_angles += [theta1, theta3, theta4]

            # ------------------ Piernas traseras (RR, RL) (>>) ------------------
            for i in range(2, 4):  # 2: RR, 3: RL
                x, y, z = positions[i]

                F = sqrt(x**2 + y**2 - self.Bl2**2)
                G = F - self.Bl1
                H = sqrt(G**2 + z**2)

                theta1 = atan2(y, x) + atan2(F, self.Bl2 * (-1)**i)

                D = (H**2 - self.Bl3**2 - self.Bl4**2) / (2 * self.Bl3 * self.Bl4)
                theta4 = atan2(sqrt(1 - D**2), D)
                theta3 = atan2(z, G) - atan2(self.Bl4 * sin(theta4),
                                            self.Bl3 + self.Bl4 * cos(theta4))

                joint_angles += [theta1, theta3, theta4]
        if configuration=="<>":
            for i in range(2):  # 0: FR, 1: FL
                x, y, z = positions[i]

                F = sqrt(x**2 + y**2 - self.Fl2**2)
                G = F - self.Fl1
                H = sqrt(G**2 + z**2)

                theta1 = atan2(y, x) + atan2(F, self.Fl2 * (-1)**i)

                D = (H**2 - self.Fl3**2 - self.Fl4**2) / (2 * self.Fl3 * self.Fl4)
                theta4 = atan2(sqrt(1 - D**2), D)
                theta3 = atan2(z, G) - atan2(self.Fl4 * sin(theta4),
                                            self.Fl3 + self.Fl4 * cos(theta4))

                joint_angles += [theta1, theta3, theta4]

            # ------------------ Piernas traseras (RR, RL) (>>) ------------------
            for i in range(2, 4):  # 2: RR, 3: RL
                x, y, z = positions[i]

                F = sqrt(x**2 + y**2 - self.Bl2**2)
                G = F - self.Bl1
                H = sqrt(G**2 + z**2)

                theta1 = atan2(y, x) + atan2(F, self.Bl2 * (-1)**i)

                D = (H**2 - self.Bl3**2 - self.Bl4**2) / (2 * self.Bl3 * self.Bl4)
                theta4 = -atan2(sqrt(1 - D**2), D)
                theta3 = atan2(z, G) - atan2(self.Bl4 * sin(theta4),
                                            self.Bl3 + self.Bl4 * cos(theta4))

                joint_angles += [theta1, theta3, theta4]
        if configuration=="><":
            for i in range(2):  # 0: FR, 1: FL
                x, y, z = positions[i]

                F = sqrt(x**2 + y**2 - self.Fl2**2)
                G = F - self.Fl1
                H = sqrt(G**2 + z**2)

                theta1 = atan2(y, x) + atan2(F, self.Fl2 * (-1)**i)

                D = (H**2 - self.Fl3**2 - self.Fl4**2) / (2 * self.Fl3 * self.Fl4)
                theta4 = -atan2(sqrt(1 - D**2), D)
                theta3 = atan2(z, G) - atan2(self.Fl4 * sin(theta4),
                                            self.Fl3 + self.Fl4 * cos(theta4))

                joint_angles += [theta1, theta3, theta4]

            # ------------------ Piernas traseras (RR, RL) (>>) ------------------
            for i in range(2, 4):  # 2: RR, 3: RL
                x, y, z = positions[i]

                F = sqrt(x**2 + y**2 - self.Bl2**2)
                G = F - self.Bl1
                H = sqrt(G**2 + z**2)

                theta1 = atan2(y, x) + atan2(F, self.Bl2 * (-1)**i)

                D = (H**2 - self.Bl3**2 - self.Bl4**2) / (2 * self.Bl3 * self.Bl4)
                theta4 = atan2(sqrt(1 - D**2), D)
                theta3 = atan2(z, G) - atan2(self.Bl4 * sin(theta4),
                                            self.Bl3 + self.Bl4 * cos(theta4))

                joint_angles += [theta1, theta3, theta4]


        return joint_angles
