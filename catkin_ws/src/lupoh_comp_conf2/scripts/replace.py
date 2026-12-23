#!/usr/bin/env python3
"""Write the leg segment lengths from the parameter server into the robot model.

Reads urdf/LupohCompConf2_(Base).urdf, replaces the length placeholders, and
writes urdf/LupohCompConf2_(mod).urdf, which is the file loaded by Lupoh.launch.
"""
import os

import rospkg
import rospy

# placeholder in the base URDF: (ROS parameter, default length [m])
LENGTHS = {
    'len_lff': ('RobLegFF', 0.177),  # front femur
    'len_lft': ('RobLegFT', 0.175),  # front tibia
    'len_lbf': ('RobLegBF', 0.177),  # back femur
    'len_lbt': ('RobLegBT', 0.175),  # back tibia
}


def main():
    urdf_dir = os.path.join(rospkg.RosPack().get_path('lupoh_comp_conf2'), 'urdf')
    with open(os.path.join(urdf_dir, 'LupohCompConf2_(Base).urdf')) as f:
        urdf = f.read()
    for placeholder, (param, default) in LENGTHS.items():
        urdf = urdf.replace(placeholder, str(rospy.get_param(param, default)))
    with open(os.path.join(urdf_dir, 'LupohCompConf2_(mod).urdf'), 'w') as f:
        f.write(urdf)


if __name__ == '__main__':
    main()
