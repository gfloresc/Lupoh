#!/usr/bin/env python3
import rospy

RobLegFS = rospy.get_param('RobLegFS', '0.078')
RobLegFF = rospy.get_param('RobLegFF', '0.177')
RobLegFT = rospy.get_param('RobLegFT', '0.175')

RobLegBS = rospy.get_param('RobLegBS', '0.078')
RobLegBF = rospy.get_param('RobLegBF', '0.177')
RobLegBT = rospy.get_param('RobLegBT', '0.175')

p1 = 'len_lff'
c1 = str(RobLegFF)
p2 = 'len_lft'
c2 = str(RobLegFT)
p3 = 'len_lbf'
c3 = str(RobLegBF)
p4 = 'len_lbt'
c4 = str(RobLegBT)

urdf_or = open("/home/hugomoreno/Escritorio/Lupoh_ROS_minima3/catkin_ws/src/lupoh_comp_conf2/urdf/LupohCompConf2_(Base).urdf", "r").read()
urdf_ch = urdf_or.replace(p1, c1)
urdf_ch = urdf_ch.replace(p2, c2)
urdf_ch = urdf_ch.replace(p3, c3)
urdf_ch = urdf_ch.replace(p4, c4)

with open("/home/hugomoreno/Escritorio/Lupoh_ROS_minima3/catkin_ws/src/lupoh_comp_conf2/urdf/LupohCompConf2_(mod).urdf", "w") as archivo:
    archivo.write(urdf_ch)
    archivo.close()