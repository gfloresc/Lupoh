cmake_minimum_required(VERSION 3.0.2)

project(lupoh_comp_conf2)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  urdf
  controller_manager
  joint_state_controller
  robot_state_publisher
)

catkin_package()

catkin_install_python(PROGRAMS
   scripts/replace.py
   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
 )


find_package(roslaunch)

foreach(dir config launch meshes urdf)
	install(DIRECTORY ${dir}/
		DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/${dir})
endforeach(dir)




