cmake_minimum_required(VERSION 3.0.2)
project(turtlebot3_ball_tracking_exercise)
set(CMAKE_CXX_STANDARD 11)

set(CMAKE_BUILD_TYPE Debug)

## Find catkin macros and libraries
## if COMPONENTS list like find_package(catkin REQUIRED COMPONENTS xyz)
## is used, also find other catkin packages
find_package(catkin REQUIRED COMPONENTS
  roscpp
  rostest
  tf2_ros
  tf2_geometry_msgs
  actionlib
  actionlib_msgs
  std_msgs
  geometry_msgs
  sensor_msgs
  turtlebot3_exercise_msgs
  image_transport
  image_geometry
  rviz_visual_tools
  cv_bridge
  dynamic_reconfigure
)

find_package(OpenCV REQUIRED)

################################################
## Declare ROS dynamic reconfigure parameters ##
################################################

## To declare and build dynamic reconfigure parameters within this
## package, follow these steps:
## * In the file package.xml:
##   * add a build_depend and a run_depend tag for "dynamic_reconfigure"
## * In this file (CMakeLists.txt):
##   * add "dynamic_reconfigure" to
##     find_package(catkin REQUIRED COMPONENTS ...)
##   * uncomment the "generate_dynamic_reconfigure_options" section below
##     and list every .cfg file to be processed

## Generate dynamic reconfigure parameters in the 'cfg' folder
generate_dynamic_reconfigure_options(
  config/BallTracking.cfg
)

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if you package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS roscpp tf2_ros tf2_geometry_msgs actionlib actionlib_msgs std_msgs geometry_msgs sensor_msgs
   turtlebot3_exercise_msgs image_transport image_geometry rviz_visual_tools cv_bridge dynamic_reconfigure
  DEPENDS OpenCV
)
###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

## Specify additional locations of header files
set(HEADERS
  include/${PROJECT_NAME}/ball.h
  include/${PROJECT_NAME}/ball_model.h
  include/${PROJECT_NAME}/ball_model_vis_node.h
  include/${PROJECT_NAME}/ball_tracking_node.h
  include/${PROJECT_NAME}/detector.h
  include/${PROJECT_NAME}/helper.h
  include/${PROJECT_NAME}/kalman_filter.h
)

set(SOURCES
  src/detector.cpp
  src/helper.cpp
  src/kalman_filter.cpp
)

## Declare a cpp library
add_library(${PROJECT_NAME} ${SOURCES} ${HEADERS})
add_dependencies(${PROJECT_NAME} ${catkin_EXPORTED_TARGETS})
target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES} ${OpenCV_LIBS})

## Declare a cpp executable
add_executable(ball_model_vis_node src/ball_model_vis_node.cpp)
target_link_libraries(ball_model_vis_node ${PROJECT_NAME})

add_executable(ball_tracking_node src/ball_tracking_node.cpp)
add_dependencies(ball_tracking_node ${PROJECT_NAME}_gencfg)
target_link_libraries(ball_tracking_node ${PROJECT_NAME})

#############
## Install ##
#############

# all install targets should use catkin DESTINATION variables
# See http://ros.org/doc/api/catkin/html/adv_user_guide/variables.html

## Mark executable scripts (Python etc.) for installation
## in contrast to setup.py, you can choose the destination
# install(PROGRAMS
#   scripts/my_python_script
#   DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

## Mark executables and/or libraries for installation
install(TARGETS ${PROJECT_NAME} ball_model_vis_node ball_tracking_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## Mark other files for installation (e.g. launch and bag files, etc.)
install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  FILES_MATCHING PATTERN "*.launch"
  PATTERN "*~" EXCLUDE
)

install(DIRECTORY config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  PATTERN "*~" EXCLUDE
)

#############
## Testing ##
#############

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  add_rostest_gtest(ball_tracking_test test/launch/ball_tracking.test test/src/ball_tracking_test.cpp)
  target_link_libraries(ball_tracking_test ${PROJECT_NAME})
  add_rostest(test/launch/ground_truth_comparison.test)
endif()

## Add gtest based cpp test target and link libraries
# catkin_add_gtest(${PROJECT_NAME}-test test/test_turtlebot3_arm_controller_exercise.cpp)
# if(TARGET ${PROJECT_NAME}-test)
#   target_link_libraries(${PROJECT_NAME}-test ${PROJECT_NAME})
# endif()

## Add folders to be run by python nosetests
# catkin_add_nosetests(test)
