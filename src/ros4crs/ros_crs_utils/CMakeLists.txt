cmake_minimum_required(VERSION 3.0.2)
project(ros_crs_utils)

set(CMAKE_CXX_STANDARD 17)
find_package(catkin_simple REQUIRED)

catkin_simple()
catkin_package()


#############
# Libraries #
#############
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

list(APPEND CPP_SRC_FILES src/parameter_io.cpp src/trajectory_message_conversion.cpp src/obstacle/obstacle_updater.cpp src/obstacle_message_conversion.cpp)

if (${mpc_controller_FOUND})
  add_definitions(-Dmpc_controller_FOUND)
  list(APPEND CPP_SRC_FILES src/parameter_io_mpc.cpp)
else()
  message("MPC Controller not found. Building without mpc controller support")
endif()

if (${kinematic_model_FOUND})
  add_definitions(-Dkinematic_model_FOUND)
  list(APPEND CPP_SRC_FILES src/parameter_io_kinematic.cpp)
  list(APPEND CPP_SRC_FILES src/state_message_conversion_kinematic.cpp)
else()
  message("Kinematic Model not found. Building without kinematic model support")
endif()


if (${segment_planner_FOUND})
  add_definitions(-Dsegment_planner_FOUND)
  list(APPEND CPP_SRC_FILES src/parameter_io_segment_planner.cpp)
else()
  message("Segment Planner not found. Building without its support")
endif()

cs_add_library(${PROJECT_NAME} ${CPP_SRC_FILES})

target_link_libraries(${PROJECT_NAME})


##########
# Tests #
##########


###############
# Executables #
###############

##########
# Export #
##########

cs_install()
cs_export()
