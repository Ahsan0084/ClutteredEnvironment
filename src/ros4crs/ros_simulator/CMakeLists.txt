cmake_minimum_required(VERSION 3.0.2)
project(ros_simulator)

set(CMAKE_CXX_STANDARD 17)
find_package(catkin_simple REQUIRED)
find_package(casadi)
catkin_simple()
catkin_package()

#############
# Libraries #
#############
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

if (${kinematic_model_FOUND})
  add_definitions(-Dkinematic_model_FOUND)
  list(APPEND CPP_SRC_FILES src/ros_kinematic_simulator.cpp)
else()
  message("Kinematic Model not found. Building without kinematic model support")
endif()

cs_add_library(${PROJECT_NAME} src/component_registry.cpp ${CPP_SRC_FILES})

target_link_libraries(${PROJECT_NAME})

###########
# Tests #
##########


###############
# Executables #
###############
cs_add_executable(simulation_node
  app/simulation_node.cpp
        )
target_link_libraries(simulation_node ${PROJECT_NAME} casadi stdc++fs)

##########
# Export #
##########

cs_install()
cs_export()
