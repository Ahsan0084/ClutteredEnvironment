cmake_minimum_required(VERSION 3.0.2)
project(ros_controllers)

set(CMAKE_CXX_STANDARD 17)
find_package(catkin_simple REQUIRED)
find_package(casadi)

catkin_simple()

## Optional dependency handling

if(${kinematic_model_FOUND})
   add_definitions(-Dkinematic_model_FOUND)
else()
  message("Kinematic Model not found. Building without Kinematic model support")
endif()

if(${mpc_controller_FOUND})
add_definitions(-Dmpc_controller_FOUND)
else()
message("MPC Controller not found. Building without MPC Controller support")
endif()


#############
# Libraries #
#############

cs_add_library(${PROJECT_NAME}
        src/component_registry.cpp
        src/trajectory/dynamic_trajectory_updater.cpp
)

###########
# Tests #
##########


###############
# Executables #
###############
cs_add_executable(controller_node
  app/controller_node.cpp
)
target_link_libraries(controller_node ${PROJECT_NAME} casadi)

##########
# Export #
##########

cs_install()
cs_export()
