cmake_minimum_required(VERSION 3.0.2)
project(mpc_controller)

set(CMAKE_CXX_STANDARD 17)
add_definitions(-DCGAL_DISABLE_GMP=1)
add_compile_options(-Wall -Wextra -Wpedantic -Werror)
find_package(catkin_simple REQUIRED)
find_package(casadi)
find_package(cgal)

catkin_simple()

if(${acados_kinematic_tracking_mpc_solver_FOUND})
   add_definitions(-Dacados_kinematic_tracking_mpc_solver_FOUND)
else()
   message("Acados Kinematic tracking MPC Solver not found. Building without AcadosTrackingMPC support")
endif()

if(${acados_kinematic_nonconvex_mpc_solver_FOUND})
   add_definitions(-Dacados_kinematic_nonconvex_mpc_solver_FOUND)
else()
   message("Acados Kinematic nonconvex MPC Solver not found. Building without AcadosTrackingNonconvexMPC support")
endif()

#############
# Libraries #
#############

cs_add_library(${PROJECT_NAME}
  src/kinematic_controller/tracking_mpc_kinematic_controller.cpp
  src/kinematic_controller/tracking_mpc_kinematic_nonconvex_controller.cpp)

##########
# Tests #
##########

##########
# Export #
##########

cs_install()
cs_export()
