cmake_minimum_required(VERSION 3.0.2)
project(crs_launch)


set(CMAKE_CXX_STANDARD 17)
find_package(catkin_simple REQUIRED)
catkin_simple(ALL_DEPS_REQUIRED)
catkin_package()

#############
# Libraries #
#############

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

###########
# Tests #
##########


###############
# Executables #
###############


##########
# Export #
##########

cs_install()
