cmake_minimum_required(VERSION 3.0.2)
project(segment_planner)

set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra -Wpedantic -Werror)
add_definitions(-DCGAL_DISABLE_GMP=1)
find_package(catkin_simple REQUIRED)
find_package(cgal)
catkin_simple(ALL_DEPS_REQUIRED)
catkin_package()

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

#############
# Libraries #
#############

cs_add_library(${PROJECT_NAME}
    src/segment_planner.cpp
    src/roadmap.cpp
    src/polygon_tree.cpp
    src/path_progressor.cpp
        )

target_link_libraries(${PROJECT_NAME})


##########
# Tests #
##########

##########
# Export #
##########

cs_install()
cs_export()
