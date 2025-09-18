import subprocess
import time
import os
import re
import rospy


def start_ros_core():
    """Starts the ROS core."""
    process = subprocess.Popen(["roscore"])
    time.sleep(3)  # Wait for ROS core to initialize
    return process


def start_ros_nodes(log_file_path, timeout, obstacles_config=None):
    """Launches the ROS nodes, redirecting stderr to a log file."""

    args = ["roslaunch", "crs_launch", "daniel_sim.launch"]

    if obstacles_config is not None:
        args += [f"obstacles_config:={obstacles_config.absolute()}"]

    process = subprocess.Popen(args, stdout=subprocess.PIPE)
    time.sleep(timeout)  # Wait for ROS nodes to initialize

    process.terminate()

    with open(log_file_path, "w") as log_file:
        log_file.write(process.stdout.read().decode("utf-8"))


def set_ros_parameters(initial_state, initial_target, seed):
    """Sets the ROS parameters for initial_state and initial_target."""
    rospy.set_param("/car_1/ros_simulator/initial_state", initial_state)
    rospy.set_param("/car_1/planner_node/initial_target", initial_target)
    rospy.set_param("/obstacle_publisher_node/generate_obstacle_params/seed", seed)
