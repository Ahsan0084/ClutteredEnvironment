#!/usr/bin/env python3

import time
import pathlib
import rospy
import yaml
from typing import List, Set
import os

from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from crs_msgs.msg import car_state_cart
from tf.transformations import quaternion_from_euler
from shapely import Polygon

from generate_obstacles import RoadmapParams, generate_environment
from collision_detection import CollisionDetector


class ObstaclePublisher:

    # Publish the array of obstacles
    pub: rospy.Publisher
    # Subscribers, if we are detecting the obstacles
    subs: List[rospy.Subscriber]
    # Array of poses encoding obstacle location
    pose_array: PoseArray
    # Number of obstacle we expect:
    num_obstacles: int
    # Set of obstacles that we've received
    registered_obstacles: Set[int]
    # Used for collision detection
    collision_detector: CollisionDetector

    def __init__(self, num_obstacles):
        self.pub = rospy.Publisher(f"/mocap/all_obstacles", PoseArray, queue_size=10)
        self.subs = []
        self.pose_array = PoseArray()
        self.num_obstacles = num_obstacles
        self.registered_obstacles = set()
        self.collision_detector = None

    def loadObstacles(self, rhombuses_data):

        # TODO: Make work for other kinds of obstacles
        assert len(rhombuses_data) == self.num_obstacles

        obstacle_messages = []
        for rhombus_data in rhombuses_data:
            message = Pose()
            message.position.x = rhombus_data["xCenter"]
            message.position.y = rhombus_data["yCenter"]
            message.position.z = 0

            yaw = rhombus_data["theta_rad"]
            (x, y, z, w) = quaternion_from_euler(0, 0, yaw)
            message.orientation.x = x
            message.orientation.y = y
            message.orientation.z = z
            message.orientation.w = w

            obstacle_messages.append(message)

        self.pose_array.poses = obstacle_messages

    def createObstacleSubscribers(self):
        for i in range(1, self.num_obstacles + 1):
            callback = lambda msg, i=i: self.registerObstacleCallback(i, msg)
            sub = rospy.Subscriber(
                f"/qualisys/obstacle_{i}/pose", PoseStamped, callback, queue_size=10
            )
            self.subs.append(sub)

    def registerObstacleCallback(self, i: int, msg: PoseStamped):
        """Register the obstacle message that we receive for this topic"""
        if i in self.registered_obstacles:
            return
        self.registered_obstacles.add(i)

        self.pose_array.poses.append(msg.pose)
        rospy.loginfo(f"Registered obstacle {i}")

    def createCollisionDetector(self, gt_topic, shapely_rhombuses):
        car_length = rospy.get_param("/car_1/model/model_params/length")
        car_width = rospy.get_param("/car_1/model/model_params/width")
        self.collision_detector = CollisionDetector(
            shapely_rhombuses, car_length, car_width
        )

        callback = lambda msg: self.detectCollisionsCallback(msg)
        sub = rospy.Subscriber(gt_topic, car_state_cart, callback, queue_size=10)
        self.subs.append(sub)

    def detectCollisionsCallback(self, state: car_state_cart):
        if self.collision_detector.car_collides(state.x, state.y, state.yaw):
            # Should we exist? Or alert the other nodes?
            print("[NONCONVEX_COMPARISON ERROR]: Collision")

    def run(self):
        rate = rospy.Rate(10)
        while not rospy.is_shutdown():
            if len(self.pose_array.poses) == self.num_obstacles:
                self.pub.publish(self.pose_array)

            # publish every second. Not sure if we have more control in qualisys
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("obstacle_publisher")
    num_obstacles = rospy.get_param(
        "/car_1/controller_node/solver_params/num_obstacles"
    )

    obstacle_publisher = ObstaclePublisher(num_obstacles)

    rospy.loginfo("Obstacle publisher started")

    # Detect obstacles using mocap
    detect_obstacles = rospy.get_param("/obstacle_publisher_node/detect_obstacles")

    # Generate obstacles randomly
    generate_obstacles = rospy.get_param("/obstacle_publisher_node/generate_obstacles")

    # Read obstacles from yaml file
    load_obstacles = rospy.get_param("/obstacle_publisher_node/load_obstacles")

    assert detect_obstacles + generate_obstacles + load_obstacles == 1

    if detect_obstacles:
        rospy.loginfo("Detecting obstacles with mocap")
        print("Detecting obstacles with mocap")
        obstacle_publisher.createObstacleSubscribers()
    elif generate_obstacles:
        rospy.loginfo("Generating obstacles randomly")
        print("Generating obstacles randomly")
        generate_params = rospy.get_param(
            "/obstacle_publisher_node/generate_obstacle_params"
        )
        rhombuses_data, shapely_rhombuses = generate_environment(
            num_obstacles, generate_params
        )
        obstacle_publisher.loadObstacles(rhombuses_data)
    else:
        rospy.loginfo("Loading obstacle parameters")
        print("Loading obstacle parameters")
        rhombuses_data = rospy.get_param(
            "/obstacle_publisher_node/load_obstacle_params/rhombuses"
        )
        obstacle_publisher.loadObstacles(rhombuses_data)

    detect_collisions = rospy.get_param(
        "/obstacle_publisher_node/detect_collisions", default=False
    )
    if detect_collisions:
        assert (
            generate_obstacles
        ), "collision detection only implemented for random obstacles"
        gt_topic = rospy.get_param("/obstacle_publisher_node/gt_topic")
        rospy.loginfo("Detecting collisions with obstacles")
        obstacle_publisher.createCollisionDetector(gt_topic, shapely_rhombuses)

    obstacle_publisher.run()
