from pathlib import Path
import argparse
import os
import json
import rosbag
from genpy.message import Message

# List of topics to copy from the bag. Add more if you wish
topics = [
    "/controller_visualization",
    "/car_visualization",
    "/car_1/planner_node/visualization/shortest_path",
    "/car_1/planner_node/visualization/inflated_obstacles",
    "/car_1/planner_node/visualization/target_clone",
    "/car_1/planner_node/visualization/roadmap",
    "/car_1/estimation_node/visualizer/state_estimate_visualization",
]


def msg_to_dict(msg):
    msg_dict = {}
    if isinstance(msg, Message):
        for _, field in msg._spec.fields():
            if field in ["stamp", "lifetime"]:
                continue

            msg_dict[field] = msg_to_dict(getattr(msg, field))
        return msg_dict
    elif isinstance(msg, list):
        return [msg_to_dict(elem) for elem in msg]
    else:
        # base case
        return msg


def bag_to_json(bag_name):

    bag_path = Path("bags") / f"{bag_name}.bag"
    bag = rosbag.Bag(bag_path)

    all_msgs_json = {}

    for topic, msg, t in bag.read_messages(topics=topics):
        if topic not in all_msgs_json:
            all_msgs_json[topic] = []

        js = msg_to_dict(msg)
        js["time"] = t.to_nsec()

        all_msgs_json[topic].append(js)

    output_folder = Path("output")
    os.makedirs(output_folder, exist_ok=True)

    with open(output_folder / f"{bag_name}.json", "w") as f:
        json.dump(all_msgs_json, f)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="rosbag to read")

    parser.add_argument("bag_name", type=str, help="name of rosbag in bags folder")

    args = parser.parse_args()
    bag_to_json(args.bag_name)
