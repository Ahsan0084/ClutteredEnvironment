#! /usr/bin/python3
import rospy
import json
import time
import random
import os
import argparse
from pathlib import Path
import shutil
from ros_helper import set_ros_parameters, start_ros_core, start_ros_nodes


def main(args):
    inputs = []

    # Files
    curr_dir = Path(__file__).parent
    experiment_dir = curr_dir / "experiments" / args.experiment_name
    # obstacles_config = experiment_dir / "obstacles.yaml"

    log_dir = experiment_dir / "logs"
    config_dir = experiment_dir / "config"
    inputs_file = experiment_dir / "inputs.json"

    os.makedirs(log_dir, exist_ok=False)

    # Copy the configs
    experiment_config_dir = (
        curr_dir.absolute().parent.parent.parent / "experiments" / "cluttered"
    )
    shutil.copytree(experiment_config_dir, config_dir, symlinks=False)

    # Generate the start and endpoints
    random.seed(42)

    point_pairs = [
        {
            "start": [args.x_start, random.uniform(args.y_min, args.y_max)],
            "end": [args.x_end, random.uniform(args.y_min, args.y_max)],
        }
        for _ in range(args.num_trials)
    ]

    rospy.init_node("ros_script_node", anonymous=True)

    for i, combo in enumerate(point_pairs):
        start = combo["start"]
        end = combo["end"]

        print(f"Processing {start} and {end}...", end="")

        # Set parameters
        initial_state = start + [0, 0, 0, 0]  # Add 0s for orientation and velocity
        initial_target = end
        set_ros_parameters(initial_state, initial_target, i)

        # Launch ROS nodes and capture stdout in log file. Wait until completion
        log_file_path = log_dir / f"stdout_{i}.log"
        start_ros_nodes(log_file_path, 20)

        # Append results
        inputs.append(
            {
                "start": start,
                "end": end,
                "seed": i,
                "log_file": str(log_file_path),
            }
        )

        # Save inputs to JSON
        with open(inputs_file, "w") as f:
            json.dump({"args": vars(args), "inputs": inputs}, f, indent=4)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Experiment Parameters")

    # Define arguments
    parser.add_argument("experiment_name", type=str, help="Name of the experiment.")
    parser.add_argument(
        "--x_start",
        type=float,
        default=-1.5,
        help="Starting x-coordinate for the experiment.",
    )
    parser.add_argument(
        "--x_end",
        type=float,
        default=1.5,
        help="Ending x-coordinate for the experiment.",
    )
    parser.add_argument(
        "--y_min",
        type=float,
        default=-1.0,
        help="Minimum y-coordinate for the experiment.",
    )
    parser.add_argument(
        "--y_max",
        type=float,
        default=1.0,
        help="Maximum y-coordinate for the experiment.",
    )
    parser.add_argument("--num_trials", type=int, help="Number of trials")

    # Parse arguments
    args = parser.parse_args()

    main(args)
