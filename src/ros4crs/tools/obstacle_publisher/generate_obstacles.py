import random
import itertools
from collections import namedtuple
import matplotlib.pyplot as plt
import shapely
from shapely.geometry import Polygon, LineString, Point
import numpy as np
import networkx as nx
from typing import List, Dict

RoadmapParams = namedtuple(
    "RoadmapParams",
    [
        "num_obstacles",
        "x_min",
        "x_max",
        "y_min",
        "y_max",
        "buffer_amount",
        "start",
        "end",
    ],
)

WIDTH = 0.235
HEIGHT = 0.155


def create_rhombus(x, y, theta):
    """
    Create a rhombus (diamond shape) centered at (x, y) with rotation theta.
    Size controls the size of the rhombus.
    """
    # Create a simple rhombus as a polygon (a square rotated by 45 degrees)
    rhombus_points = [
        (x - WIDTH / 2, y),
        (x, y + HEIGHT / 2),
        (x + WIDTH / 2, y),
        (x, y - HEIGHT / 2),
    ]

    # Create a polygon from the points
    rhombus = Polygon(rhombus_points)

    # Rotate the rhombus around its center by theta degrees
    rotated_rhombus = shapely.affinity.rotate(
        rhombus, theta, origin=(x, y), use_radians=True
    )

    return rotated_rhombus


class ObstacleGraph:
    """
    Keeps track of the obstacles in a graph structure. Makes sure there is never a chain of
    obstacles going from the bottom of the graph to the top that the car would not be able to
    pass through. To do this, we create a graph where the vertices are obstacles, and there is an
    edge if they are within `buffer` distance. We maintain the invariant that there is never
    a path from the bottom of the top of the environment. Also, the obstacles should never
    physically intersect
    """

    obstacles: Dict[int, Polygon]
    graph: nx.Graph

    def __init__(self, params):
        self.obstacles = {}
        self.graph = nx.Graph()
        self.top_node = 0
        self.bottom_node = 1
        self.graph.add_node(self.top_node)
        self.graph.add_node(self.bottom_node)

        self.top_line = LineString(
            [(params["x_min"], params["y_max"]), (params["x_max"], params["y_max"])]
        )
        self.bottom_line = LineString(
            [(params["x_min"], params["y_min"]), (params["x_max"], params["y_min"])]
        )
        self.buffer = params["buffer"]

    def try_to_add_obstacle(self, obstacle: Polygon) -> bool:
        """
        1. Make sure the obstacle does not intersect with other obstacles
        2. (Temporarily) add the obstacle to the graph
            a. If it is within distance "buffer" from an obstacle, add an edge
            b. If it is within distance "buffer" from the top or bottom, add an edge with the
                correspondign node
        3. Check if there is a path from the bottom to the top.
            a. If so, then we remove this obstacle from the graph
            b. Otherwise, this obstacle is "safe", and we return
        """
        for other_obstacle in self.obstacles.values():
            if obstacle.intersects(other_obstacle):
                return False

        new_idx = len(self.graph)
        self.graph.add_node(new_idx)

        for other_idx, other_obstacle in self.obstacles.items():
            if shapely.distance(obstacle, other_obstacle) <= 2 * self.buffer:
                self.graph.add_edge(new_idx, other_idx)

        if shapely.distance(obstacle, self.top_line) <= self.buffer:
            self.graph.add_edge(new_idx, self.top_node)

        if shapely.distance(obstacle, self.bottom_line) <= self.buffer:
            self.graph.add_edge(new_idx, self.bottom_node)

        if nx.has_path(self.graph, self.top_node, self.bottom_node):
            # The obstacle is not safe. Remove it
            print("Obstacle cuts off path. Not adding it")
            self.graph.remove_node(new_idx)
            return False

        # The obstacle is safe!
        self.obstacles[new_idx] = obstacle
        return True


def plot_shape(rhombus, color="blue", fill_color="skyblue"):
    """
    Plot the rhombus for visualization.
    """
    x, y = rhombus.exterior.xy
    plt.plot(x, y, color=color)
    plt.fill(x, y, color=fill_color, alpha=0.5)


def visualize_graph(obstacle_graph):
    """
    Visualizes the obstacle graph with nodes centered at the obstacle centers.
    Edges represent connections between obstacles.
    """
    fig, ax = plt.subplots(figsize=(10, 8))

    # Draw the obstacles
    for node_idx, obstacle in obstacle_graph.obstacles.items():
        x, y = obstacle.centroid.x, obstacle.centroid.y
        patch = plt.Polygon(
            list(obstacle.exterior.coords),
            alpha=0.5,
            edgecolor="blue",
            facecolor="cyan",
        )
        ax.add_patch(patch)

        buffered_obstacle = shapely.buffer(obstacle, params["buffer"])
        buffer_patch = plt.Polygon(
            list(buffered_obstacle.exterior.coords),
            alpha=0.3,
            edgecolor="red",
            facecolor="pink",
        )
        ax.add_patch(buffer_patch)
        plt.text(
            x, y, str(node_idx), ha="center", va="center", fontsize=8, color="black"
        )

    # Draw the top and bottom lines
    top_line = obstacle_graph.top_line
    bottom_line = obstacle_graph.bottom_line
    ax.plot(*top_line.xy, color="red", label="Top Line")
    ax.plot(*bottom_line.xy, color="green", label="Bottom Line")

    # Add graph edges
    pos = {}  # Position dictionary for nodes
    for node_idx, obstacle in obstacle_graph.obstacles.items():
        pos[node_idx] = (obstacle.centroid.x, obstacle.centroid.y)
    pos[obstacle_graph.top_node] = (
        0,
        1.2 * top_line.bounds[3],
    )  # Place top node visually above
    pos[obstacle_graph.bottom_node] = (
        0,
        1.2 * bottom_line.bounds[1],
    )  # Place bottom node visually below

    nx.draw(
        obstacle_graph.graph,
        pos,
        ax=ax,
        node_size=300,
        node_color="orange",
        with_labels=True,
        font_size=8,
        font_color="black",
    )

    ax.set_xlim(-1.5, 1.5)
    ax.set_ylim(-1.5, 1.5)
    ax.set_aspect("equal")
    ax.set_title("Obstacle Graph")
    plt.legend()
    plt.show()


def generate_environment(num_obstacles, params):
    """
    Generates the environment with a specified number of rhombuses.
    The process stops if a rhombus is added that disconnects the start and end points.
    It ensures that rhombuses don't intersect with each other (before buffering).
    """
    rhombus_yamls = []

    random.seed(params["seed"])

    obstacle_graph = ObstacleGraph(params)

    while len(obstacle_graph.obstacles) < num_obstacles:

        # Generate a random rhombus
        x, y = random.uniform(params["x_min"], params["x_max"]), random.uniform(
            params["y_min"], params["y_max"]
        )
        theta = random.uniform(0, 2 * np.pi)  # Random angle
        rhombus = create_rhombus(x, y, theta)

        if obstacle_graph.try_to_add_obstacle(rhombus):
            print(f"Added rhombus {len(obstacle_graph.obstacles)}")
            rhombus_yamls.append({"xCenter": x, "yCenter": y, "theta_rad": theta})

    print(f"Generated environment with {len(rhombus_yamls)} rhombuses.")
    return rhombus_yamls, list(obstacle_graph.obstacles.values())


# params = {
#     "x_min": -0.5,
#     "x_max": 0.5,
#     "y_min": -1.0,
#     "y_max": 1.0,
#     "buffer": .2,
#     "seed": 40
# }

# obstacle_graph, yamls = generate_environment(18, params)
# visualize_graph(obstacle_graph)

# for rhombus in obstacle_graph.obstacles.values():
#     plot_shape(rhombus)
#     plot_shape(shapely.buffer(rhombus, params["buffer"]), "red", "pink")

# plt.gca().set_aspect('equal', adjustable='box')
# plt.show()
