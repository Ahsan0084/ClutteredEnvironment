from typing import Tuple, List
from shapely import Polygon
from shapely.strtree import STRtree
from shapely.affinity import translate, rotate


class CollisionDetector:
    tree: STRtree
    centered_car: Polygon
    car_length: float
    car_width: float

    def __init__(self, rhombuses: List[Polygon], car_length: float, car_width: float):
        self.tree = STRtree(rhombuses)
        self.centered_car = Polygon.from_bounds(
            -car_length / 2, -car_width / 2, car_length / 2, car_width / 2
        )

    def car_collides(self, x: float, y: float, theta: float) -> bool:
        translated_car = translate(self.centered_car, x, y)
        rotated_car = rotate(translated_car, theta, use_radians=True)
        intersections = self.tree.query(rotated_car, "intersects")
        return len(intersections) >= 1
