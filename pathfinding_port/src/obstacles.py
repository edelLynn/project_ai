"""
Obstacles module for Roblox pathfinding port.
Handles obstacle detection, classification, and penalty costs.
"""

from dataclasses import dataclass
from enum import Enum
from typing import List, Optional, Tuple
import math

from geometry import Part, Vector3


class ObstacleType(Enum):
    KAYU = "Kayu"
    ZONA_MERAH = "ZonaMerah"
    TEMBOK = "Tembok"
    TEMBOK_TEBAL = "TembokTebal"
    JALAN = "Jalan"
    LAPANGAN = "Lapangan"


# Direct edge extras from dijkstra_script.txt. Jalan/Lapangan add none.
PENALTY_WEIGHTS = {
    ObstacleType.KAYU: 20.0,
    ObstacleType.ZONA_MERAH: 30.0,
    ObstacleType.TEMBOK: float('inf'),
    ObstacleType.TEMBOK_TEBAL: float('inf'),
}

# Costs from humanoid_script.txt (PathfindingService Costs table)
PATHFINDING_COSTS = {
    "Jalan": 0.5,
    "Lapangan": 30,
    "Kayu": 6,
    "ZonaMerah": 25,
    "Tembok": float('inf'),
    "TembokTebal": float('inf'),
}


@dataclass(frozen=True)
class EdgeScan:
    blocked: bool
    extra: float
    hits: Tuple[Part, ...]


def obstacle_type(part: Part) -> Optional[ObstacleType]:
    name = part.name.lower()
    if "temboktebal" in name or "tembok_tebal" in name or "tebal" in name:
        return ObstacleType.TEMBOK_TEBAL
    if "tembok" in name:
        return ObstacleType.TEMBOK
    if "kayu" in name:
        return ObstacleType.KAYU
    if name == "zonamerah" or "zona" in name or "merah" in name:
        return ObstacleType.ZONA_MERAH
    if "jalan" in name or "goal" in name:
        return ObstacleType.JALAN
    if "lapangan" in name:
        return ObstacleType.LAPANGAN
    return None


def _footprint(part: Part) -> List[Tuple[float, float]]:
    half = part.size * 0.5
    return [(p.x, p.z) for p in (
        part.cframe.point_to_world_space(Vector3(-half.x, 0, -half.z)),
        part.cframe.point_to_world_space(Vector3(half.x, 0, -half.z)),
        part.cframe.point_to_world_space(Vector3(half.x, 0, half.z)),
        part.cframe.point_to_world_space(Vector3(-half.x, 0, half.z)),
    )]


def _overlap_convex(a: List[Tuple[float, float]], b: List[Tuple[float, float]]) -> bool:
    for polygon in (a, b):
        for i, (x1, z1) in enumerate(polygon):
            x2, z2 = polygon[(i + 1) % len(polygon)]
            axis = (-(z2 - z1), x2 - x1)
            amin, amax = min(x * axis[0] + z * axis[1] for x, z in a), max(x * axis[0] + z * axis[1] for x, z in a)
            bmin, bmax = min(x * axis[0] + z * axis[1] for x, z in b), max(x * axis[0] + z * axis[1] for x, z in b)
            if amax < bmin or bmax < amin:
                return False
    return True


@dataclass
class ObstacleInfo:
    obstacle_type: ObstacleType
    part: Part
    penalty: float
    is_impassable: bool
    
    @classmethod
    def from_part(cls, part: Part) -> 'ObstacleInfo':
        name = part.name.lower()
        if "kayu" in name:
            obs_type = ObstacleType.KAYU
        elif "zona" in name or "merah" in name:
            obs_type = ObstacleType.ZONA_MERAH
        elif "tebal" in name:
            obs_type = ObstacleType.TEMBOK_TEBAL
        elif "tembok" in name:
            obs_type = ObstacleType.TEMBOK
        elif "jalan" in name or "goal" in name:
            obs_type = ObstacleType.JALAN
        elif "lapangan" in name:
            obs_type = ObstacleType.LAPANGAN
        else:
            if part.material == "Glass":
                obs_type = ObstacleType.TEMBOK
            else:
                obs_type = ObstacleType.JALAN
        
        penalty = PENALTY_WEIGHTS.get(obs_type, 1.0)
        is_impassable = penalty == float('inf')
        
        return cls(
            obstacle_type=obs_type,
            part=part,
            penalty=penalty,
            is_impassable=is_impassable
        )


class ObstacleDetector:
    """Static exported-geometry substitute for Roblox's overlap query."""
    def __init__(self, obstacles: List[Part], grid_step: float = 8.0):
        self.obstacles = list(obstacles)
        self.grid_step = grid_step
        # Separate by type for backwards compatibility
        self.kayu_parts = [p for p in obstacles if "kayu" in p.name.lower()]
        self.zona_merah_parts = [p for p in obstacles if "zona" in p.name.lower() or "merah" in p.name.lower()]
        self.tembok_parts = [p for p in obstacles if "tembok" in p.name.lower()]
        self.all_obstacle_parts = self.kayu_parts + self.zona_merah_parts + self.tembok_parts

    # --- New scan_edge for graph building (matches Luau scanEdge) ---
    def scan_edge(self, a: Vector3, b: Vector3) -> EdgeScan:
        dx, dz = b.x - a.x, b.z - a.z
        flat_length = math.hypot(dx, dz)
        if flat_length < 0.01:
            return EdgeScan(False, 0.0, ())
        ux, uz = dx / flat_length, dz / flat_length
        px, pz = -uz, ux
        center = Vector3((a.x + b.x) / 2, (a.y + b.y) / 2 + 2, (a.z + b.z) / 2)
        half_length, half_width = (flat_length + 4) / 2, 2.0
        query = [(center.x + sx * half_length * ux + sz * half_width * px,
                  center.z + sx * half_length * uz + sz * half_width * pz)
                 for sx, sz in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        y_min, y_max = center.y - 2, center.y + 2
        hits, blocked, extra = [], False, 0.0
        for part in self.obstacles:
            part_min, part_max = part.get_bounding_box()
            if part_max.y < y_min or part_min.y > y_max or not _overlap_convex(query, _footprint(part)):
                continue
            hits.append(part)
            kind = obstacle_type(part)
            if kind in (ObstacleType.TEMBOK, ObstacleType.TEMBOK_TEBAL):
                blocked = True
            elif kind is ObstacleType.KAYU:
                extra += 20
            elif kind is ObstacleType.ZONA_MERAH:
                extra += 30
        return EdgeScan(blocked, extra, tuple(hits))

    # --- Backwards compatibility for tests/main.py ---
    def get_obstacle_at_point(self, point: Vector3) -> Optional[ObstacleInfo]:
        for part in self.tembok_parts:
            if part.contains_point(point):
                return ObstacleInfo.from_part(part)
        for part in self.zona_merah_parts:
            if part.contains_point(point):
                return ObstacleInfo.from_part(part)
        for part in self.kayu_parts:
            if part.contains_point(point):
                return ObstacleInfo.from_part(part)
        return None

    def get_penalty_at_point(self, point: Vector3) -> float:
        info = self.get_obstacle_at_point(point)
        if info:
            return info.penalty
        return 1.0  # default for Jalan

    def is_impassable(self, point: Vector3) -> bool:
        return any(obstacle_type(p) in (ObstacleType.TEMBOK, ObstacleType.TEMBOK_TEBAL) and p.contains_point(point) for p in self.obstacles)


def classify_road_part(part: Part) -> ObstacleType:
    name = part.name.lower()
    if "lapangan" in name:
        return ObstacleType.LAPANGAN
    return ObstacleType.JALAN


def get_road_penalty(part: Part) -> float:
    obs_type = classify_road_part(part)
    return PENALTY_WEIGHTS.get(obs_type, 1.0)


if __name__ == "__main__":
    from geometry import load_all_geometry
    from pathlib import Path
    
    data_dir = Path(r"D:\unej\python_ai\pathfinding_port\data")
    geometry = load_all_geometry(data_dir)
    
    all_obstacles = geometry["kayu"] + geometry["zona_merah"] + geometry["tembok"] + geometry["tembok_tebal"]
    detector = ObstacleDetector(all_obstacles)
    
    test_point = Vector3(-51.3, 2.5, -291.65)
    info = detector.get_obstacle_at_point(test_point)
    print(f"Point {test_point.to_tuple()}: {info.obstacle_type.value if info else 'None'}")
    
    test_point2 = Vector3(2.9, 13.9, -420.9)
    info2 = detector.get_obstacle_at_point(test_point2)
    print(f"Point {test_point2.to_tuple()}: {info2.obstacle_type.value if info2 else 'None'}")
    
    for road in geometry["roads"][:3]:
        print(f"Road {road.name}: {classify_road_part(road).value}, penalty={get_road_penalty(road)}")