"""
Geometry module for Roblox pathfinding port.
Handles Vector3, CFrame, Part geometry, and coordinate transformations.
"""

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import List, Tuple, Optional


@dataclass
class Vector3:
    """Roblox Vector3 equivalent."""
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0
    
    def __add__(self, other: 'Vector3') -> 'Vector3':
        return Vector3(self.x + other.x, self.y + other.y, self.z + other.z)
    
    def __sub__(self, other: 'Vector3') -> 'Vector3':
        return Vector3(self.x - other.x, self.y - other.y, self.z - other.z)
    
    def __mul__(self, scalar: float) -> 'Vector3':
        return Vector3(self.x * scalar, self.y * scalar, self.z * scalar)
    
    def __truediv__(self, scalar: float) -> 'Vector3':
        return Vector3(self.x / scalar, self.y / scalar, self.z / scalar)
    
    def dot(self, other: 'Vector3') -> float:
        return self.x * other.x + self.y * other.y + self.z * other.z
    
    def cross(self, other: 'Vector3') -> 'Vector3':
        return Vector3(
            self.y * other.z - self.z * other.y,
            self.z * other.x - self.x * other.z,
            self.x * other.y - self.y * other.x
        )
    
    def magnitude(self) -> float:
        return math.sqrt(self.x**2 + self.y**2 + self.z**2)
    
    def unit(self) -> 'Vector3':
        mag = self.magnitude()
        if mag == 0:
            return Vector3(0, 0, 0)
        return self / mag
    
    def to_tuple(self) -> Tuple[float, float, float]:
        return (self.x, self.y, self.z)
    
    @classmethod
    def from_tuple(cls, t: Tuple[float, float, float]) -> 'Vector3':
        return cls(t[0], t[1], t[2])


@dataclass
class CFrame:
    """Roblox CFrame equivalent - position + rotation matrix.
    
    Rotation matrix is stored in row-major order (Roblox GetComponents convention):
    [r00, r01, r02, r10, r11, r12, r20, r21, r22]
    where rows are Right, Up, Look vectors in world space.
    """
    position: Vector3
    # 3x3 rotation matrix as flat list in row-major order
    # [Right.x, Right.y, Right.z, Up.x, Up.y, Up.z, Look.x, Look.y, Look.z]
    rotation: List[float]
    
    @classmethod
    def from_roblox_data(cls, pos: List[float], rot: List[float]) -> 'CFrame':
        return cls(Vector3.from_tuple(pos), rot)
    
    def point_to_world_space(self, local_point: Vector3) -> Vector3:
        """Transform a local point to world space using row-major matrix."""
        r = self.rotation
        # row-major: x = Right.x*lx + Right.y*ly + Right.z*lz
        x = r[0] * local_point.x + r[1] * local_point.y + r[2] * local_point.z
        y = r[3] * local_point.x + r[4] * local_point.y + r[5] * local_point.z
        z = r[6] * local_point.x + r[7] * local_point.y + r[8] * local_point.z
        return Vector3(x, y, z) + self.position
    
    def point_to_object_space(self, world_point: Vector3) -> Vector3:
        """Transform a world point to local space (inverse = transpose for orthonormal)."""
        r = self.rotation
        local = world_point - self.position
        # Transpose: multiply by columns
        x = r[0] * local.x + r[3] * local.y + r[6] * local.z
        y = r[1] * local.x + r[4] * local.y + r[7] * local.z
        z = r[2] * local.x + r[5] * local.y + r[8] * local.z
        return Vector3(x, y, z)
    
    def vector_to_world_space(self, local_vector: Vector3) -> Vector3:
        """Transform a local direction vector to world space."""
        r = self.rotation
        x = r[0] * local_vector.x + r[1] * local_vector.y + r[2] * local_vector.z
        y = r[3] * local_vector.x + r[4] * local_vector.y + r[5] * local_vector.z
        z = r[6] * local_vector.x + r[7] * local_vector.y + r[8] * local_vector.z
        return Vector3(x, y, z)
    
    def get_right_vector(self) -> Vector3:
        return Vector3(self.rotation[0], self.rotation[3], self.rotation[6])
    
    def get_up_vector(self) -> Vector3:
        return Vector3(self.rotation[1], self.rotation[4], self.rotation[7])
    
    def get_look_vector(self) -> Vector3:
        return Vector3(self.rotation[2], self.rotation[5], self.rotation[8])


@dataclass
class Part:
    """Roblox Part equivalent with geometry."""
    name: str
    cframe: CFrame
    size: Vector3
    can_collide: bool = True
    transparency: float = 0.0
    material: str = "Plastic"
    
    def get_bounding_box(self) -> Tuple[Vector3, Vector3]:
        """Get world-space bounding box (min, max)."""
        # Local half-size
        half = self.size * 0.5
        # 8 corners in local space
        corners_local = [
            Vector3(-half.x, -half.y, -half.z),
            Vector3(half.x, -half.y, -half.z),
            Vector3(-half.x, half.y, -half.z),
            Vector3(half.x, half.y, -half.z),
            Vector3(-half.x, -half.y, half.z),
            Vector3(half.x, -half.y, half.z),
            Vector3(-half.x, half.y, half.z),
            Vector3(half.x, half.y, half.z),
        ]
        # Transform to world space
        corners_world = [self.cframe.point_to_world_space(c) for c in corners_local]
        # Find min/max
        min_v = Vector3(
            min(c.x for c in corners_world),
            min(c.y for c in corners_world),
            min(c.z for c in corners_world)
        )
        max_v = Vector3(
            max(c.x for c in corners_world),
            max(c.y for c in corners_world),
            max(c.z for c in corners_world)
        )
        return min_v, max_v
    
    def contains_point(self, point: Vector3) -> bool:
        """Check if point is inside this part's bounding box."""
        local = self.cframe.point_to_object_space(point)
        half = self.size * 0.5
        return (abs(local.x) <= half.x and 
                abs(local.y) <= half.y and 
                abs(local.z) <= half.z)


def load_parts_from_json(filepath: Path) -> List[Part]:
    """Load parts from JSON file exported from Roblox."""
    with open(filepath) as f:
        data = json.load(f)
    
    parts = []
    for item in data:
        pos = item["position"]
        rot = item["cframe_rotation"]
        size = item["size"]
        cframe = CFrame.from_roblox_data(pos, rot)
        part = Part(
            name=item["name"],
            cframe=cframe,
            size=Vector3.from_tuple(size),
            can_collide=True,
            transparency=0.0,
            material="Asphalt" if "Jalan" in item["name"] or "Goal" in item["name"] else "Plastic"
        )
        parts.append(part)
    return parts


def load_all_geometry(data_dir: Path) -> dict:
    """Load all geometry data from JSON files."""
    return {
        "roads": load_parts_from_json(data_dir / "road_parts.json"),
        "kayu": load_parts_from_json(data_dir / "kayu_obstacles.json"),
        "zona_merah": load_parts_from_json(data_dir / "zona_merah_obstacles.json"),
        "tembok": load_parts_from_json(data_dir / "tembok_obstacles.json"),
        "tembok_tebal": load_parts_from_json(data_dir / "tembok_tebal_obstacles.json"),
    }


if __name__ == "__main__":
    # Test loading
    data_dir = Path(r"D:\unej\python_ai\pathfinding_port\data")
    geometry = load_all_geometry(data_dir)
    for key, parts in geometry.items():
        print(f"{key}: {len(parts)} parts")
    # Test bounding box
    if geometry["roads"]:
        road = geometry["roads"][0]
        min_v, max_v = road.get_bounding_box()
        print(f"\nFirst road: {road.name}")
        print(f"  Position: {road.cframe.position.to_tuple()}")
        print(f"  Size: {road.size.to_tuple()}")
        print(f"  BBox min: {min_v.to_tuple()}")
        print(f"  BBox max: {max_v.to_tuple()}")