"""
Graph module for Roblox pathfinding port.
Builds grid-based graph from road parts, mirrors findRoadPoint() and grid formation from dijkstra_script.txt.
"""

import math
import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Dict, Tuple, Optional, Set
from collections import defaultdict

from geometry import Vector3, Part, CFrame, load_all_geometry
from obstacles import ObstacleDetector, ObstacleType, PENALTY_WEIGHTS, classify_road_part, get_road_penalty


# Grid configuration from dijkstra_script.txt
GRID_STEP = 8.0  # studs per grid cell


@dataclass
class GridNode:
    """A node in the grid graph."""
    index: int
    position: Vector3  # world position
    grid_x: int
    grid_z: int
    road_part: Optional[Part] = None
    obstacle_penalty: float = 1.0
    is_walkable: bool = True
    connections: Dict[int, float] = field(default_factory=dict)  # neighbor_index -> cost
    
    def to_dict(self) -> dict:
        return {
            "index": self.index,
            "position": self.position.to_tuple(),
            "grid_x": self.grid_x,
            "grid_z": self.grid_z,
            "road_part": self.road_part.name if self.road_part else None,
            "obstacle_penalty": self.obstacle_penalty,
            "is_walkable": self.is_walkable,
            "connections": self.connections,
        }


class GridGraph:
    """Grid-based graph built from road parts.
    
    Mirrors the process from dijkstra_script.txt:
    1. findRoadPoint() - samples road parts to find valid grid positions
    2. Forms bounding box of all roads
    3. Creates grid with GRID_STEP = 8
    4. Builds nodes at valid positions
    5. tryConnect() - connects neighbors (4-way + 4 diagonal = 8-way)
    6. Builds adjacency list
    """
    
    def __init__(self, road_parts: List[Part], obstacle_detector: ObstacleDetector, grid_step: float = GRID_STEP):
        self.road_parts = road_parts
        self.obstacle_detector = obstacle_detector
        self.grid_step = grid_step
        
        self.nodes: List[GridNode] = []
        self.grid_index: Dict[Tuple[int, int], int] = {}  # (grid_x, grid_z) -> node_index
        self.position_to_node: Dict[Tuple[float, float, float], int] = {}  # approximate
        self.bounds_min: Optional[Vector3] = None
        self.bounds_max: Optional[Vector3] = None
        # Luau grid origin: floor(min / GRID_STEP) * GRID_STEP.
        self.grid_origin_x: float = 0.0
        self.grid_origin_z: float = 0.0
        
        self._build_graph()
    
    def _get_road_bounds(self) -> Tuple[Vector3, Vector3]:
        """Get bounding box of all road parts."""
        min_v = None
        max_v = None
        for part in self.road_parts:
            p_min, p_max = part.get_bounding_box()
            if min_v is None:
                min_v = p_min
                max_v = p_max
            else:
                min_v = Vector3(
                    min(min_v.x, p_min.x),
                    min(min_v.y, p_min.y),
                    min(min_v.z, p_min.z)
                )
                max_v = Vector3(
                    max(max_v.x, p_max.x),
                    max(max_v.y, p_max.y),
                    max(max_v.z, p_max.z)
                )
        return min_v, max_v
    
    def _world_to_grid(self, pos: Vector3) -> Tuple[int, int]:
        """Convert world position to grid coordinates."""
        if self.bounds_min is None:
            raise ValueError("Graph not built yet")
        gx = round((pos.x - self.grid_origin_x) / self.grid_step)
        gz = round((pos.z - self.grid_origin_z) / self.grid_step)
        return (gx, gz)
    
    def _grid_to_world(self, gx: int, gz: int) -> Vector3:
        """Convert grid coordinates to world position (center of cell)."""
        if self.bounds_min is None:
            raise ValueError("Graph not built yet")
        x = self.grid_origin_x + gx * self.grid_step
        z = self.grid_origin_z + gz * self.grid_step
        # Y at the road top surface, as findRoadPoint() returns.
        # First check what road parts cover this X,Z
        test_pos = Vector3(x, 0, z)  # Y doesn't matter for XZ overlap check
        road_part = self._find_road_part_at(test_pos)
        if road_part:
            y = road_part.cframe.point_to_world_space(Vector3(0, road_part.size.y / 2, 0)).y
        else:
            # Fallback: use average road Y
            y = sum(p.cframe.position.y for p in self.road_parts) / len(self.road_parts)
        return Vector3(x, y, z)
    
    def _find_road_part_at(self, pos: Vector3) -> Optional[Part]:
        """Find which road part contains this position."""
        for part in self.road_parts:
            if part.contains_point(pos):
                return part
        return None
    
    def _is_valid_grid_position(self, pos: Vector3) -> bool:
        """Check if a grid position is valid (on road, not in impassable obstacle)."""
        # Must be on a road part
        road_part = self._find_road_part_at(pos)
        if not road_part:
            return False
        
        # Must not be in impassable obstacle
        if self.obstacle_detector.is_impassable(pos):
            return False
        
        return True
    
    def _build_graph(self):
        """Build the grid graph from road parts."""
        # 1. Get road bounds
        self.bounds_min, self.bounds_max = self._get_road_bounds()
        if self.bounds_min is None or self.bounds_max is None:
            return
        
        print(f"Road bounds: min={self.bounds_min.to_tuple()}, max={self.bounds_max.to_tuple()}")
        self.grid_origin_x = math.floor(self.bounds_min.x / self.grid_step) * self.grid_step
        self.grid_origin_z = math.floor(self.bounds_min.z / self.grid_step) * self.grid_step
        
        # 2. Luau loops from gx0/gz0 through maxX/maxZ in GRID_STEP increments.
        grid_w = int(math.floor((self.bounds_max.x - self.grid_origin_x) / self.grid_step)) + 1
        grid_h = int(math.floor((self.bounds_max.z - self.grid_origin_z) / self.grid_step)) + 1
        
        print(f"Grid size: {grid_w} x {grid_h} cells")
        
        # 3. Sample grid positions (mirrors findRoadPoint)
        node_index = 0
        for gx in range(grid_w):
            for gz in range(grid_h):
                world_pos = self._grid_to_world(gx, gz)
                
                if self._is_valid_grid_position(world_pos):
                    road_part = self._find_road_part_at(world_pos)
                    
                    node = GridNode(
                        index=node_index,
                        position=world_pos,
                        grid_x=gx,
                        grid_z=gz,
                        road_part=road_part,
                        obstacle_penalty=0.0,
                        is_walkable=True
                    )
                    self.nodes.append(node)
                    self.grid_index[(gx, gz)] = node_index
                    self.position_to_node[world_pos.to_tuple()] = node_index
                    node_index += 1
        
        print(f"Created {len(self.nodes)} valid nodes")
        
        # 4. Connect neighbors (tryConnect equivalent)
        self._connect_neighbors()
        
        print(f"Graph built with {len(self.nodes)} nodes and {sum(len(n.connections) for n in self.nodes)} edges")
    
    def _connect_neighbors(self):
        """Connect each node to its neighbors (8-way connectivity).
        
        Mirrors the connection logic from dijkstra_script.txt:
        - 4 cardinal directions (N, E, S, W)
        - 4 diagonal directions (NE, SE, SW, NW)
        - scanEdge(a, b) -> blocked, extra
        - Cost = Euclidean distance + extra
        """
        directions = [
            (0, 1),   # North
            (1, 1),   # Northeast
            (1, 0),   # East
            (1, -1),  # Southeast
            (0, -1),  # South
            (-1, -1), # Southwest
            (-1, 0),  # West
            (-1, 1),  # Northwest
        ]
        
        for node in self.nodes:
            if not node.is_walkable:
                continue
            
            for dx, dz in directions:
                nx, nz = node.grid_x + dx, node.grid_z + dz
                neighbor_idx = self.grid_index.get((nx, nz))
                
                if neighbor_idx is not None:
                    neighbor = self.nodes[neighbor_idx]
                    if not neighbor.is_walkable:
                        continue
                    
                    # Luau: blocked, extra = scanEdge(a, b)
                    scan = self.obstacle_detector.scan_edge(node.position, neighbor.position)
                    if scan.blocked:
                        continue
                    
                    dist = (node.position - neighbor.position).magnitude()
                    cost = dist + scan.extra
                    
                    node.connections[neighbor_idx] = cost
                    neighbor.connections[node.index] = cost
    
    def get_nearest_node(self, position: Vector3) -> Optional[int]:
        """Find nearest walkable node to a position (mirrors nearestNodeIndex)."""
        if not self.nodes:
            return None
        
        best_idx = None
        best_dist = float('inf')
        
        for node in self.nodes:
            if not node.is_walkable:
                continue
            dist = (node.position - position).magnitude()
            if dist < best_dist:
                best_dist = dist
                best_idx = node.index
        
        return best_idx
    
    def get_node(self, index: int) -> Optional[GridNode]:
        """Get node by index."""
        if 0 <= index < len(self.nodes):
            return self.nodes[index]
        return None
    
    def get_adjacency_list(self) -> Dict[int, Dict[int, float]]:
        """Get adjacency list representation."""
        return {node.index: node.connections for node in self.nodes}
    
    def to_json(self) -> dict:
        """Export graph to JSON."""
        return {
            "grid_step": self.grid_step,
            "bounds_min": self.bounds_min.to_tuple() if self.bounds_min else None,
            "bounds_max": self.bounds_max.to_tuple() if self.bounds_max else None,
            "nodes": [node.to_dict() for node in self.nodes],
        }
    
    def save_json(self, filepath: Path):
        """Save graph to JSON file."""
        with open(filepath, 'w') as f:
            json.dump(self.to_json(), f, indent=2)
        print(f"Graph saved to {filepath}")


def build_graph_from_roblox_data(data_dir: Path) -> GridGraph:
    """Build complete graph from Roblox exported data."""
    geometry = load_all_geometry(data_dir)
    
    # Combine all obstacles
    all_obstacles = (
        geometry["kayu"] + 
        geometry["zona_merah"] + 
        geometry["tembok"] + 
        geometry["tembok_tebal"]
    )
    
    # Create obstacle detector
    obstacle_detector = ObstacleDetector(all_obstacles, grid_step=GRID_STEP)
    
    # Build graph from road parts
    graph = GridGraph(geometry["roads"], obstacle_detector, GRID_STEP)
    
    return graph


if __name__ == "__main__":
    data_dir = Path(r"D:\unej\python_ai\pathfinding_port\data")
    graph = build_graph_from_roblox_data(data_dir)
    
    # Save graph
    graph.save_json(data_dir / "graph.json")
    
    # Test nearest node
    test_pos = Vector3(-76.4, 0.06, -429.97)  # GoalToko
    nearest = graph.get_nearest_node(test_pos)
    if nearest is not None:
        node = graph.get_node(nearest)
        print(f"\nNearest to GoalToko: node {nearest} at {node.position.to_tuple()}")
    
    # Print some stats
    walkable = sum(1 for n in graph.nodes if n.is_walkable)
    print(f"\nWalkable nodes: {walkable}/{len(graph.nodes)}")
    print(f"Total edges: {sum(len(n.connections) for n in graph.nodes)}")