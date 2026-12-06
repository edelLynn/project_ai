"""
Dijkstra untuk port pathfinding Roblox.

- dijkstra_luau(): port langsung dijkstra() di dijkstra_script.txt
  (memilih minimum dari daftar unvisited, O(V^2)).
- dijkstra(): versi optimasi dengan heapq (binary heap). Hasil biaya
  sama, tetapi BUKAN implementasi identik dengan Luau.
"""

import math
import heapq
from typing import Dict, List, Optional, Tuple, Set
from dataclasses import dataclass, field

from graph import GridGraph, GridNode


@dataclass
class DijkstraResult:
    """Result of Dijkstra pathfinding."""
    path: List[int]           # Node indices from start to goal
    total_cost: float
    nodes_explored: int
    distances: Dict[int, float]
    previous: Dict[int, Optional[int]]
    success: bool


def dijkstra(graph: GridGraph, start_idx: int, goal_idx: int) -> DijkstraResult:
    """
    Dijkstra's algorithm implementation.
    
     Versi optimasi (bukan port identik dari Luau):
    - Uses priority queue (min-heap) for open set
    - Distance dictionary for shortest known distances
    - Previous dictionary for path reconstruction
    - Early exit when goal is reached
    """
    
    # Validate indices
    if start_idx < 0 or start_idx >= len(graph.nodes):
        return DijkstraResult([], 0, 0, {}, {}, False)
    if goal_idx < 0 or goal_idx >= len(graph.nodes):
        return DijkstraResult([], 0, 0, {}, {}, False)
    
    start_node = graph.get_node(start_idx)
    goal_node = graph.get_node(goal_idx)
    
    if not start_node or not start_node.is_walkable:
        return DijkstraResult([], 0, 0, {}, {}, False)
    if not goal_node or not goal_node.is_walkable:
        return DijkstraResult([], 0, 0, {}, {}, False)
    
    # Initialize
    distances: Dict[int, float] = {start_idx: 0.0}
    previous: Dict[int, Optional[int]] = {start_idx: None}
    visited: Set[int] = set()
    nodes_explored = 0
    
    # Priority queue: (distance, node_index)
    # Using heapq for efficient min extraction
    pq: List[Tuple[float, int]] = [(0.0, start_idx)]
    
    adj = graph.get_adjacency_list()
    
    while pq:
        current_dist, current_idx = heapq.heappop(pq)
        
        # Skip if already visited with better distance
        if current_idx in visited:
            continue
        
        # Skip if we found a better path already
        if current_dist > distances.get(current_idx, float('inf')):
            continue
        
        visited.add(current_idx)
        nodes_explored += 1
        
        # Early exit: reached goal
        if current_idx == goal_idx:
            break
        
        # Explore neighbors
        current_node = graph.get_node(current_idx)
        if not current_node:
            continue
        
        for neighbor_idx, edge_cost in current_node.connections.items():
            if neighbor_idx in visited:
                continue
            
            neighbor_node = graph.get_node(neighbor_idx)
            if not neighbor_node or not neighbor_node.is_walkable:
                continue
            
            new_dist = current_dist + edge_cost
            
            # Relaxation step
            if new_dist < distances.get(neighbor_idx, float('inf')):
                distances[neighbor_idx] = new_dist
                previous[neighbor_idx] = current_idx
                heapq.heappush(pq, (new_dist, neighbor_idx))
    
    # Reconstruct path
    path = []
    if goal_idx in distances:
        # Path found
        current = goal_idx
        while current is not None:
            path.append(current)
            current = previous.get(current)
        path.reverse()
        
        return DijkstraResult(
            path=path,
            total_cost=distances[goal_idx],
            nodes_explored=nodes_explored,
            distances=distances,
            previous=previous,
            success=True
        )
    else:
        # No path found
        return DijkstraResult(
            path=[],
            total_cost=float('inf'),
            nodes_explored=nodes_explored,
            distances=distances,
            previous=previous,
            success=False
        )

def dijkstra_luau(graph: GridGraph, start_idx: int, goal_idx: int) -> DijkstraResult:
    """
    Port langsung dijkstra() dari dijkstra_script.txt.

    Sama seperti Luau: node berikutnya dipilih dengan menelusuri seluruh
    daftar unvisited (O(V^2)), tanpa priority queue.
    """
    n = len(graph.nodes)
    if not (0 <= start_idx < n and 0 <= goal_idx < n):
        return DijkstraResult([], float('inf'), 0, {}, {}, False)

    distances = [math.inf] * n
    previous: List[Optional[int]] = [None] * n
    visited = [False] * n
    unvisited = list(range(n))
    distances[start_idx] = 0.0
    nodes_explored = 0

    while unvisited:
        # Luau: cari indeks dengan jarak terkecil di tabel unvisited
        best_k = 0
        for k, i in enumerate(unvisited):
            if distances[i] < distances[unvisited[best_k]]:
                best_k = k

        current = unvisited.pop(best_k)
        if distances[current] == math.inf:
            break                      # Luau: return nil (sisa node tak terjangkau)

        nodes_explored += 1
        if current == goal_idx:
            break

        visited[current] = True
        for neighbor, edge_cost in graph.nodes[current].connections.items():
            if not visited[neighbor]:
                new_dist = distances[current] + edge_cost
                if new_dist < distances[neighbor]:
                    distances[neighbor] = new_dist
                    previous[neighbor] = current

    dist_dict = {i: d for i, d in enumerate(distances) if d != math.inf}
    prev_dict = {i: p for i, p in enumerate(previous) if p is not None}

    if distances[goal_idx] == math.inf:
        return DijkstraResult([], float('inf'), nodes_explored, dist_dict, prev_dict, False)

    path = []
    current = goal_idx
    while current is not None:
        path.append(current)
        current = previous[current]
    path.reverse()

    return DijkstraResult(path, distances[goal_idx], nodes_explored, dist_dict, prev_dict, True)

def reconstruct_path(previous: Dict[int, Optional[int]], start_idx: int, goal_idx: int) -> List[int]:
    """Reconstruct path from previous dictionary."""
    if goal_idx not in previous:
        return []
    
    path = []
    current = goal_idx
    while current is not None:
        path.append(current)
        current = previous.get(current)
    path.reverse()
    
    # Verify start
    if path and path[0] == start_idx:
        return path
    return []


def get_path_positions(graph: GridGraph, path: List[int]) -> List[Tuple[float, float, float]]:
    """Convert node index path to world positions."""
    positions = []
    for idx in path:
        node = graph.get_node(idx)
        if node:
            positions.append(node.position.to_tuple())
    return positions


def calculate_path_length(graph: GridGraph, path: List[int]) -> float:
    """Calculate total Euclidean length of path."""
    if len(path) < 2:
        return 0.0
    
    total = 0.0
    for i in range(len(path) - 1):
        node_a = graph.get_node(path[i])
        node_b = graph.get_node(path[i + 1])
        if node_a and node_b:
            total += (node_a.position - node_b.position).magnitude()
    return total


if __name__ == "__main__":
    from pathlib import Path
    from graph import build_graph_from_roblox_data
    from geometry import Vector3
    
    data_dir = Path(r"D:\unej\python_ai\pathfinding_port\data")
    graph = build_graph_from_roblox_data(data_dir)
    
    # Test: GoalRumah to GoalToko
    start_pos = Vector3(-14.3, 1.0, -184.5)  # GoalRumah
    goal_pos = Vector3(-76.4, 0.06, -429.97)  # GoalToko
    
    
    start_idx = graph.get_nearest_node(start_pos)
    goal_idx = graph.get_nearest_node(goal_pos)
    
    print(f"Start node: {start_idx}")
    print(f"Goal node: {goal_idx}")
    
    if start_idx is not None and goal_idx is not None:
        result = dijkstra(graph, start_idx, goal_idx)
        
        if result.success:
            print(f"\nPath found!")
            print(f"  Nodes in path: {len(result.path)}")
            print(f"  Total cost: {result.total_cost:.2f}")
            print(f"  Nodes explored: {result.nodes_explored}")
            print(f"  Path length: {calculate_path_length(graph, result.path):.2f} studs")
            
            # Print path positions
            positions = get_path_positions(graph, result.path)
            print(f"\nPath waypoints:")
            for i, pos in enumerate(positions[:10]):
                print(f"  {i}: {pos}")
            if len(positions) > 10:
                print(f"  ... and {len(positions) - 10} more")
        else:
            print("No path found!")