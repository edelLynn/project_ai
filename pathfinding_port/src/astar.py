"""
A* algorithm implementation for Roblox pathfinding port.
Comparison algorithm using the same graph and edge weights as Dijkstra.
Uses octile heuristic for 8-way grid movement.
"""

import math
import heapq
from typing import Dict, List, Optional, Tuple, Set
from dataclasses import dataclass, field

from graph import GridGraph, GridNode
from geometry import Vector3


@dataclass
class AStarResult:
    """Result of A* pathfinding."""
    path: List[int]           # Node indices from start to goal
    total_cost: float         # Actual path cost (g-score at goal)
    nodes_explored: int
    g_scores: Dict[int, float]
    f_scores: Dict[int, float]
    previous: Dict[int, Optional[int]]
    success: bool


def octile_heuristic(a: Vector3, b: Vector3) -> float:
    """
    Heuristik octile untuk grid 8 arah, dalam satuan stud (bidang XZ).

    h = max(dx, dz) + (sqrt(2) - 1) * min(dx, dz)

    Admissible dan konsisten: biaya setiap sisi = jarak 3D + penalti (>= 0),
    sehingga selalu >= jarak datar langkahnya. Jadi h tidak pernah melebihi
    biaya jalur sebenarnya, dan A* menjamin jalur dengan biaya minimum.
    """
    dx = abs(a.x - b.x)
    dz = abs(a.z - b.z)
    return max(dx, dz) + (math.sqrt(2) - 1) * min(dx, dz)


def euclidean_heuristic(a: Vector3, b: Vector3) -> float:
    """Simple Euclidean distance heuristic (admissible for any graph)."""
    return (a - b).magnitude()


def astar(graph: GridGraph, start_idx: int, goal_idx: int, 
          heuristic_func=None) -> AStarResult:
    """
    A* algorithm implementation.
    
    Uses the same graph structure as Dijkstra but with heuristic guidance.
    - g_score: actual cost from start
    - f_score: g_score + heuristic estimate to goal
    - Priority queue ordered by f_score
    """
    
    if heuristic_func is None:
        heuristic_func = octile_heuristic
    
    # Validate indices
    if start_idx < 0 or start_idx >= len(graph.nodes):
        return AStarResult([], 0, 0, {}, {}, {}, False)
    if goal_idx < 0 or goal_idx >= len(graph.nodes):
        return AStarResult([], 0, 0, {}, {}, {}, False)
    
    start_node = graph.get_node(start_idx)
    goal_node = graph.get_node(goal_idx)
    
    if not start_node or not start_node.is_walkable:
        return AStarResult([], 0, 0, {}, {}, {}, False)
    if not goal_node or not goal_node.is_walkable:
        return AStarResult([], 0, 0, {}, {}, {}, False)
    
    # Initialize
    g_scores: Dict[int, float] = {start_idx: 0.0}
    f_scores: Dict[int, float] = {start_idx: heuristic_func(start_node.position, goal_node.position)}
    previous: Dict[int, Optional[int]] = {start_idx: None}
    visited: Set[int] = set()
    nodes_explored = 0
    
    # Priority queue: (f_score, g_score, node_index)
    # Using g_score as tiebreaker for consistent ordering
    pq: List[Tuple[float, float, int]] = [(f_scores[start_idx], 0.0, start_idx)]
    
    while pq:
        current_f, current_g, current_idx = heapq.heappop(pq)
        
        # Skip if already visited
        if current_idx in visited:
            continue
        
        # Skip if we found a better path already
        if current_g > g_scores.get(current_idx, float('inf')):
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
            
            tentative_g = current_g + edge_cost
            
            # Relaxation step
            if tentative_g < g_scores.get(neighbor_idx, float('inf')):
                previous[neighbor_idx] = current_idx
                g_scores[neighbor_idx] = tentative_g
                f_score = tentative_g + heuristic_func(neighbor_node.position, goal_node.position)
                f_scores[neighbor_idx] = f_score
                heapq.heappush(pq, (f_score, tentative_g, neighbor_idx))
    
    # Reconstruct path
    path = []
    if goal_idx in g_scores:
        current = goal_idx
        while current is not None:
            path.append(current)
            current = previous.get(current)
        path.reverse()
        
        return AStarResult(
            path=path,
            total_cost=g_scores[goal_idx],
            nodes_explored=nodes_explored,
            g_scores=g_scores,
            f_scores=f_scores,
            previous=previous,
            success=True
        )
    else:
        return AStarResult(
            path=[],
            total_cost=float('inf'),
            nodes_explored=nodes_explored,
            g_scores=g_scores,
            f_scores=f_scores,
            previous=previous,
            success=False
        )


def compare_algorithms(graph: GridGraph, start_idx: int, goal_idx: int):
    """Run both Dijkstra and A* and compare results."""
    from dijkstra import dijkstra, calculate_path_length, get_path_positions
    
    print(f"\n{'='*60}")
    print(f"Comparing Dijkstra vs A*")
    print(f"{'='*60}")
    
    # Run Dijkstra
    d_result = dijkstra(graph, start_idx, goal_idx)
    
    # Run A* with octile heuristic
    a_result = astar(graph, start_idx, goal_idx, octile_heuristic)
    
    # Run A* with euclidean heuristic
    a_result_euclid = astar(graph, start_idx, goal_idx, euclidean_heuristic)
    
    print(f"\n--- Dijkstra ---")
    if d_result.success:
        print(f"  Path nodes: {len(d_result.path)}")
        print(f"  Total cost: {d_result.total_cost:.2f}")
        print(f"  Path length: {calculate_path_length(graph, d_result.path):.2f}")
        print(f"  Nodes explored: {d_result.nodes_explored}")
    else:
        print(f"  No path found")
    
    print(f"\n--- A* (Octile) ---")
    if a_result.success:
        print(f"  Path nodes: {len(a_result.path)}")
        print(f"  Total cost: {a_result.total_cost:.2f}")
        print(f"  Path length: {calculate_path_length(graph, a_result.path):.2f}")
        print(f"  Nodes explored: {a_result.nodes_explored}")
    else:
        print(f"  No path found")
    
    print(f"\n--- A* (Euclidean) ---")
    if a_result_euclid.success:
        print(f"  Path nodes: {len(a_result_euclid.path)}")
        print(f"  Total cost: {a_result_euclid.total_cost:.2f}")
        print(f"  Path length: {calculate_path_length(graph, a_result_euclid.path):.2f}")
        print(f"  Nodes explored: {a_result_euclid.nodes_explored}")
    else:
        print(f"  No path found")
    
    # Compare
    if d_result.success and a_result.success:
        cost_diff = abs(d_result.total_cost - a_result.total_cost)
        explored_diff = d_result.nodes_explored - a_result.nodes_explored
        print(f"\n--- Comparison ---")
        print(f"  Cost difference: {cost_diff:.6f} (should be 0 for optimal)")
        print(f"  Nodes explored saved: {explored_diff} ({100*explored_diff/max(1,d_result.nodes_explored):.1f}% reduction)")
        
        # Check if paths are equivalent
        if d_result.path == a_result.path:
            print(f"  Paths identical: YES")
        else:
            print(f"  Paths identical: NO (wajar jika Cost difference = 0: ada lebih dari satu rute termurah)")
            print(f"    Dijkstra path: {d_result.path[:10]}...")
            print(f"    A* path:       {a_result.path[:10]}...")
    
    return d_result, a_result, a_result_euclid


if __name__ == "__main__":
    from pathlib import Path
    from graph import build_graph_from_roblox_data
    from geometry import Vector3
    
    data_dir = Path(__file__).resolve().parent.parent / "data"
    graph = build_graph_from_roblox_data(data_dir)
    
    # Test: GoalRumah to GoalToko
    start_pos = Vector3(-14.3, 1.0, -184.5)  # GoalRumah
    goal_pos = Vector3(-76.4, 0.06, -429.97)  # GoalToko
    
    start_idx = graph.get_nearest_node(start_pos)
    goal_idx = graph.get_nearest_node(goal_pos)
    
    print(f"Start node: {start_idx}")
    print(f"Goal node: {goal_idx}")
    
    if start_idx is not None and goal_idx is not None:
        compare_algorithms(graph, start_idx, goal_idx)