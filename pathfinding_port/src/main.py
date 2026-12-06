"""
Main entry point for Roblox pathfinding port.
Demonstrates the complete pipeline: load geometry -> build graph -> pathfind -> move.
"""

import sys
import time
from pathlib import Path
from typing import List, Tuple

# Add src to path
sys.path.insert(0, str(Path(__file__).parent))

from geometry import Vector3, load_all_geometry
from obstacles import ObstacleDetector, PENALTY_WEIGHTS
from graph import GridGraph, build_graph_from_roblox_data, GRID_STEP
from dijkstra import dijkstra, calculate_path_length, get_path_positions
from astar import astar, compare_algorithms, octile_heuristic
from movement import PathFollower, MovementConfig, smooth_path, create_waypoints_from_path


# Goal positions from Roblox
GOAL_POSITIONS = {
    "GoalToko": Vector3(-76.4120864868164, 0.05999999865889549, -429.97222900390625),
    "GoalTaman": Vector3(-123.63734436035156, 0.05999999865889549, -284.6278076171875),
    "GoalRumahSakit": Vector3(76.4120864868164, 0.05999999865889549, -429.97222900390625),
    "GoalRumah": Vector3(-14.306694030761719, 1.000000238418579, -184.50880432128906),
    "GoalGedung": Vector3(123.63734436035156, 0.05999999865889549, -284.6278076171875),
}


def print_header(title: str):
    print(f"\n{'='*60}")
    print(f" {title}")
    print(f"{'='*60}")


def run_pathfinding_demo():
    """Run complete pathfinding demonstration."""
    
    print_header("ROBLOX PATHFINDING PORT - DEMO")
    
    # 1. Load geometry and build graph
    print("\n[1/5] Loading geometry and building graph...")
    data_dir = Path(r"D:\unej\python_ai\pathfinding_port\data")
    graph = build_graph_from_roblox_data(data_dir)
    
    print(f"    Graph: {len(graph.nodes)} nodes, {sum(len(n.connections) for n in graph.nodes)} edges")
    print(f"    Grid step: {GRID_STEP} studs")
    
    # 2. Select start and goal
    print("\n[2/5] Selecting start and goal positions...")
    start_name = "GoalRumah"
    goal_name = "GoalToko"
    
    start_pos = GOAL_POSITIONS[start_name]
    goal_pos = GOAL_POSITIONS[goal_name]
    
    print(f"    Start: {start_name} = {start_pos.to_tuple()}")
    print(f"    Goal:  {goal_name} = {goal_pos.to_tuple()}")
    
    # 3. Find nearest nodes
    print("\n[3/5] Finding nearest graph nodes...")
    start_idx = graph.get_nearest_node(start_pos)
    goal_idx = graph.get_nearest_node(goal_pos)
    
    if start_idx is None or goal_idx is None:
        print("    ERROR: Could not find valid start/goal nodes!")
        return
    
    start_node = graph.get_node(start_idx)
    goal_node = graph.get_node(goal_idx)
    print(f"    Start node: {start_idx} at {start_node.position.to_tuple()}")
    print(f"    Goal node:  {goal_idx} at {goal_node.position.to_tuple()}")
    
    # 4. Run pathfinding algorithms
    print("\n[4/5] Running pathfinding algorithms...")
    compare_algorithms(graph, start_idx, goal_idx)
    
    # 5. Movement simulation
    print("\n[5/5] Simulating NPC movement...")
    
    # Use A* result for movement (fewer nodes explored)
    a_result = astar(graph, start_idx, goal_idx, octile_heuristic)
    
    if a_result.success:
        # Smooth path
        smooth = smooth_path(graph, a_result.path)
        print(f"    Smoothed path: {len(smooth)} waypoints (from {len(a_result.path)})")
        
        # Create waypoints
        waypoints = create_waypoints_from_path(graph, smooth)
        
        # Configure movement
        config = MovementConfig(walk_speed=16.0)
        follower = PathFollower(graph, config)
        follower.set_path(smooth)
        
        # Simulate
        pos = start_pos
        dt = 0.05  # 20 FPS
        max_steps = 5000
        
        print(f"    Simulating at {1/dt:.0f} FPS, walk_speed={config.walk_speed} studs/s")
        
        start_time = time.time()
        for step in range(max_steps):
            new_pos, state = follower.update(dt, pos)
            pos = new_pos
            
            if state.value == "ReachedGoal":
                elapsed = time.time() - start_time
                sim_time = step * dt
                print(f"    Reached goal in {step} steps ({sim_time:.1f}s simulated, {elapsed:.2f}s real)")
                print(f"    Average speed: {calculate_path_length(graph, smooth)/sim_time:.1f} studs/s")
                break
            
            if step % 200 == 0:
                print(f"    Step {step}: pos=({pos.x:.1f}, {pos.y:.1f}, {pos.z:.1f}), state={state.value}")
        else:
            print(f"    Did not reach goal within {max_steps} steps")
    else:
        print("    No path found for movement simulation!")


def run_all_goal_pairs():
    """Test pathfinding between all goal pairs."""
    print_header("TESTING ALL GOAL PAIRS")
    
    data_dir = Path(r"D:\unej\python_ai\pathfinding_port\data")
    graph = build_graph_from_roblox_data(data_dir)
    
    goal_names = list(GOAL_POSITIONS.keys())
    results = []
    
    for i, start_name in enumerate(goal_names):
        for goal_name in goal_names[i+1:]:
            start_pos = GOAL_POSITIONS[start_name]
            goal_pos = GOAL_POSITIONS[goal_name]
            
            start_idx = graph.get_nearest_node(start_pos)
            goal_idx = graph.get_nearest_node(goal_pos)
            
            if start_idx is None or goal_idx is None:
                print(f"  {start_name} -> {goal_name}: SKIPPED (invalid nodes)")
                continue
            
            # Run A*
            result = astar(graph, start_idx, goal_idx, octile_heuristic)
            
            if result.success:
                length = calculate_path_length(graph, result.path)
                results.append({
                    "start": start_name,
                    "goal": goal_name,
                    "cost": result.total_cost,
                    "length": length,
                    "nodes": len(result.path),
                    "explored": result.nodes_explored
                })
                print(f"  {start_name} -> {goal_name}: cost={result.total_cost:.1f}, "
                      f"len={length:.1f}, nodes={len(result.path)}, explored={result.nodes_explored}")
            else:
                print(f"  {start_name} -> {goal_name}: NO PATH")
    
    print(f"\n  Successful paths: {len(results)}/{len(goal_names)*(len(goal_names)-1)//2}")
    return results


def export_graph_for_inspection():
    """Export graph to JSON for external inspection."""
    print_header("EXPORTING GRAPH")
    
    data_dir = Path(r"D:\unej\python_ai\pathfinding_port\data")
    graph = build_graph_from_roblox_data(data_dir)
    graph.save_json(data_dir / "graph.json")
    
    # Also export summary
    summary = {
        "grid_step": GRID_STEP,
        "total_nodes": len(graph.nodes),
        "walkable_nodes": sum(1 for n in graph.nodes if n.is_walkable),
        "total_edges": sum(len(n.connections) for n in graph.nodes),
        "bounds_min": graph.bounds_min.to_tuple() if graph.bounds_min else None,
        "bounds_max": graph.bounds_max.to_tuple() if graph.bounds_max else None,
        "penalty_weights": {k.value: v for k, v in PENALTY_WEIGHTS.items()},
    }
    
    import json
    with open(data_dir / "graph_summary.json", "w") as f:
        json.dump(summary, f, indent=2)
    
    print(f"  Graph saved to {data_dir}/graph.json")
    print(f"  Summary saved to {data_dir}/graph_summary.json")


if __name__ == "__main__":
    import argparse
    
    parser = argparse.ArgumentParser(description="Roblox Pathfinding Port")
    parser.add_argument("--demo", action="store_true", help="Run demo")
    parser.add_argument("--all-pairs", action="store_true", help="Test all goal pairs")
    parser.add_argument("--export", action="store_true", help="Export graph")
    parser.add_argument("--test", action="store_true", help="Run tests")
    
    args = parser.parse_args()
    
    if args.demo or (not args.all_pairs and not args.export and not args.test):
        run_pathfinding_demo()
    
    if args.all_pairs:
        run_all_goal_pairs()
    
    if args.export:
        export_graph_for_inspection()
    
    if args.test:
        # Run basic tests
        print("Running tests...")
        from test_pathfinding import run_tests
        run_tests()