"""
Tests for Roblox pathfinding port.
Verifies correctness of ported algorithms against expected behavior.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent / "src"))


def print_header(title: str):
    print(f"\n{'='*60}")
    print(f" {title}")
    print(f"{'='*60}")


from geometry import Vector3, CFrame, Part, load_all_geometry
from obstacles import ObstacleDetector, ObstacleType, PENALTY_WEIGHTS, classify_road_part
from graph import GridGraph, build_graph_from_roblox_data, GRID_STEP
from dijkstra import dijkstra, reconstruct_path, calculate_path_length
from astar import astar, octile_heuristic, euclidean_heuristic
from movement import PathFollower, MovementConfig, smooth_path


def test_vector3():
    """Test Vector3 operations."""
    print("Testing Vector3...")
    
    a = Vector3(1, 2, 3)
    b = Vector3(4, 5, 6)
    
    # Addition
    c = a + b
    assert c.to_tuple() == (5, 7, 9), f"Addition failed: {c.to_tuple()}"
    
    # Subtraction
    d = b - a
    assert d.to_tuple() == (3, 3, 3), f"Subtraction failed: {d.to_tuple()}"
    
    # Scalar multiplication
    e = a * 2
    assert e.to_tuple() == (2, 4, 6), f"Scalar mul failed: {e.to_tuple()}"
    
    # Dot product
    dot = a.dot(b)
    assert dot == 32, f"Dot product failed: {dot}"
    
    # Magnitude
    mag = Vector3(3, 4, 0).magnitude()
    assert mag == 5.0, f"Magnitude failed: {mag}"
    
    # Unit vector
    unit = Vector3(3, 4, 0).unit()
    assert abs(unit.magnitude() - 1.0) < 0.001, f"Unit vector failed: {unit.magnitude()}"
    
    print("  Vector3 tests PASSED")


def test_cframe():
    """Test CFrame transformations."""
    print("Testing CFrame...")
    
    # Identity rotation
    pos = Vector3(10, 20, 30)
    rot = [1, 0, 0, 0, 1, 0, 0, 0, 1]
    cframe = CFrame(pos, rot)
    
    local = Vector3(1, 2, 3)
    world = cframe.point_to_world_space(local)
    assert world.to_tuple() == (11, 22, 33), f"Identity transform failed: {world.to_tuple()}"
    
    # 90 degree Y rotation
    rot90 = [0, 0, 1, 0, 1, 0, -1, 0, 0]
    cframe90 = CFrame(Vector3(0, 0, 0), rot90)
    
    local = Vector3(1, 0, 0)  # Right vector
    world = cframe90.point_to_world_space(local)
    # Should become forward (0, 0, -1) in Roblox coordinates
    # Actually with this matrix: x' = 0*x + 0*y + 1*z = 0
    #                          y' = 0*x + 1*y + 0*z = 0
    #                          z' = -1*x + 0*y + 0*z = -1
    assert abs(world.x - 0) < 0.001 and abs(world.z + 1) < 0.001, f"90deg rot failed: {world.to_tuple()}"
    
    # 45 degree Y rotation
    rot45 = [0.7071068, 0, 0.7071068, 0, 1, 0, -0.7071068, 0, 0.7071068]
    cframe45 = CFrame(Vector3(0, 0, 0), rot45)
    
    local = Vector3(1, 0, 0)  # Right vector
    world = cframe45.point_to_world_space(local)
    # 45° Y: right becomes (cos45, 0, -sin45) ≈ (0.707, 0, -0.707)
    assert abs(world.x - 0.7071068) < 0.001 and abs(world.z + 0.7071068) < 0.001, f"45deg rot failed: {world.to_tuple()}"
    
    # Getters expose the matrix columns: Roblox Right, Up, and Look bases.
    right = cframe45.get_right_vector()
    up = cframe45.get_up_vector()
    look = cframe45.get_look_vector()
    assert abs(right.x - 0.7071068) < 0.001 and abs(right.z + 0.7071068) < 0.001, f"Right vector failed: {right.to_tuple()}"
    assert abs(up.y - 1.0) < 0.001, f"Up vector failed: {up.to_tuple()}"
    assert abs(look.x - 0.7071068) < 0.001 and abs(look.z - 0.7071068) < 0.001, f"Look vector failed: {look.to_tuple()}"
    assert cframe90.vector_to_world_space(Vector3(1, 0, 0)).to_tuple() == (0, 0, -1)
    assert cframe90.point_to_object_space(Vector3(0, 0, -1)).to_tuple() == (1, 0, 0)
    
    print("  CFrame tests PASSED")


def test_rotated_part_bounding_box():
    """Test bounding box of rotated part matches Roblox behavior."""
    print("Testing rotated part bounding box...")
    
    # 45° Y rotation, size 16x1x168.8 (like Jalan1)
    rot45 = [0.7071068, 0, 0.7071068, 0, 1, 0, -0.7071068, 0, 0.7071068]
    cframe = CFrame(Vector3(-66.075, 0.5, -236.278), rot45)
    part = Part("Jalan1", cframe, Vector3(16, 1, 168.824))
    
    min_v, max_v = part.get_bounding_box()
    
    # Projected extents from rotation matrix columns × half-size (Roblox AABB)
    # extent_x = |r[0]|*hx + |r[1]|*hy + |r[2]|*hz
    # extent_y = |r[3]|*hx + |r[4]|*hy + |r[5]|*hz
    # extent_z = |r[6]|*hx + |r[7]|*hy + |r[8]|*hz
    hx, hy, hz = 8.0, 0.5, 84.412
    r = rot45
    extent_x = abs(r[0])*hx + abs(r[1])*hy + abs(r[2])*hz
    extent_y = abs(r[3])*hx + abs(r[4])*hy + abs(r[5])*hz
    extent_z = abs(r[6])*hx + abs(r[7])*hy + abs(r[8])*hz
    
    assert abs(min_v.x - (-66.075 - extent_x)) < 0.01, f"X min failed: {min_v.x} vs {-66.075 - extent_x}"
    assert abs(max_v.x - (-66.075 + extent_x)) < 0.01, f"X max failed: {max_v.x} vs {-66.075 + extent_x}"
    assert abs(min_v.y - (0.5 - extent_y)) < 0.01, f"Y min failed: {min_v.y} vs {0.5 - extent_y}"
    assert abs(max_v.y - (0.5 + extent_y)) < 0.01, f"Y max failed: {max_v.y} vs {0.5 + extent_y}"
    assert abs(min_v.z - (-236.278 - extent_z)) < 0.01, f"Z min failed: {min_v.z} vs {-236.278 - extent_z}"
    assert abs(max_v.z - (-236.278 + extent_z)) < 0.01, f"Z max failed: {max_v.z} vs {-236.278 + extent_z}"
    
    # contains_point should work with rotated part
    assert part.contains_point(Vector3(-66.075, 0.5, -236.278)) == True
    assert part.contains_point(Vector3(-66.075 + 100, 0.5, -236.278)) == False  # outside
    
    print("  Rotated part bounding box tests PASSED")


def test_part_bounding_box():
    """Test Part bounding box calculations."""
    print("Testing Part bounding box...")
    
    # Create a simple part
    cframe = CFrame(Vector3(0, 0, 0), [1, 0, 0, 0, 1, 0, 0, 0, 1])
    part = Part("TestPart", cframe, Vector3(10, 5, 20))
    
    min_v, max_v = part.get_bounding_box()
    assert min_v.to_tuple() == (-5, -2.5, -10), f"Min failed: {min_v.to_tuple()}"
    assert max_v.to_tuple() == (5, 2.5, 10), f"Max failed: {max_v.to_tuple()}"
    
    # Test contains_point
    assert part.contains_point(Vector3(0, 0, 0)) == True
    assert part.contains_point(Vector3(5, 0, 0)) == True  # on boundary
    assert part.contains_point(Vector3(6, 0, 0)) == False
    
    print("  Part bounding box tests PASSED")


def test_obstacle_classification():
    """Test obstacle classification and penalties."""
    print("Testing obstacle classification...")
    
    # Load geometry
    data_dir = Path(r"D:\unej\python_ai\pathfinding_port\data")
    geometry = load_all_geometry(data_dir)
    
    # Test Kayu
    kayu_part = geometry["kayu"][0]
    assert "kayu" in kayu_part.name.lower()
    
    # Test extra edge penalties applied by Luau scanEdge.
    assert PENALTY_WEIGHTS[ObstacleType.KAYU] == 20
    assert PENALTY_WEIGHTS[ObstacleType.ZONA_MERAH] == 30
    assert PENALTY_WEIGHTS[ObstacleType.TEMBOK] == float('inf')
    assert PENALTY_WEIGHTS[ObstacleType.TEMBOK_TEBAL] == float('inf')
    # Jalan and Lapangan do not add an extra edge penalty.
    
    # Test road classification
    for road in geometry["roads"]:
        if "lapangan" in road.name.lower():
            assert classify_road_part(road) == ObstacleType.LAPANGAN
        else:
            assert classify_road_part(road) == ObstacleType.JALAN
    
    print("  Obstacle classification tests PASSED")


def test_obstacle_detector():
    """Test obstacle detection at points."""
    print("Testing obstacle detector...")
    
    data_dir = Path(r"D:\unej\python_ai\pathfinding_port\data")
    geometry = load_all_geometry(data_dir)
    
    all_obstacles = geometry["kayu"] + geometry["zona_merah"] + geometry["tembok"] + geometry["tembok_tebal"]
    detector = ObstacleDetector(all_obstacles, grid_step=GRID_STEP)
    
    # Test point inside first Kayu
    kayu = geometry["kayu"][0]
    center = kayu.cframe.position
    info = detector.get_obstacle_at_point(center)
    assert info is not None, "Should detect Kayu at its center"
    assert info.obstacle_type == ObstacleType.KAYU
    assert info.penalty == 20
    
    # Test point inside Tembok
    tembok = geometry["tembok"][0]
    center = tembok.cframe.position
    info = detector.get_obstacle_at_point(center)
    assert info is not None, "Should detect Tembok at its center"
    assert info.obstacle_type == ObstacleType.TEMBOK
    assert info.is_impassable == True
    
    # Test point in empty space
    empty = Vector3(0, 0, 0)
    info = detector.get_obstacle_at_point(empty)
    # May or may not detect depending on actual map
    
    print("  Obstacle detector tests PASSED")


def test_luau_grid_coordinates_are_aligned_to_grid_step():
    """Luau starts sampling at floor(min / GRID_STEP) * GRID_STEP."""
    import math
    data_dir = Path(r"D:\unej\python_ai\pathfinding_port\data")
    graph = build_graph_from_roblox_data(data_dir)
    assert graph.grid_origin_x == math.floor(graph.bounds_min.x / GRID_STEP) * GRID_STEP
    assert graph.grid_origin_z == math.floor(graph.bounds_min.z / GRID_STEP) * GRID_STEP
    for node in graph.nodes:
        assert math.isclose(node.position.x / GRID_STEP, round(node.position.x / GRID_STEP), abs_tol=1e-8)
        assert math.isclose(node.position.z / GRID_STEP, round(node.position.z / GRID_STEP), abs_tol=1e-8)


def test_graph_building():
    """Test graph building from road parts."""
    print("Testing graph building...")
    
    data_dir = Path(r"D:\unej\python_ai\pathfinding_port\data")
    graph = build_graph_from_roblox_data(data_dir)
    
    assert len(graph.nodes) > 0, "Should create nodes"
    assert graph.bounds_min is not None
    assert graph.bounds_max is not None
    assert graph.grid_step == GRID_STEP
    
    # Check graph has walkable nodes, connections, and positive finite edge costs
    walkable_nodes = sum(1 for node in graph.nodes if node.is_walkable)
    connected_nodes = sum(1 for node in graph.nodes if node.connections)
    assert walkable_nodes > 0, "Should have walkable nodes"
    assert connected_nodes > 0, "Should have connected nodes"

    for node in graph.nodes:
        for neighbor_idx, cost in node.connections.items():
            assert cost > 0 and cost != float('inf'), f"Edge cost must be positive finite: {cost}"
        if node.road_part:
            assert node.road_part.name in ["Jalan1", "Jalan2", "Jalan3", "Jalan4", "Jalan5", 
                                            "Jalan6", "Jalan7", "Jalan8", "Jalan9",
                                            "GoalToko", "GoalTaman", "GoalRumahSakit", "GoalRumah", "GoalGedung"]

    print(f"  Graph: {len(graph.nodes)} nodes, {sum(len(n.connections) for n in graph.nodes)} edges")
    print("  Graph building tests PASSED")


def test_dijkstra():
    """Test Dijkstra algorithm."""
    print("Testing Dijkstra...")
    
    data_dir = Path(r"D:\unej\python_ai\pathfinding_port\data")
    graph = build_graph_from_roblox_data(data_dir)
    
    # Test with known positions
    start_pos = Vector3(-14.3, 1.0, -184.5)  # GoalRumah
    goal_pos = Vector3(-76.4, 0.06, -429.97)  # GoalToko
    
    start_idx = graph.get_nearest_node(start_pos)
    goal_idx = graph.get_nearest_node(goal_pos)
    
    assert start_idx is not None
    assert goal_idx is not None
    
    result = dijkstra(graph, start_idx, goal_idx)
    
    assert result.success, "Should find path between goals"
    assert len(result.path) >= 2, "Path should have at least start and goal"
    assert result.path[0] == start_idx, "Path should start at start_idx"
    assert result.path[-1] == goal_idx, "Path should end at goal_idx"
    assert result.total_cost > 0, "Cost should be positive"
    assert result.nodes_explored > 0, "Should explore nodes"
    
    # Verify path continuity
    for i in range(len(result.path) - 1):
        a = result.path[i]
        b = result.path[i + 1]
        node_a = graph.get_node(a)
        node_b = graph.get_node(b)
        assert b in node_a.connections, f"Path discontinuity: {a} -> {b}"
    
    print(f"  Dijkstra: path_len={len(result.path)}, cost={result.total_cost:.1f}, explored={result.nodes_explored}")
    print("  Dijkstra tests PASSED")


def test_astar():
    """Test A* algorithm."""
    print("Testing A*...")
    
    data_dir = Path(r"D:\unej\python_ai\pathfinding_port\data")
    graph = build_graph_from_roblox_data(data_dir)
    
    start_pos = Vector3(-14.3, 1.0, -184.5)
    goal_pos = Vector3(-76.4, 0.06, -429.97)
    
    start_idx = graph.get_nearest_node(start_pos)
    goal_idx = graph.get_nearest_node(goal_pos)
    
    # Test with octile heuristic
    result = astar(graph, start_idx, goal_idx, octile_heuristic)
    
    assert result.success, "A* should find path"
    assert result.total_cost > 0
    
    # Compare with Dijkstra
    from dijkstra import dijkstra
    d_result = dijkstra(graph, start_idx, goal_idx)
    
    # A* should find optimal path (same cost as Dijkstra)
    cost_diff = abs(result.total_cost - d_result.total_cost)
    assert cost_diff < 0.01, f"A* cost {result.total_cost} != Dijkstra cost {d_result.total_cost}"
    
    # A* should explore fewer or equal nodes
    assert result.nodes_explored <= d_result.nodes_explored, \
        f"A* explored more nodes ({result.nodes_explored}) than Dijkstra ({d_result.nodes_explored})"
    
    print(f"  A*: cost={result.total_cost:.1f}, explored={result.nodes_explored}")
    print(f"  Dijkstra: cost={d_result.total_cost:.1f}, explored={d_result.nodes_explored}")
    print("  A* tests PASSED")


def test_heuristics():
    """Test heuristic functions."""
    print("Testing heuristics...")
    
    a = Vector3(0, 0, 0)
    b = Vector3(10, 0, 10)
    
    # Octile: max(10, 10) + (sqrt(2)-1)*min(10, 10) = 10 + 0.414*10 = 14.14
    oct = octile_heuristic(a, b)
    expected = 10 + (1.41421356 - 1) * 10
    assert abs(oct - expected) < 0.01, f"Octile failed: {oct} vs {expected}"
    
    # Euclidean: sqrt(10^2 + 10^2) = 14.14
    euc = euclidean_heuristic(a, b)
    expected = (200 ** 0.5)
    assert abs(euc - expected) < 0.01, f"Euclidean failed: {euc} vs {expected}"
    
    # Octile should be >= Euclidean for grid (admissible)
    # Actually for 8-way, octile is the exact distance, euclidean is lower
    # Both are admissible
    
    print("  Heuristic tests PASSED")


def test_path_smoothing():
    """Test path smoothing."""
    print("Testing path smoothing...")
    
    data_dir = Path(r"D:\unej\python_ai\pathfinding_port\data")
    graph = build_graph_from_roblox_data(data_dir)
    
    start_pos = Vector3(-14.3, 1.0, -184.5)
    goal_pos = Vector3(-76.4, 0.06, -429.97)
    
    start_idx = graph.get_nearest_node(start_pos)
    goal_idx = graph.get_nearest_node(goal_pos)
    
    from dijkstra import dijkstra
    result = dijkstra(graph, start_idx, goal_idx)
    
    smooth = smooth_path(graph, result.path)
    
    # Verify start/goal preserved
    assert smooth[0] == result.path[0], "Start should be preserved"
    assert smooth[-1] == result.path[-1], "Goal should be preserved"
    
    # Verify smoothed path is valid: each consecutive pair must be connected
    for i in range(len(smooth) - 1):
        a = smooth[i]
        b = smooth[i + 1]
        node_a = graph.get_node(a)
        assert b in node_a.connections, f"Smoothed path discontinuity: {a} -> {b}"
    
    # Verify path cost is preserved (should be similar to original)
    from dijkstra import calculate_path_length
    original_cost = calculate_path_length(graph, result.path)
    smooth_cost = calculate_path_length(graph, smooth)
    # Cost should be similar (smoothing shouldn't increase cost significantly)
    cost_ratio = smooth_cost / original_cost if original_cost > 0 else 1.0
    assert 0.8 <= cost_ratio <= 1.2, f"Cost ratio {cost_ratio} too different from 1.0"
    
    print(f"  Original: {len(result.path)} nodes, cost={original_cost:.1f}")
    print(f"  Smoothed: {len(smooth)} nodes, cost={smooth_cost:.1f}, ratio={cost_ratio:.2f}")
    print("  Path smoothing tests PASSED")


def test_movement():
    """Test movement simulation."""
    print("Testing movement...")
    
    data_dir = Path(r"D:\unej\python_ai\pathfinding_port\data")
    graph = build_graph_from_roblox_data(data_dir)
    
    start_pos = Vector3(-14.3, 1.0, -184.5)
    goal_pos = Vector3(-76.4, 0.06, -429.97)
    
    start_idx = graph.get_nearest_node(start_pos)
    goal_idx = graph.get_nearest_node(goal_pos)
    
    from dijkstra import dijkstra
    result = dijkstra(graph, start_idx, goal_idx)
    
    smooth = smooth_path(graph, result.path)
    config = MovementConfig(walk_speed=16.0)
    follower = PathFollower(graph, config)
    follower.set_path(smooth)
    
    # Simulate a few steps
    pos = start_pos
    dt = 0.1
    
    for _ in range(10):
        new_pos, state = follower.update(dt, pos)
        pos = new_pos
        assert state in [MovementConfig.__annotations__['walk_speed'].__class__.__name__] or state.value in ["Moving", "Idle", "ReachedGoal", "Waiting", "DestroyingObstacle", "Stuck"]
    
    assert follower.current_waypoint_index > 0 or follower.state.value == "ReachedGoal"
    
    print("  Movement tests PASSED")


def run_tests():
    """Run all tests."""
    print_header("RUNNING TESTS")
    
    test_vector3()
    test_cframe()
    test_part_bounding_box()
    test_obstacle_classification()
    test_obstacle_detector()
    test_graph_building()
    test_dijkstra()
    test_astar()
    test_heuristics()
    test_path_smoothing()
    test_movement()
    
    print_header("ALL TESTS PASSED ✓")


if __name__ == "__main__":
    run_tests()