"""
Movement module for Roblox pathfinding port.
Handles NPC movement along waypoints, mirrors Humanoid:MoveTo logic from humanoid_script.txt.
"""

import math
import time
from dataclasses import dataclass
from typing import List, Optional, Tuple, Callable
from enum import Enum

from geometry import Vector3
from graph import GridGraph, GridNode


class MovementState(Enum):
    """NPC movement states."""
    IDLE = "Idle"
    MOVING = "Moving"
    WAITING = "Waiting"
    DESTROYING_OBSTACLE = "DestroyingObstacle"
    REACHED_GOAL = "ReachedGoal"
    STUCK = "Stuck"


@dataclass
class Waypoint:
    """A waypoint in the path."""
    position: Vector3
    node_index: int
    action: str = "Walk"  # Walk, Wait, DestroyKayu


@dataclass
class MovementConfig:
    """Configuration for NPC movement (mirrors Roblox Humanoid properties)."""
    walk_speed: float = 16.0          # studs/second
    max_slope_angle: float = 89.0     # degrees
    jump_power: float = 50.0
    auto_rotate: bool = True
    # Kayu destruction (from humanoid_script.txt)
    kayu_detection_range: float = 15.0
    kayu_destroy_wait: float = 1.5    # seconds to wait before destroying
    raycast_distance: float = 30.0    # Raycast distance for Kayu detection


class PathFollower:
    """Follows a path of waypoints, mirrors the movement loop from humanoid_script.txt."""
    
    def __init__(self, graph: GridGraph, config: MovementConfig = None):
        self.graph = graph
        self.config = config or MovementConfig()
        self.current_waypoint_index = 0
        self.waypoints: List[Waypoint] = []
        self.state = MovementState.IDLE
        self.position = Vector3(0, 0, 0)
        self.on_waypoint_reached: Optional[Callable[[Waypoint], None]] = None
        self.on_state_change: Optional[Callable[[MovementState], None]] = None
        self.on_kayu_detected: Optional[Callable[[Vector3], bool]] = None  # Returns True if destroyed
        
    def set_path(self, node_path: List[int]):
        """Set path from node indices."""
        self.waypoints = []
        for idx in node_path:
            node = self.graph.get_node(idx)
            if node:
                self.waypoints.append(Waypoint(
                    position=node.position,
                    node_index=idx,
                    action="Walk"
                ))
        self.current_waypoint_index = 0
        self.state = MovementState.MOVING if self.waypoints else MovementState.IDLE
        self._notify_state_change()
    
    def _notify_state_change(self):
        if self.on_state_change:
            self.on_state_change(self.state)
    
    def _notify_waypoint_reached(self, waypoint: Waypoint):
        if self.on_waypoint_reached:
            self.on_waypoint_reached(waypoint)
    
    def update(self, dt: float, current_position: Vector3) -> Tuple[Vector3, MovementState]:
        """
        Update movement for one frame.
        Returns (target_position, state).
        """
        self.position = current_position
        
        if self.state == MovementState.IDLE or not self.waypoints:
            return current_position, self.state
        
        if self.current_waypoint_index >= len(self.waypoints):
            self.state = MovementState.REACHED_GOAL
            self._notify_state_change()
            return current_position, self.state
        
        current_wp = self.waypoints[self.current_waypoint_index]
        
        # Check for Kayu obstacle ahead (mirrors Raycast logic from humanoid_script.txt)
        if self._check_kayu_ahead(current_position, current_wp.position):
            self.state = MovementState.DESTROYING_OBSTACLE
            self._notify_state_change()
            # In real implementation, would trigger destruction
            # For now, just wait
            return current_position, self.state
        
        # Move towards waypoint
        direction = current_wp.position - current_position
        distance = direction.magnitude()
        
        # Check if reached waypoint (within threshold)
        threshold = self.config.walk_speed * dt * 2  # generous threshold
        if distance <= threshold:
            # Reached waypoint
            self._notify_waypoint_reached(current_wp)
            self.current_waypoint_index += 1
            
            if self.current_waypoint_index >= len(self.waypoints):
                self.state = MovementState.REACHED_GOAL
                self._notify_state_change()
            
            return current_wp.position, self.state
        
        # Move towards waypoint
        move_step = min(self.config.walk_speed * dt, distance)
        move_dir = direction.unit()
        new_position = current_position + move_dir * move_step
        
        return new_position, self.state
    
    def _check_kayu_ahead(self, from_pos: Vector3, to_pos: Vector3) -> bool:
        """Check for Kayu obstacle along path (mirrors Raycast from humanoid_script.txt)."""
        if not self.on_kayu_detected:
            return False
        
        # Raycast from current position towards next waypoint
        direction = (to_pos - from_pos).unit()
        # In real implementation, would raycast against Kayu parts
        # For now, delegate to callback
        ray_end = from_pos + direction * self.config.raycast_distance
        return self.on_kayu_detected(ray_end)
    
    def handle_kayu_destruction(self, kayu_position: Vector3) -> bool:
        """Handle Kayu destruction (mirrors the Wait(1.5) + Destroy() logic)."""
        self.state = MovementState.DESTROYING_OBSTACLE
        self._notify_state_change()
        
        # Wait for destruction animation
        time.sleep(self.config.kayu_destroy_wait)
        
        # In real implementation, would call Destroy() on the part
        # For simulation, just continue
        self.state = MovementState.MOVING
        self._notify_state_change()
        return True


def create_waypoints_from_path(graph: GridGraph, node_path: List[int]) -> List[Waypoint]:
    """Create waypoints from node path."""
    waypoints = []
    for idx in node_path:
        node = graph.get_node(idx)
        if node:
            waypoints.append(Waypoint(
                position=node.position,
                node_index=idx,
                action="Walk"
            ))
    return waypoints


def smooth_path(graph: GridGraph, node_path: List[int]) -> List[int]:
    """Return the graph-valid path unchanged.

    The Luau source follows every computed waypoint. Removing collinear nodes
    would require a collision check for each replacement edge; without it the
    resulting path can jump across non-adjacent grid cells.
    """
    return list(node_path)  # ponytail: add line-of-sight collision checks before smoothing.


if __name__ == "__main__":
    from pathlib import Path
    from graph import build_graph_from_roblox_data
    from dijkstra import dijkstra
    from geometry import Vector3
    
    data_dir = Path(r"D:\unej\python_ai\pathfinding_port\data")
    graph = build_graph_from_roblox_data(data_dir)
    
    # Test path
    start_pos = Vector3(-14.3, 1.0, -184.5)  # GoalRumah
    goal_pos = Vector3(-76.4, 0.06, -429.97)  # GoalToko
    
    start_idx = graph.get_nearest_node(start_pos)
    goal_idx = graph.get_nearest_node(goal_pos)
    
    if start_idx is not None and goal_idx is not None:
        result = dijkstra(graph, start_idx, goal_idx)
        
        if result.success:
            # Smooth path
            smooth = smooth_path(graph, result.path)
            print(f"Original path: {len(result.path)} nodes")
            print(f"Smoothed path: {len(smooth)} nodes")
            
            # Create waypoints
            waypoints = create_waypoints_from_path(graph, smooth)
            print(f"Waypoints: {len(waypoints)}")
            
            # Test movement
            config = MovementConfig(walk_speed=16.0)
            follower = PathFollower(graph, config)
            follower.set_path(smooth)
            
            # Simulate movement
            pos = start_pos
            dt = 0.1  # 10 FPS simulation
            max_steps = 1000
            
            for step in range(max_steps):
                new_pos, state = follower.update(dt, pos)
                pos = new_pos
                
                if state == MovementState.REACHED_GOAL:
                    print(f"Reached goal in {step} steps ({step*dt:.1f}s)")
                    break
                
                if step % 50 == 0:
                    print(f"  Step {step}: pos={pos.to_tuple()}, state={state.value}")