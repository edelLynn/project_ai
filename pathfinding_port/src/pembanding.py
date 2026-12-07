"""
Algoritma pembanding tambahan: BFS dan Greedy Best-First.

Keduanya dijalankan pada graf yang sama dengan Dijkstra dan A*, tetapi
TIDAK menjamin jalur dengan biaya minimum:
- BFS menganggap setiap langkah sama (mengabaikan jarak dan penalti).
- Greedy hanya melihat perkiraan jarak ke tujuan h(n), tanpa g(n).
total_cost tetap dihitung dengan biaya sisi asli agar bisa dibandingkan.
"""
import heapq
from collections import deque
from dataclasses import dataclass
from itertools import count
from typing import List

from astar import octile_heuristic
from graph import GridGraph


@dataclass
class HasilPencarian:
    path: List[int]
    total_cost: float
    nodes_explored: int
    success: bool


def _susun_hasil(graph: GridGraph, previous: dict, goal_idx: int, nodes_explored: int) -> HasilPencarian:
    path = []
    current = goal_idx
    while current is not None:
        path.append(current)
        current = previous[current]
    path.reverse()
    biaya = sum(graph.nodes[a].connections[b] for a, b in zip(path, path[1:]))
    return HasilPencarian(path, biaya, nodes_explored, True)


def bfs(graph: GridGraph, start_idx: int, goal_idx: int) -> HasilPencarian:
    """Breadth-First Search: menyebar selapis demi selapis (jumlah langkah)."""
    previous = {start_idx: None}
    antrean = deque([start_idx])
    nodes_explored = 0
    while antrean:
        current = antrean.popleft()
        nodes_explored += 1
        if current == goal_idx:
            return _susun_hasil(graph, previous, goal_idx, nodes_explored)
        for neighbor in graph.nodes[current].connections:
            if neighbor not in previous:
                previous[neighbor] = current
                antrean.append(neighbor)
    return HasilPencarian([], float("inf"), nodes_explored, False)


def greedy_best_first(graph: GridGraph, start_idx: int, goal_idx: int) -> HasilPencarian:
    """Greedy Best-First: selalu memilih node dengan h(n) terkecil (octile)."""
    goal_pos = graph.nodes[goal_idx].position
    previous = {start_idx: None}
    urutan = count()
    pq = [(0.0, next(urutan), start_idx)]
    closed = set()
    nodes_explored = 0
    while pq:
        _, _, current = heapq.heappop(pq)
        if current in closed:
            continue
        closed.add(current)
        nodes_explored += 1
        if current == goal_idx:
            return _susun_hasil(graph, previous, goal_idx, nodes_explored)
        for neighbor in graph.nodes[current].connections:
            if neighbor not in previous:
                previous[neighbor] = current
                h = octile_heuristic(graph.nodes[neighbor].position, goal_pos)
                heapq.heappush(pq, (h, next(urutan), neighbor))
    return HasilPencarian([], float("inf"), nodes_explored, False)