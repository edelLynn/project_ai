"""Tes perbandingan Dijkstra vs A* pada graf map Roblox asli."""
import contextlib
import io
import random
import sys
from pathlib import Path

SRC = Path(__file__).resolve().parent.parent / "src"
DATA = Path(__file__).resolve().parent.parent / "data"
sys.path.insert(0, str(SRC))

from astar import astar, octile_heuristic  # noqa: E402
from dijkstra import dijkstra, dijkstra_luau  # noqa: E402
from graph import build_graph_from_roblox_data  # noqa: E402

EPS = 1e-9


def load_graph():
    with contextlib.redirect_stdout(io.StringIO()):
        return build_graph_from_roblox_data(DATA)


GRAPH = load_graph()


def biaya_jalur(path):
    """Jumlahkan biaya sisi di sepanjang jalur; gagal jika ada lompatan."""
    total = 0.0
    for a, b in zip(path, path[1:]):
        assert b in GRAPH.nodes[a].connections, f"node {a} dan {b} tidak bertetangga"
        total += GRAPH.nodes[a].connections[b]
    return total


def pasangan_acak(jumlah, seed):
    rng = random.Random(seed)
    n = len(GRAPH.nodes)
    return [(rng.randrange(n), rng.randrange(n)) for _ in range(jumlah)]


def test_heuristik_octile_konsisten():
    """h(u) <= biaya(u, v) + h(v) untuk setiap sisi dan setiap tujuan."""
    for goal in GRAPH.nodes:
        for u in GRAPH.nodes:
            hu = octile_heuristic(u.position, goal.position)
            for v, cost in u.connections.items():
                hv = octile_heuristic(GRAPH.nodes[v].position, goal.position)
                assert hu <= cost + hv + EPS


def test_astar_biaya_sama_dengan_dijkstra():
    """A* harus menemukan biaya minimum yang sama dengan kedua versi Dijkstra."""
    for s, t in pasangan_acak(300, seed=7):
        d = dijkstra(GRAPH, s, t)
        dl = dijkstra_luau(GRAPH, s, t)
        a = astar(GRAPH, s, t)
        assert d.success == dl.success == a.success, f"beda sukses {s}->{t}"
        if a.success:
            assert abs(a.total_cost - d.total_cost) < EPS, f"beda biaya {s}->{t}"
            assert abs(a.total_cost - dl.total_cost) < EPS, f"beda biaya {s}->{t}"


def test_jalur_valid_dan_biaya_konsisten():
    """Jalur mulai/berakhir di titik yang benar, tidak melompat, dan total_cost = jumlah biaya sisi."""
    for s, t in pasangan_acak(300, seed=11):
        for hasil in (dijkstra(GRAPH, s, t), dijkstra_luau(GRAPH, s, t), astar(GRAPH, s, t)):
            if not hasil.success:
                continue
            assert hasil.path[0] == s and hasil.path[-1] == t
            assert abs(biaya_jalur(hasil.path) - hasil.total_cost) < 1e-6


if __name__ == "__main__":
    test_heuristik_octile_konsisten()
    print("OK: heuristik octile konsisten di semua sisi")
    test_astar_biaya_sama_dengan_dijkstra()
    print("OK: biaya A* = Dijkstra = Dijkstra Luau (300 pasangan)")
    test_jalur_valid_dan_biaya_konsisten()
    print("OK: semua jalur valid dan total_cost = jumlah biaya sisi")