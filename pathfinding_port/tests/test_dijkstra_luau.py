"""Cek: dijkstra_luau (port Luau) dan dijkstra (heapq) memberi hasil yang sama."""
import contextlib
import io
import random
import sys
from pathlib import Path

SRC = Path(__file__).resolve().parent.parent / "src"
DATA = Path(__file__).resolve().parent.parent / "data"
sys.path.insert(0, str(SRC))

from dijkstra import dijkstra, dijkstra_luau  # noqa: E402
from graph import build_graph_from_roblox_data  # noqa: E402


def load_graph():
    with contextlib.redirect_stdout(io.StringIO()):   # sembunyikan print saat membangun graf
        return build_graph_from_roblox_data(DATA)


def test_dijkstra_luau_sama_dengan_heapq():
    graph = load_graph()
    n = len(graph.nodes)
    rng = random.Random(42)
    for _ in range(200):
        s, t = rng.randrange(n), rng.randrange(n)
        a = dijkstra(graph, s, t)
        b = dijkstra_luau(graph, s, t)
        assert a.success == b.success, f"beda sukses untuk {s}->{t}"
        if a.success:
            assert abs(a.total_cost - b.total_cost) < 1e-9, f"beda biaya untuk {s}->{t}"


if __name__ == "__main__":
    test_dijkstra_luau_sama_dengan_heapq()
    print("OK: dijkstra_luau dan dijkstra memberi biaya yang sama (200 pasangan)")