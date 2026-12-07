"""
Benchmark Dijkstra vs A* pada graf map Roblox ASLI (PetaSegilima).

Graf dibangun dari data/*.json (ekspor geometri Roblox) dengan aturan yang
sama seperti dijkstra_script.txt. Hasil ini TERPISAH dari benchmark peta
sintetis 40x40 (astar_proto.py / hasil_benchmark.md).

Jalankan dari folder pathfinding_port:
    python benchmark_roblox.py
Hasil ditulis ke hasil_benchmark_roblox.md.
"""
import contextlib
import io
import random
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "src"))

from astar import astar  # noqa: E402
from dijkstra import calculate_path_length, dijkstra, dijkstra_luau  # noqa: E402
from graph import build_graph_from_roblox_data  # noqa: E402
from pembanding import bfs, greedy_best_first  # noqa: E402S

SEED = 7
JUMLAH_PASANGAN = 30
ULANG = 3  # tiap pencarian diulang, waktu minimum yang dicatat

ALGORITMA = [
    ("Dijkstra Luau (port, O(V^2))", dijkstra_luau),
    ("Dijkstra (heapq)", dijkstra),
    ("A* (octile)", astar), 
    ("BFS", bfs),
    ("Greedy Best-First", greedy_best_first),
]

def load_graph():
    with contextlib.redirect_stdout(io.StringIO()):
        return build_graph_from_roblox_data(ROOT / "data")


def komponen_terbesar(graph):
    """Node-node di kelompok jalan tersambung yang paling besar."""
    seen, terbesar = set(), []
    for s in range(len(graph.nodes)):
        if s in seen:
            continue
        stack, grup = [s], []
        seen.add(s)
        while stack:
            u = stack.pop()
            grup.append(u)
            for v in graph.nodes[u].connections:
                if v not in seen:
                    seen.add(v)
                    stack.append(v)
        if len(grup) > len(terbesar):
            terbesar = grup
    return terbesar, len(seen)


def ukur(fungsi, graph, s, t):
    """Jalankan pencarian ULANG kali; kembalikan (waktu_ms_minimum, hasil)."""
    terbaik, hasil = float("inf"), None
    for _ in range(ULANG):
        t0 = time.perf_counter()
        hasil = fungsi(graph, s, t)
        terbaik = min(terbaik, (time.perf_counter() - t0) * 1000)
    return terbaik, hasil


def jalankan(graph, daftar_pasangan):
    """Rata-rata metrik tiap algoritma untuk daftar pasangan (start, goal)."""
    baris = []
    for nama, fungsi in ALGORITMA:
        waktu = node = panjang = biaya = 0.0
        sukses = 0
        for s, t in daftar_pasangan:
            ms, h = ukur(fungsi, graph, s, t)
            waktu += ms
            node += h.nodes_explored
            if h.success:
                sukses += 1
                panjang += calculate_path_length(graph, h.path)
                biaya += h.total_cost
        n = len(daftar_pasangan)
        k = max(sukses, 1)
        baris.append((nama, waktu / n, node / n, panjang / k, biaya / k, 100 * sukses / n))
    return baris


def tabel(judul, baris):
    out = [f"### {judul}", "",
           "| Algoritma | Waktu (ms) | Node dieksplorasi | Panjang jalur (stud) | Biaya total | Sukses (%) |",
           "|---|---:|---:|---:|---:|---:|"]
    for nama, ms, node, panjang, biaya, sukses in baris:
        out.append(f"| {nama} | {ms:.3f} | {node:.1f} | {panjang:.1f} | {biaya:.1f} | {sukses:.0f} |")
    return "\n".join(out) + "\n"


def skenario_rintangan(graph, rng, jumlah):
    """Skenario 3: blokir satu node di tengah jalur, hitung ulang dari node sebelumnya.

    Graf dipulihkan setelah setiap kasus. Kasus tanpa jalur pengganti dilewati.
    """
    hasil_per_alg = {nama: [] for nama, _ in ALGORITMA}
    kasus = 0
    percobaan = 0
    while kasus < jumlah and percobaan < jumlah * 20:
        percobaan += 1
        s, t = rng.sample(KOMPONEN, 2)
        awal = dijkstra(graph, s, t)
        if not awal.success or len(awal.path) < 5:
            continue
        tengah = len(awal.path) // 2
        blok, mulai = awal.path[tengah], awal.path[tengah - 1]

        # blokir: putus semua sisi ke/dari node 'blok'
        simpan = dict(graph.nodes[blok].connections)
        for v in simpan:
            graph.nodes[v].connections.pop(blok, None)
        graph.nodes[blok].connections.clear()
        try:
            if not dijkstra(graph, mulai, t).success:
                continue
            kasus += 1
            for nama, fungsi in ALGORITMA:
                ms, h = ukur(fungsi, graph, mulai, t)
                hasil_per_alg[nama].append((ms, h.nodes_explored,
                                            calculate_path_length(graph, h.path), h.total_cost))
        finally:
            graph.nodes[blok].connections.update(simpan)
            for v, c in simpan.items():
                graph.nodes[v].connections[blok] = c

    baris = []
    for nama, _ in ALGORITMA:
        data = hasil_per_alg[nama]
        n = max(len(data), 1)
        baris.append((nama,
                      sum(d[0] for d in data) / n, sum(d[1] for d in data) / n,
                      sum(d[2] for d in data) / n, sum(d[3] for d in data) / n,
                      100.0 if data else 0.0))
    return baris, kasus


if __name__ == "__main__":
    graph = load_graph()
    jumlah_sisi = sum(len(n.connections) for n in graph.nodes) // 2
    KOMPONEN, _ = komponen_terbesar(graph)
    rng = random.Random(SEED)

    # Skenario 1: target diam
    pasangan1 = [tuple(rng.sample(KOMPONEN, 2)) for _ in range(JUMLAH_PASANGAN)]
    s1 = jalankan(graph, pasangan1)

    # Skenario 2: titik awal tetap, tujuan diganti 10 kali
    start = rng.choice(KOMPONEN)
    tujuan = [g for g in rng.sample(KOMPONEN, 11) if g != start][:10]
    s2 = jalankan(graph, [(start, g) for g in tujuan])

    # Skenario 3: rintangan muncul di tengah jalur
    s3, kasus3 = skenario_rintangan(graph, rng, JUMLAH_PASANGAN)

    teks = "\n".join([
        "# Hasil benchmark (graf map Roblox asli: PetaSegilima)",
        "",
        f"Graf: {len(graph.nodes)} node, {jumlah_sisi} sisi, GRID_STEP = 8 stud.",
        f"Pasangan titik diambil dari kelompok jalan tersambung terbesar "
        f"({len(KOMPONEN)} dari {len(graph.nodes)} node). Seed {SEED}, "
        f"tiap pencarian diulang {ULANG}x (waktu minimum).",
        "Waktu diukur di Python (time.perf_counter), bukan waktu Luau di Roblox.",
        "",
        tabel(f"Skenario 1: target diam ({JUMLAH_PASANGAN} pasangan)", s1),
        tabel("Skenario 2: target berpindah (10x perencanaan ulang)", s2),
        tabel(f"Skenario 3: rintangan muncul di tengah jalur ({kasus3} kasus)", s3),
    ])
    keluar = ROOT / "hasil_benchmark_roblox.md"
    keluar.write_text(teks, encoding="utf-8")
    print(teks)
    print(f"\nDisimpan ke {keluar}")