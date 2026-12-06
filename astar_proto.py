#!/usr/bin/env python3
"""
astar_proto.py - Prototype Python untuk validasi logika pathfinding NPC (Roblox/Luau).

Algoritma : BFS, Dijkstra (A* dengan h = 0), Greedy Best-First, A* (heuristik octile)
Graf      : meniru GridModule Luau -> grid GRID_STEP stud, 8 arah,
            biaya sisi = jarak langkah + penalti rintangan (kayu +20, zona merah +30).
Dependensi: hanya stdlib Python 3.8+ (aman untuk laptop spek rendah).

Pakai:
    python astar_proto.py                         # peta sintetis (simulasi)
    python astar_proto.py --graph graph.json      # graf hasil ekspor dari Roblox
    python astar_proto.py --trials 50 --out hasil_benchmark.md
"""
import argparse
import heapq
import itertools
import json
import math
import random
import time
from collections import deque

GRID_STEP = 8.0
PENALTI = {"kayu": 20.0, "merah": 30.0}
ALGOS = ("bfs", "dijkstra", "greedy", "astar")
NAMA = {"bfs": "BFS", "dijkstra": "Dijkstra", "greedy": "Greedy Best-First", "astar": "A* (octile)"}


class Graph:
    def __init__(self, pos, adj):
        self.pos = pos  # list[(x, z)]
        self.adj = adj  # list[dict[int, float]]  biaya sisi


# --------------------------------------------------------------------------- graf
def synthetic_graph(n=40):
    """Peta sintetis n x n sel (n*GRID_STEP stud): 2 tembok berlubang, zona kayu, zona merah."""
    tembok = {(13, z) for z in range(0, 31)} | {(26, z) for z in range(9, n)}
    zona = {}
    for x in range(5, 9):
        for z in range(18, 22):
            zona[(x, z)] = "kayu"
    for x in range(18, 22):
        for z in range(4, 31):
            zona[(x, z)] = "merah"

    cells = [(x, z) for x in range(n) for z in range(n) if (x, z) not in tembok]
    idx = {c: i for i, c in enumerate(cells)}
    pos = [(x * GRID_STEP, z * GRID_STEP) for x, z in cells]
    adj = [dict() for _ in cells]

    # sama dengan tryConnect di Luau: kanan, atas, diagonal atas-kanan, diagonal bawah-kanan
    for (x, z), a in idx.items():
        for dx, dz in ((1, 0), (0, 1), (1, 1), (1, -1)):
            b = idx.get((x + dx, z + dz))
            if b is None:
                continue
            jarak = GRID_STEP * (math.sqrt(2) if dx and dz else 1.0)
            tipe = {zona[c] for c in ((x, z), (x + dx, z + dz)) if c in zona}
            biaya = jarak + sum(PENALTI[t] for t in tipe)
            adj[a][b] = biaya
            adj[b][a] = biaya
    return Graph(pos, adj)


def load_graph(path):
    """Format JSON: {"nodes": [[x,y,z],...], "edges": [[i,j,biaya],...]} (indeks mulai 1, dari Luau)."""
    with open(path, encoding="utf-8") as f:
        d = json.load(f)
    pos = [(p[0], p[2]) for p in d["nodes"]]
    adj = [dict() for _ in pos]
    for a, b, c in d["edges"]:
        adj[a - 1][b - 1] = c
        adj[b - 1][a - 1] = c
    return Graph(pos, adj)


# --------------------------------------------------------------------------- algoritma
def octile(a, b):
    dx, dz = abs(a[0] - b[0]), abs(a[1] - b[1])
    return max(dx, dz) + (math.sqrt(2) - 1) * min(dx, dz)


def search(g, s, t, algo, blocked=frozenset()):
    """Return dict: found, path, cost, length, explored, ms."""
    t0 = time.perf_counter()
    prev = {s: None}
    explored = 0
    found = False

    if algo == "bfs":
        q = deque([s])
        while q:
            u = q.popleft()
            explored += 1
            if u == t:
                found = True
                break
            for v in g.adj[u]:
                if v not in prev and v not in blocked:
                    prev[v] = u
                    q.append(v)
    else:
        goal = g.pos[t]
        h = (lambda n: 0.0) if algo == "dijkstra" else (lambda n: octile(g.pos[n], goal))
        dist = {s: 0.0}
        closed = set()
        tie = itertools.count()
        heap = [(h(s), next(tie), s)]
        while heap:
            _, _, u = heapq.heappop(heap)
            if u in closed:
                continue
            closed.add(u)
            explored += 1
            if u == t:
                found = True
                break
            for v, w in g.adj[u].items():
                if v in blocked or v in closed:
                    continue
                nd = dist[u] + w
                if v not in dist or nd < dist[v]:
                    dist[v] = nd
                    prev[v] = u
                    prio = h(v) if algo == "greedy" else nd + h(v)
                    heapq.heappush(heap, (prio, next(tie), v))

    ms = (time.perf_counter() - t0) * 1000
    path, cost, length = [], 0.0, 0.0
    if found:
        n = t
        while n is not None:
            path.append(n)
            n = prev[n]
        path.reverse()
        for a, b in zip(path, path[1:]):
            cost += g.adj[a][b]
            length += math.dist(g.pos[a], g.pos[b])
    return {"found": found, "path": path, "cost": cost, "length": length, "explored": explored, "ms": ms}


def timed(g, s, t, algo, blocked=frozenset(), repeat=3):
    """Jalankan beberapa kali, ambil waktu minimum (kurangi noise OS)."""
    best = None
    for _ in range(repeat):
        r = search(g, s, t, algo, blocked)
        if best is None or r["ms"] < best["ms"]:
            best = r
    return best


# --------------------------------------------------------------------------- skenario
def pilih_pasangan(g, rnd, jumlah, min_jarak):
    ids = range(len(g.pos))
    out = []
    while len(out) < jumlah:
        a, b = rnd.sample(ids, 2)
        if octile(g.pos[a], g.pos[b]) >= min_jarak:
            out.append((a, b))
    return out


def ringkas(hasil):
    ok = [r for r in hasil if r["found"]]
    rata = lambda k: sum(r[k] for r in ok) / len(ok) if ok else float("nan")
    return {
        "ms": rata("ms"), "explored": rata("explored"), "length": rata("length"),
        "cost": rata("cost"), "sukses": 100.0 * len(ok) / len(hasil) if hasil else 0.0,
    }


def skenario_diam(g, pasangan):
    return {a: [timed(g, s, t, a) for s, t in pasangan] for a in ALGOS}


def skenario_bergerak(g, rnd, replan=10, min_jarak=0):
    start = rnd.randrange(len(g.pos))
    goals = [rnd.randrange(len(g.pos)) for _ in range(replan)]
    goals = [t for t in goals if t != start]
    return {a: [timed(g, start, t, a) for t in goals] for a in ALGOS}


def skenario_rintangan(g, pasangan):
    hasil = {a: [] for a in ALGOS}
    for s, t in pasangan:
        ref = search(g, s, t, "dijkstra")
        if not ref["found"] or len(ref["path"]) < 4:
            continue
        mid = len(ref["path"]) // 2
        blok = frozenset([ref["path"][mid]])
        dari = ref["path"][mid - 1]
        for a in ALGOS:
            hasil[a].append(timed(g, dari, t, a, blocked=blok))
    return hasil


# --------------------------------------------------------------------------- laporan
def tabel(judul, hasil):
    baris = [f"### {judul}", "",
             "| Algoritma | Waktu (ms) | Node dieksplorasi | Panjang jalur (stud) | Biaya total | Sukses (%) |",
             "|---|---:|---:|---:|---:|---:|"]
    for a in ALGOS:
        r = ringkas(hasil[a])
        baris.append(f"| {NAMA[a]} | {r['ms']:.3f} | {r['explored']:.0f} | {r['length']:.1f} | "
                     f"{r['cost']:.1f} | {r['sukses']:.0f} |")
    return "\n".join(baris) + "\n"


def cek_optimal(hasil):
    """A* dan Dijkstra harus menghasilkan biaya identik (heuristik admissible)."""
    beda = 0
    for d, a in zip(hasil["dijkstra"], hasil["astar"]):
        if d["found"] != a["found"] or (d["found"] and abs(d["cost"] - a["cost"]) > 1e-6):
            beda += 1
    return beda


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--graph", help="graph.json hasil ekspor dari Roblox")
    ap.add_argument("--trials", type=int, default=30)
    ap.add_argument("--seed", type=int, default=7)
    ap.add_argument("--out", default="hasil_benchmark.md")
    args = ap.parse_args()

    rnd = random.Random(args.seed)
    g = load_graph(args.graph) if args.graph else synthetic_graph()
    sumber = args.graph or "peta sintetis 40x40 (simulasi)"
    n_edge = sum(len(a) for a in g.adj) // 2
    xs = [p[0] for p in g.pos]
    min_jarak = 0.4 * (max(xs) - min(xs))

    pasangan = pilih_pasangan(g, rnd, args.trials, min_jarak)
    s1 = skenario_diam(g, pasangan)
    s2 = skenario_bergerak(g, rnd)
    s3 = skenario_rintangan(g, pasangan)

    keluar = [f"# Hasil benchmark ({sumber})", "",
              f"Graf: {len(g.pos)} node, {n_edge} sisi, GRID_STEP = {GRID_STEP:g} stud. "
              f"Percobaan: {args.trials} pasangan acak, tiap pencarian diulang 3x (waktu minimum).", "",
              tabel("Skenario 1: target diam", s1),
              tabel("Skenario 2: target berpindah (10x perencanaan ulang)", s2),
              tabel("Skenario 3: rintangan muncul di tengah jalur (perencanaan ulang)", s3)]
    beda = cek_optimal(s1) + cek_optimal(s3)
    keluar.append(f"Uji optimalitas: A* vs Dijkstra beda biaya pada {beda} kasus "
                  f"({'OK, jalur optimal' if beda == 0 else 'PERIKSA heuristik'}).")
    teks = "\n".join(keluar)
    print(teks)
    with open(args.out, "w", encoding="utf-8") as f:
        f.write(teks + "\n")


if __name__ == "__main__":
    main()
