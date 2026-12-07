# Hasil benchmark (graf map Roblox asli: PetaSegilima)

Graf: 321 node, 557 sisi, GRID_STEP = 8 stud.
Pasangan titik diambil dari kelompok jalan tersambung terbesar (246 dari 321 node). Seed 7, tiap pencarian diulang 3x (waktu minimum).
Waktu diukur di Python (time.perf_counter), bukan waktu Luau di Roblox.

### Skenario 1: target diam (30 pasangan)

| Algoritma | Waktu (ms) | Node dieksplorasi | Panjang jalur (stud) | Biaya total | Sukses (%) |
|---|---:|---:|---:|---:|---:|
| Dijkstra Luau (port, O(V^2)) | 0.874 | 114.2 | 195.5 | 369.2 | 100 |
| Dijkstra (heapq) | 0.141 | 114.2 | 195.5 | 369.2 | 100 |
| A* (octile) | 0.136 | 88.4 | 195.5 | 369.2 | 100 |
| BFS | 0.027 | 112.8 | 197.7 | 385.3 | 100 |
| Greedy Best-First | 0.039 | 41.6 | 197.3 | 403.7 | 100 |

### Skenario 2: target berpindah (10x perencanaan ulang)

| Algoritma | Waktu (ms) | Node dieksplorasi | Panjang jalur (stud) | Biaya total | Sukses (%) |
|---|---:|---:|---:|---:|---:|
| Dijkstra Luau (port, O(V^2)) | 0.797 | 96.9 | 171.3 | 253.3 | 100 |
| Dijkstra (heapq) | 0.116 | 96.9 | 171.3 | 253.3 | 100 |
| A* (octile) | 0.098 | 57.9 | 171.3 | 253.3 | 100 |
| BFS | 0.028 | 97.8 | 169.2 | 265.2 | 100 |
| Greedy Best-First | 0.039 | 26.3 | 173.9 | 272.9 | 100 |

### Skenario 3: rintangan muncul di tengah jalur (30 kasus)

| Algoritma | Waktu (ms) | Node dieksplorasi | Panjang jalur (stud) | Biaya total | Sukses (%) |
|---|---:|---:|---:|---:|---:|
| Dijkstra Luau (port, O(V^2)) | 0.804 | 99.0 | 146.9 | 265.9 | 100 |
| Dijkstra (heapq) | 0.126 | 99.0 | 146.9 | 265.9 | 100 |
| A* (octile) | 0.111 | 68.4 | 146.9 | 265.9 | 100 |
| BFS | 0.026 | 102.1 | 148.5 | 288.2 | 100 |
| Greedy Best-First | 0.031 | 31.2 | 147.6 | 289.2 | 100 |
