# Hasil benchmark (graf map Roblox asli: PetaSegilima)

Graf: 321 node, 557 sisi, GRID_STEP = 8 stud.
Pasangan titik diambil dari kelompok jalan tersambung terbesar (246 dari 321 node). Seed 7, tiap pencarian diulang 3x (waktu minimum).
Waktu diukur di Python (time.perf_counter), bukan waktu Luau di Roblox.

### Skenario 1: target diam (30 pasangan)

| Algoritma | Waktu (ms) | Node dieksplorasi | Panjang jalur (stud) | Biaya total | Sukses (%) |
|---|---:|---:|---:|---:|---:|
| Dijkstra Luau (port, O(V^2)) | 9.735 | 114.2 | 195.5 | 369.2 | 100 |
| Dijkstra (heapq) | 0.982 | 114.2 | 195.5 | 369.2 | 100 |
| A* (octile) | 1.140 | 88.4 | 195.5 | 369.2 | 100 |

### Skenario 2: target berpindah (10x perencanaan ulang)

| Algoritma | Waktu (ms) | Node dieksplorasi | Panjang jalur (stud) | Biaya total | Sukses (%) |
|---|---:|---:|---:|---:|---:|
| Dijkstra Luau (port, O(V^2)) | 5.419 | 96.9 | 171.3 | 253.3 | 100 |
| Dijkstra (heapq) | 0.828 | 96.9 | 171.3 | 253.3 | 100 |
| A* (octile) | 0.589 | 57.9 | 171.3 | 253.3 | 100 |

### Skenario 3: rintangan muncul di tengah jalur (30 kasus)

| Algoritma | Waktu (ms) | Node dieksplorasi | Panjang jalur (stud) | Biaya total | Sukses (%) |
|---|---:|---:|---:|---:|---:|
| Dijkstra Luau (port, O(V^2)) | 5.062 | 99.0 | 146.9 | 265.9 | 100 |
| Dijkstra (heapq) | 0.696 | 99.0 | 146.9 | 265.9 | 100 |
| A* (octile) | 0.685 | 68.4 | 146.9 | 265.9 | 100 |
