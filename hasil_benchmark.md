# Hasil benchmark (peta sintetis 40x40 (simulasi))

Graf: 1538 node, 5732 sisi, GRID_STEP = 8 stud. Percobaan: 50 pasangan acak, tiap pencarian diulang 3x (waktu minimum).

### Skenario 1: target diam

| Algoritma | Waktu (ms) | Node dieksplorasi | Panjang jalur (stud) | Biaya total | Sukses (%) |
|---|---:|---:|---:|---:|---:|
| BFS | 4.137 | 982 | 378.2 | 493.6 | 100 |
| Dijkstra | 21.050 | 989 | 384.3 | 389.7 | 100 |
| Greedy Best-First | 5.699 | 217 | 377.0 | 504.2 | 100 |
| A* (octile) | 17.151 | 495 | 384.3 | 389.7 | 100 |

### Skenario 2: target berpindah (10x perencanaan ulang)

| Algoritma | Waktu (ms) | Node dieksplorasi | Panjang jalur (stud) | Biaya total | Sukses (%) |
|---|---:|---:|---:|---:|---:|
| BFS | 3.125 | 808 | 250.6 | 383.6 | 100 |
| Dijkstra | 13.285 | 802 | 222.3 | 227.3 | 100 |
| Greedy Best-First | 5.820 | 214 | 224.8 | 352.8 | 100 |
| A* (octile) | 9.420 | 214 | 222.3 | 227.3 | 100 |

### Skenario 3: rintangan muncul di tengah jalur (perencanaan ulang)

| Algoritma | Waktu (ms) | Node dieksplorasi | Panjang jalur (stud) | Biaya total | Sukses (%) |
|---|---:|---:|---:|---:|---:|
| BFS | 2.972 | 720 | 216.1 | 330.5 | 100 |
| Dijkstra | 12.599 | 702 | 204.7 | 210.1 | 100 |
| Greedy Best-First | 5.814 | 147 | 199.9 | 285.5 | 100 |
| A* (octile) | 4.651 | 155 | 204.7 | 210.1 | 100 |

Uji optimalitas: A* vs Dijkstra beda biaya pada 0 kasus (OK, jalur optimal).
