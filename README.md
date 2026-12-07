# Roblox NPC Pathfinding — Dijkstra vs A*

Repository: https://github.com/edelLynn/project_ai

Clone repository:

```bash
git clone https://github.com/edelLynn/project_ai.git
cd project_ai
```

Proyek ini memindahkan dan menguji logika pathfinding NPC dari Roblox (Luau) ke Python. Data geometri map Roblox diekspor ke JSON, kemudian digunakan untuk membangun graph grid dan menjalankan Dijkstra serta A*.

> **Status:** implementasi Python, demo, dan pengujian dasar sudah tersedia. Pengujian `test_pathfinding.py` terakhir yang dilaporkan berhasil dengan **13/13 test passed**. Kesetaraan penuh dengan runtime Roblox belum boleh dianggap terbukti sampai graph, edge cost, dan hasil pencarian dibandingkan langsung dengan keluaran Luau dari Roblox Studio.

## Daftar isi

- [Tujuan proyek](#tujuan-proyek)
- [Metode dan aturan biaya](#metode-dan-aturan-biaya)
- [Struktur repository](#struktur-repository)
- [Kebutuhan](#kebutuhan)
- [Instalasi](#instalasi)
- [Menjalankan pengujian](#menjalankan-pengujian)
- [Menjalankan benchmark](#menjalankan-benchmark)
- [Menjalankan demo](#menjalankan-demo)
- [Hasil benchmark yang tercatat](#hasil-benchmark-yang-tercatat)
- [Validasi Roblox vs Python](#validasi-roblox-vs-python)
- [Batasan saat ini](#batasan-saat-ini)

## Tujuan proyek

1. Membaca geometri map Roblox dari berkas JSON hasil ekspor.
2. Membentuk graph berdasarkan posisi jalan dengan interval grid `GRID_STEP = 8` studs.
3. Menjalankan algoritma Dijkstra dan A* pada graph yang sama.
4. Membandingkan biaya jalur, panjang jalur, jumlah node yang dieksplorasi, waktu eksekusi, dan tingkat keberhasilan pencarian.
5. Menyediakan pengujian untuk transformasi geometri, obstacle, graph, algoritma, heuristik, path smoothing, dan simulasi movement.

## Metode dan aturan biaya

### Pembentukan graph

- Ukuran langkah grid: `GRID_STEP = 8` studs.
- Konektivitas: 8 arah (4 arah kardinal dan 4 diagonal).
- Node dibentuk dari sampel koordinat yang berada pada area jalan.
- Biaya dasar edge menggunakan jarak Euclidean antara dua node.
- Biaya edge ditambah penalti obstacle yang terdeteksi sepanjang edge.

### Penalti obstacle untuk Dijkstra

| Obstacle | Perlakuan |
|---|---:|
| Kayu | Tambahan biaya `+20` per hit |
| ZonaMerah | Tambahan biaya `+30` per hit |
| Tembok | Edge diblokir |
| TembokTebal | Edge diblokir |
| Jalan / Lapangan | Tidak menambah extra edge penalty |

Secara konsep, biaya edge Dijkstra adalah:

```text
edge_cost = euclidean_distance + obstacle_extra
```

Konfigurasi `Costs` pada `humanoid_script.txt` (script Humanoid Roblox) merupakan konfigurasi PathfindingService yang berbeda. Nilainya tidak boleh dicampur dengan bobot edge Dijkstra di atas.

### Algoritma

- **Dijkstra Luau port (`dijkstra_luau`)**: mengikuti pendekatan Dijkstra pada script Luau, yaitu pemilihan node dengan jarak minimum melalui daftar node yang belum dikunjungi. Kompleksitas pemilihan minimum berbasis pencarian linear.
- **Dijkstra heapq (`dijkstra`)**: versi Python yang menggunakan priority queue (`heapq`) sebagai optimasi. Ini bukan implementasi instruksi-per-instruksi yang identik dengan Luau, tetapi hasil biaya optimalnya diuji terhadap `dijkstra_luau`.
- **A* (`astar`)**: implementasi pembanding yang menggunakan heuristik octile. A* dan Dijkstra diuji pada graph serta bobot edge yang sama.

## Struktur repository

Struktur utama repository:

```text
project_ai/
├── README.md
├── .gitignore
├── luau_roblox/
│   ├── analisis_pathfinding.txt
│   ├── dijkstra_script.txt
│   ├── humanoid_script.txt
│   ├── pathfindingservice_script.txt
│   └── roblox.rbxl
│
└── pathfinding_port/
    ├── benchmark_roblox.py
    ├── hasil_benchmark_roblox.md
    ├── data/
    │   ├── road_parts.json
    │   ├── kayu_obstacles.json
    │   ├── zona_merah_obstacles.json
    │   ├── tembok_obstacles.json
    │   ├── tembok_tebal_obstacles.json
    │   ├── graph.json
    │   └── graph_summary.json
    ├── src/
    │   ├── geometry.py
    │   ├── obstacles.py
    │   ├── graph.py
    │   ├── dijkstra.py
    │   ├── astar.py
    │   ├── movement.py
    │   └── main.py
    └── tests/
        ├── test_pathfinding.py
        ├── test_dijkstra_luau.py
        └── test_astar_vs_dijkstra.py
```

### Fungsi modul Python

| File | Tanggung jawab |
|---|---|
| `geometry.py` | `Vector3`, `CFrame`, representasi `Part`, transformasi koordinat, bounding box, dan loader JSON |
| `obstacles.py` | Klasifikasi obstacle, pemeriksaan overlap, dan penalti obstacle pada edge |
| `graph.py` | Membentuk graph grid, membuat koneksi 8 arah, serta menghitung biaya edge |
| `dijkstra.py` | Dijkstra port Luau dan versi optimasi `heapq` |
| `astar.py` | A* dengan heuristik octile dan Euclidean |
| `movement.py` | Simulasi mengikuti waypoint dan path smoothing |
| `main.py` | Demo, pengujian pasangan goal, serta ekspor graph |
| `benchmark_roblox.py` | Benchmark Dijkstra Luau port, Dijkstra heapq, dan A* pada graph hasil data map Roblox |

`graph.json` dan `graph_summary.json` merupakan artefak ekspor. Sumber data geometri untuk membangun graph berada pada file JSON jalan dan obstacle.

## Kebutuhan

- Windows 10/11 atau lingkungan Python yang kompatibel.
- Python 3.10 atau lebih baru.
- `pytest` untuk menjalankan pengujian.
- Tidak ada dependency eksternal tambahan yang diperlukan untuk algoritma utama; modul runtime menggunakan standard library Python.

## Instalasi

Buka PowerShell pada root repository `project_ai`.

```powershell
cd D:\unej\python_ai

# Buat virtual environment (cukup sekali)
py -3.12 -m venv .venv

# Aktifkan virtual environment
.\.venv\Scripts\Activate.ps1

# Pasang pytest
python -m pip install --upgrade pip
python -m pip install pytest
```

Jika PowerShell menolak menjalankan skrip aktivasi pada sesi tersebut, jalankan:

```powershell
Set-ExecutionPolicy -Scope Process -ExecutionPolicy RemoteSigned
.\.venv\Scripts\Activate.ps1
```

Pastikan interpreter yang aktif berasal dari `.venv`:

```powershell
python -c "import sys; print(sys.executable)"
```

Output yang diharapkan mengarah ke:

```text
D:\unej\python_ai\.venv\Scripts\python.exe
```

## Menjalankan pengujian

Jalankan perintah dari root repository `D:\unej\python_ai`.

### 1. Pengujian dasar

```powershell
python -m pytest pathfinding_port/tests/test_pathfinding.py -v
```

File ini berisi 13 test yang mencakup:

- operasi `Vector3` dan transformasi `CFrame`;
- bounding box part yang diputar;
- klasifikasi dan deteksi obstacle;
- keselarasan koordinat grid;
- pembentukan graph;
- Dijkstra dan A*;
- heuristik;
- path smoothing;
- simulasi movement.

Hasil terakhir yang dilaporkan untuk file ini adalah **13 passed**. Jalankan kembali setelah perubahan kode untuk memperoleh hasil terkini pada komputer yang digunakan.

### 2. Kesetaraan dua implementasi Dijkstra

```powershell
python -m pytest pathfinding_port/tests/test_dijkstra_luau.py -v
```

Test ini membandingkan `dijkstra_luau` dan `dijkstra` pada 200 pasangan node acak dengan seed tetap, lalu memeriksa status sukses dan total cost.

### 3. Perbandingan A* dengan Dijkstra

```powershell
python -m pytest pathfinding_port/tests/test_astar_vs_dijkstra.py -v
```

Test ini memeriksa konsistensi heuristik octile, kesamaan total cost A* dengan kedua versi Dijkstra pada 300 pasangan node, serta validitas jalur dan penjumlahan biaya edge.

### 4. Seluruh test sekaligus

```powershell
python -m pytest pathfinding_port/tests -v
```

Gunakan hasil perintah ini sebagai catatan pengujian keseluruhan. Jangan hanya menyalin angka 13 test dasar sebagai jumlah semua pengujian.

> **Catatan portabilitas:** beberapa fungsi pada `src/main.py` dan sebagian test dasar masih menggunakan path Windows absolut `D:\unej\python_ai\pathfinding_port\data`. Pada komputer dengan lokasi clone berbeda, path tersebut perlu diubah menjadi path relatif berbasis `Path(__file__).resolve()` sebelum semua perintah demo/test dapat dijalankan secara portabel. Dua file test pembanding Dijkstra dan A* sudah menentukan lokasi data relatif terhadap file test.

## Menjalankan benchmark

Benchmark utama menggunakan `benchmark_roblox.py` dan membangun graph dari file geometri serta obstacle di `pathfinding_port/data/`.

```powershell
cd D:\unej\python_ai\pathfinding_port
python benchmark_roblox.py
```

Hasil akan ditampilkan di terminal dan ditulis ke:

```text
pathfinding_port/hasil_benchmark_roblox.md
```

Benchmark membandingkan:

1. Dijkstra Luau port (`O(V²)`).
2. Dijkstra Python dengan `heapq`.
3. A* dengan heuristik octile.

Skenario benchmark pada script saat ini:

- **Skenario 1 — target diam:** 30 pasangan start-goal acak pada komponen graph terbesar.
- **Skenario 2 — target berpindah:** satu titik awal dengan 10 tujuan berbeda.
- **Skenario 3 — rintangan muncul:** satu node pada jalur diputus sementara, lalu algoritma menghitung ulang jalur alternatif. Kasus yang tidak memiliki jalur pengganti dilewati.

Seed acak adalah `7`. Setiap pencarian diulang 3 kali dan waktu minimum dicatat. Metrik yang dilaporkan adalah waktu Python, jumlah node dieksplorasi, panjang jalur, total cost, dan persentase keberhasilan.

## Menjalankan demo

Dari folder `pathfinding_port`:

```powershell
cd D:\unej\python_ai\pathfinding_port
python src/main.py --demo
```

Opsi lain yang tersedia pada `main.py`:

```powershell
python src/main.py --all-pairs
python src/main.py --export
```

- `--demo`: membangun graph, memilih start-goal contoh, membandingkan pencarian, lalu menjalankan simulasi movement.
- `--all-pairs`: menjalankan A* pada seluruh pasangan goal yang terdaftar di `main.py`.
- `--export`: menulis ulang `data/graph.json` dan `data/graph_summary.json`.

Opsi demo/export pada `main.py` saat ini memakai path data absolut `D:\unej\python_ai\pathfinding_port\data`. Gunakan lokasi kerja tersebut atau sesuaikan path pada `main.py` jika repository dijalankan dari direktori lain.

## Hasil benchmark yang tercatat

Berikut angka yang tercantum pada `pathfinding_port/hasil_benchmark_roblox.md` di snapshot proyek yang diperiksa. Angka dapat berubah saat benchmark dijalankan ulang karena perbedaan perangkat dan kondisi sistem.

### Skenario 1 — target diam (30 pasangan)

| Algoritma | Waktu rata-rata (ms) | Node dieksplorasi | Panjang jalur (stud) | Total cost | Sukses |
|---|---:|---:|---:|---:|---:|
| Dijkstra Luau port | 0.923 | 114.2 | 195.5 | 369.2 | 100% |
| Dijkstra heapq | 0.141 | 114.2 | 195.5 | 369.2 | 100% |
| A* octile | 0.140 | 88.4 | 195.5 | 369.2 | 100% |

### Skenario 2 — target berpindah (10 perencanaan ulang)

| Algoritma | Waktu rata-rata (ms) | Node dieksplorasi | Panjang jalur (stud) | Total cost | Sukses |
|---|---:|---:|---:|---:|---:|
| Dijkstra Luau port | 0.834 | 96.9 | 171.3 | 253.3 | 100% |
| Dijkstra heapq | 0.120 | 96.9 | 171.3 | 253.3 | 100% |
| A* octile | 0.091 | 57.9 | 171.3 | 253.3 | 100% |

### Skenario 3 — rintangan muncul di tengah jalur (30 kasus)

| Algoritma | Waktu rata-rata (ms) | Node dieksplorasi | Panjang jalur (stud) | Total cost | Sukses |
|---|---:|---:|---:|---:|---:|
| Dijkstra Luau port | 0.833 | 99.0 | 146.9 | 265.9 | 100% |
| Dijkstra heapq | 0.125 | 99.0 | 146.9 | 265.9 | 100% |
| A* octile | 0.110 | 68.4 | 146.9 | 265.9 | 100% |

Waktu pada tabel adalah waktu eksekusi Python (`time.perf_counter`), bukan waktu eksekusi Luau atau Roblox PathfindingService. Benchmark ini membandingkan tiga implementasi Python pada graph map yang berasal dari data ekspor Roblox.

## Validasi Roblox vs Python

Benchmark di atas belum dengan sendirinya membuktikan bahwa seluruh perilaku Python identik dengan runtime Roblox. Untuk mengklaim parity, lakukan pembandingan terkontrol berikut:

1. Jalankan script Dijkstra Luau pada Roblox Studio dengan data map yang sama.
2. Ekspor node (ID dan posisi), koneksi setiap node, serta cost tiap edge dari Luau.
3. Bangun graph dari JSON yang sama di Python.
4. Bandingkan jumlah node, posisi node, pasangan koneksi, status edge terblokir, dan edge cost dengan toleransi numerik yang ditentukan.
5. Pilih pasangan start-goal yang sama pada kedua implementasi dan bandingkan status sukses serta total path cost.
6. Jika jalur berbeda, periksa apakah keduanya masih memiliki total cost optimal yang sama; bisa terdapat lebih dari satu jalur optimal.
7. Uji A* terhadap Dijkstra pada graph Python yang sama untuk memastikan biaya optimalnya sama.

Agar hasilnya dapat direproduksi, simpan ekspor Luau dan Python dengan nama file serta seed yang jelas, dan cantumkan versi map serta parameter grid/obstacle.

## Batasan saat ini

- `movement.py` adalah simulasi waypoint/movement Python. Ia bukan eksekusi `Humanoid:MoveTo`, `Raycast`, atau `Destroy()` langsung di Roblox.
- `humanoid_script.txt` menggunakan Roblox `PathfindingService` dan konfigurasi biaya yang berbeda dari Dijkstra manual. Implementasi A* pada Python adalah algoritma pembanding, bukan bukti bahwa source Luau manual berisi A*.
- Waktu benchmark diukur pada Python. Angka tersebut tidak dapat digunakan sebagai klaim bahwa Python lebih cepat daripada Roblox tanpa pengukuran runtime Roblox pada perangkat dan kondisi yang sebanding.
- Kesetaraan penuh memerlukan ekspor pembanding dari Luau untuk node, edge, edge cost, dan hasil pencarian.
- Path absolut yang disebut pada bagian pengujian/demo perlu dibuat relatif agar repository mudah dijalankan di komputer anggota tim lain.

## Kontribusi dan alur kerja Git

Gunakan branch terpisah untuk pekerjaan fitur atau benchmark:

```bash
git checkout -b feature/nama-pekerjaan
```

Setelah perubahan selesai:

```bash
git add -A
git commit -m "jelaskan perubahan"
git push origin feature/nama-pekerjaan
```

Buat Pull Request ke `main` agar perubahan dapat ditinjau sebelum digabungkan.
