# PLAN — simbot: simulator robot all-in-one

Dokumen acuan bersama. Kerangka di bagian 1-6 **disetujui** (2026-11-10). Keputusan di bagian 8 **belum dijawab**;
isinya usulan, bukan kesepakatan.

## 0. Tujuan
Simulator robot yang **all-in-one**: merakit robot, menaruh benda dan rintangan, mengontrol, dan melihat hasilnya di
satu tempat, tanpa berpindah antara program CAD, simulator, dan visualisasi yang terpisah. Tidak harus mencakup
semuanya, tetapi cukup untuk **membangun dan menguji robot**. HIL dan RL ditunda.

## 1. Peran tiap bagian
| Bagian | Peran | Isinya |
|---|---|---|
| **MuJoCo** | fisika | dinamika, tabrakan, sendi, sensor dasar |
| **Zig (core)** | pemilik semua aturan | `Sim`, API C (satu-satunya pintu), lapisan perangkat keras virtual, pembuat model dari proyek, IK generik, tugas/skenario, server |
| **Python** | klien API | terhubung, membaca sensor, mengirim kontrol, menjalankan skenario; juga bisa menyusun proyek lewat kode |
| **Browser (JS)** | tampilan dan editor | menggambar, drag and drop, panel; tanpa logika simulasi |

**Satu file proyek (JSON) adalah sumber kebenaran.** Editor drag-and-drop dan skrip Python sama-sama mengubahnya;
Zig menghasilkan model MuJoCo darinya. Tidak boleh ada dua implementasi pembuat model yang bisa berselisih.

## 2. Dua cara menjalankan, satu kode
- **Dengan tampilan:** simulasi di browser (wasm); skrip Python terhubung lewat WebSocket ke halaman itu.
- **Headless:** Python memuat library native yang sama (ctypes). Cepat dan deterministik (uji, nanti RL).

Keduanya memakai API C yang sama (`api/api.zig`).

## 3. Membangun robot: memilih, bukan menulis
- Palet bagian (bentuk dasar, roda, sasis, ruas lengan, gripper, sensor jarak, rintangan) diseret ke adegan.
- Gizmo di adegan untuk menggeser dan memutar; sambungan otomatis ke bagian terdekat.
- Sendi dan motor dipilih dari menu pada bagian (engsel, geser, roda penggerak).
- Templat robot (mobil dua roda, lengan 3-DOF) sebagai titik awal.
- **CAD lebih lanjut = menulis:** skrip Python (CadQuery, opsional) menghasilkan mesh yang diimpor. Impor STL/OBJ
  sebagai pintu keluar. Tidak mencoba menyaingi CAD khusus.

## 4. Manipulator dan kontrol (tiga tingkat)
1. **Target sendi:** servo posisi MuJoCo (sudah ada). `arm.set_joints({...})`.
2. **Target posisi tangan:** **IK generik di Zig** (Jacobian MuJoCo, damped least squares). Perlu karena pengguna
   merakit lengannya sendiri, jadi rumus analitik (seperti di `tools/arm_test.zig`) tidak bisa dipakai umum.
   `arm.move_to(x, y, z)`.
3. **Tugas:** tujuan, metrik, reset (mis. "pindahkan kotak ke tanda"), supaya terukur dan bisa diulang.

Bentuk API Python yang dibayangkan:
```python
sim = simbot.connect()
arm = sim.robot["arm"]
arm.gripper.open()
arm.move_to(0.54, 0.0, 0.25)      # IK di Zig
arm.gripper.close()
print(sim.object("box").position)
```

## 5. Tahapan
| Fase | Isi | Status |
|---|---|---|
| 0 | fisika wasm, tampilan, contoh (robot beroda, lengan, labirin), builder dasar (kotak/silinder/bola/prisma) | selesai |
| 1 | **Model proyek** (badan bertingkat, sendi, motor, sensor), editor drag-and-drop, simpan/muat | belum |
| 2 | **Klien Python:** WebSocket dan headless, API baca/tulis | belum |
| 3 | IK generik, tugas/skenario, rekaman | belum |
| 4 | **Satu program tunggal** (tanpa Python di sisi pengguna, tanpa langkah build), impor mesh | belum |
| nanti | HIL, RL | ditunda |

## 6. Yang tidak boleh dilupakan
- Undo/redo dan simpan otomatis di editor.
- Satuan (meter) dan skala; massa/inersia dihitung dari ukuran dan densitas.
- Mode *lockstep* (tunggu klien; skrip dan tes) vs *real-time*.
- Kamera mengikuti robot, grafik telemetri, pesan galat yang jelas untuk model tidak valid.
- Contoh dan tutorial bertahap (pemula adalah target awal).
- Format proyek **berversi**, supaya file lama tetap terbuka.

## 7. Risiko
- Editor drag-and-drop yang baik adalah pekerjaan besar. **v1 = bentuk dasar + beberapa bagian siap pakai**, bukan
  editor bebas.
- Kompilasi model butuh native (kompiler MuJoCo tidak bisa di wasm, lihat D-012): sampai fase 4 selesai, pengguna masih
  butuh `python tools/serve.py` dan `zig build mjcompile`.
- Tampilan browser belum bisa diverifikasi oleh Claude (tidak ada browser); UI editor akan butuh tinjauan pemilik.

## 8. Keputusan yang masih TERBUKA (usulan, belum disetujui)
| # | Pertanyaan | Usulan |
|---|---|---|
| 1 | File proyek JSON sebagai sumber kebenaran untuk editor dan Python? | ya |
| 2 | Robot pertama: beroda, lengan, atau keduanya? | keduanya dalam satu editor, urutan: beroda dulu |
| 3 | Python ikut **membangun** proyek lewat kode (bukan hanya mengontrol) di v1? | nanti (fase 2 cukup kontrol) |
| 4 | Mulai dari fase 1 (editor) atau fase 2 (klien Python)? | fase 1, karena klien butuh sesuatu untuk dikontrol |

## 9. Rujukan
Catatan keputusan teknis: `docs/DECISIONS.md` (D-001 .. D-012). Status kerja singkat: `docs/ROADMAP.md`.
