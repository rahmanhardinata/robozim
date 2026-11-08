# 🤖 robozim — 3D Web Robotics Simulator

**robozim** adalah simulator robotika 3D berbasis web open-source yang berjalan langsung di browser tanpa instalasi simulator berat (seperti Gazebo atau Webots).

Proyek ini menggabungkan performa biner tingkat rendah dari **Zig & WebAssembly** dengan kemudahan ekosistem kecerdasan buatan dan kontrol dari **Python**.

---

## ⚡ Arsitektur Sistem

```
┌─────────────────────────────────────────────────────────────┐
│                      KOMPUTER PENGGUNA                      │
│                                                             │
│   ┌───────────────────────────┐                             │
│   │   Python Control Script   │ (Logika Otonom / AI)        │
│   │   (robozim Python SDK)    │                             │
│   └─────────────▲─────────────┘                             │
│                 │ WebSocket (RFC 6455, Latensi < 5ms)       │
│                 ▼                                           │
│   ┌─────────────────────────────────────────────────────┐   │
│   │               BROWSER (Chrome / Firefox)            │   │
│   │                                                     │   │
│   │   ┌───────────────────────┐  Zero-Copy Shared Memory│   │
│   │   │  Core Physics Engine  │ ◄───────────────────┐   │   │
│   │   │     (Zig / WASM)      │                     │   │   │
│   │   │  Kinematika, Dinamika │                     │   │   │
│   │   │  Raycast LiDAR, Torsi │                     │   │   │
│   │   └───────────┬───────────┘                     │   │   │
│   │               │ Pose 3D & Sudut Sendi           │   │   │
│   │               ▼                                 │   │   │
│   │   ┌───────────────────────┐                     │   │   │
│   │   │  Visualizer 3D        │                     │   │   │
│   │   │  Three.js WebGL/WebGPU│                     │   │   │
│   │   └───────────────────────┘                     │   │   │
│   └─────────────────────────────────────────────────────┘   │
└─────────────────────────────────────────────────────────────┘
```

### Keunggulan Teknologi:
1. **Core Physics Engine (Zig → WASM)**:
   - Dikompilasi ke `wasm32-freestanding` murni tanpa runtime atau garbage collector.
   - Menggunakan pemetaan memori datar (*flat binary memory*) berukuran 68 byte (`RobotState`) yang dapat diakses langsung oleh JavaScript via `Float32Array` tanpa biaya serialisasi JSON.
   - Menjalankan kinematika roda diferensial, kinematika maju (*Forward Kinematics*) lengan artikulasi 2-DOF, dan raycast sensor jarak virtual (LiDAR).
2. **3D Web Visualizer (Three.js WebGL/WebGPU)**:
   - Visualisasi robot lengkap dengan chassis, roda yang berputar saat bergerak, dan lengan artikulasi 2-DOF (bahu & siku).
   - Render sinar laser sensor jarak visual real-time (berubah warna menjadi merah saat mendekati rintangan).
   - Panel HUD Cyberpunk: menampilkan telemetri koordinat, kecepatan, sudut yaw, status sendi lengan, dan grafik bar sensor.
3. **Developer Interface (Python SDK)**:
   - Dibuat dengan **Zero External Dependencies** (murni Python Standard Library: `asyncio`, `socket`, `struct`).
   - Tidak memerlukan `pip install` pustaka pihak ketiga untuk menjalankan server maupun skrip kontrol.
   - Latensi transmisi data di bawah **5 milidetik**.

---

## 📂 Struktur Direktori Proyek

```text
E:\projectMe\robozim/
├── build.zig                  # Build script Zig (target: wasm32-freestanding)
├── build.zig.zon              # Metadata paket Zig 0.17
├── bridge.py                  # Local HTTP Server (Port 8088 / Auto) & WebSocket Broker (Port 8765)
├── engine/                    # CORE PHYSICS ENGINE (ZIG)
│   └── src/
│       ├── main.zig           # WASM C-ABI exports & memory interface
│       ├── kinematics.zig     # Kinematika diferensial & forward kinematics lengan
│       └── sensors.zig        # Raycasting sensor jarak (Virtual LiDAR/Sonar)
├── web/                       # BROWSER SIMULATOR & RENDERER
│   ├── index.html             # 3D Cyber HUD & Three.js Viewport
│   ├── physics.wasm           # Binary WebAssembly hasil kompilasi Zig
│   └── models/
│       └── robot.urdf         # Deskripsi robot standar industri (URDF XML)
└── client-py/                 # DEVELOPER INTERFACE (PYTHON)
    ├── robozim/
    │   ├── __init__.py
    │   └── robot.py           # Class Robot & Telemetry SDK
    └── control.py             # Contoh skrip kontrol otonom penghindar rintangan
```

---

## 🚀 Panduan Menjalankan Purwarupa

### Langkah 1: Jalankan Server Lokal & Jembatan WebSocket
Buka terminal PowerShell di folder `E:\projectMe\robozim` dan jalankan:
```powershell
python bridge.py
```
*Konsol akan menampilkan:*
```text
======================================================================
  ROBOZIM STUDIO - 3D ROBOTICS SIMULATOR BROKER
======================================================================
[HTTP] Web Simulator aktif di   -> http://localhost:8088
[WS]   WebSocket Broker siap di   -> ws://localhost:8765
======================================================================
```

### Langkah 2: Buka Simulator di Browser
Buka browser (Google Chrome, Edge, Firefox, atau Brave) dan kunjungi:
👉 **[http://localhost:8088](http://localhost:8088)**

Anda akan melihat viewport 3D dengan robot beroda biru, lengan kuning-hijau, rintangan balok dan silinder, serta indikator status `ZIG WASM NATIVE (60 FPS)`.

> **Catatan Kontrol Manual**: Anda dapat langsung menggerakkan robot di browser menggunakan keyboard:
> - **W / A / S / D**: Navigasi maju, mundur, belok kiri, belok kanan.
> - **I / K**: Naikkan / turunkan sendi bahu lengan.
> - **J / L**: Tekuk / rentangkan sendi siku lengan.
> - **R**: Reset posisi robot ke tengah arena.
> - **Mouse Drag**: Memutar sudut pandang kamera 3D orbit.

### Langkah 3: Jalankan Skrip Kontrol Otonom Python
Buka terminal baru di folder `E:\projectMe\robozim` dan jalankan:
```powershell
python client-py/control.py
```
**Apa yang Terjadi?**
1. Skrip Python langsung terhubung ke simulator via WebSocket (< 5ms).
2. Robot di browser akan mulai berpatroli secara mandiri dan menggerakkan capit lengannya.
3. Begitu sensor laser virtual mendeteksi rintangan (< 0.9 meter), engine Zig WASM mengirimkan telemetri balik ke Python, dan skrip Python secara otonom membelokkan roda untuk menghindari tabrakan.

---

## 🛠️ Kompilasi Ulang Engine Fisika Zig (Bila Ada Perubahan Kode)

Jika Anda memodifikasi kode fisika di `engine/src/main.zig`, kompilasi ulang dengan:
```powershell
zig build -Doptimize=ReleaseSmall
copy-item zig-out\bin\physics.wasm web\physics.wasm
```

---

## 📖 Contoh Penggunaan Python SDK

Developer dapat menulis skrip kontrol mereka sendiri hanya dengan beberapa baris kode:

```python
import asyncio
from robozim.robot import Robot

async def main():
    bot = Robot("127.0.0.1", 8765)
    await bot.connect()

    # 1. Atur kecepatan bodi (Linier m/s, Sudut rad/s)
    await bot.drive(linear_velocity=0.8, angular_velocity=0.5)

    # 2. Atur sudut sendi lengan (Bahu, Siku dalam radian)
    await bot.set_arm(shoulder_rad=0.78, elbow_rad=1.2)

    # 3. Baca telemetri sensor real-time
    sensors = bot.get_sensors()
    print(f"Posisi: ({sensors.x:.2f}, {sensors.y:.2f})")
    print(f"Sensor Jarak Depan: {sensors.dist_front:.2f} meter")
    print(f"Ujung Capit (End-Effector): ({sensors.end_effector_x:.2f}, {sensors.end_effector_z:.2f})")

    await asyncio.sleep(2.0)
    await bot.drive(0.0, 0.0) # Berhenti

if __name__ == "__main__":
    asyncio.run(main())
```

---

## 📜 Lisensi
Open-Source di bawah lisensi MIT.
