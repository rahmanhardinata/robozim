#!/usr/bin/env python3
"""
robozim: Autonomous Obstacle Avoidance & Arm Scanner Controller
Contoh skrip developer untuk menguji loop kendali robotika real-time.
"""

import asyncio
import math
import sys
import os

# Tambahkan path client-py agar modul robozim bisa diimpor langsung
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from robozim.robot import Robot

async def autonomous_mission():
    bot = Robot("127.0.0.1", 8765)

    print("==================================================================")
    print("  ROBOZIM STUDIO - SKRIP KONTROL OTONOM DEVELOPER (PYTHON)")
    print("==================================================================")
    print("Menghubungkan ke simulator...")

    try:
        await bot.connect()
    except Exception as e:
        print(f"✗ Gagal terhubung ke simulator: {e}")
        print("Pastikan Anda sudah menjalankan 'python bridge.py' terlebih dahulu!")
        return

    # Reset posisi robot ke titik awal
    await bot.reset(0.0, 0.0, 0.0)
    await asyncio.sleep(0.5)

    print("✓ Robot terhubung! Memulai patroli otonom...")
    print("Tekan Ctrl+C di terminal ini untuk berhenti.\n")

    t = 0.0
    # State Machine Variables
    mode = "CRUISE"  # "CRUISE", "AVOID", "BACKUP"
    turn_direction = 1.0  # +1.0 (Kiri) atau -1.0 (Kanan)
    avoid_lock_ticks = 0
    backup_ticks = 0

    try:
        while True:
            t += 0.05
            sensors = bot.get_sensors()

            front = sensors.dist_front
            left = sensors.dist_left
            right = sensors.dist_right

            # -----------------------------------------------------------------
            # 1. State Machine Pengambilan Keputusan Otonom
            # -----------------------------------------------------------------
            # A. KONDISI TERPOJOK / TERLALU DEKAT -> Mode BACKUP (Mundur)
            if front < 0.45 and mode != "BACKUP":
                mode = "BACKUP"
                backup_ticks = 16  # Mundur selama ~0.8 detik
                turn_direction = 1.0 if left > right else -1.0

            # B. KONDISI RINTANGAN DI DEPAN -> Mode AVOID (Belok Tegas)
            elif (front < 1.05 or left < 0.45 or right < 0.45) and mode == "CRUISE":
                mode = "AVOID"
                # KOMITMEN ARAH: Kunci arah belok minimal 18 ticks (~0.9 detik)
                # agar robot tidak ragu-ragu / bolak-balik belok kiri-kanan
                avoid_lock_ticks = 18
                if left > right:
                    turn_direction = 1.0  # Belok kiri
                else:
                    turn_direction = -1.0  # Belok kanan

            # -----------------------------------------------------------------
            # 2. Eksekusi Gerakan Berdasarkan State Aktif
            # -----------------------------------------------------------------
            if mode == "BACKUP":
                backup_ticks -= 1
                v_lin = -0.35
                v_ang = turn_direction * 1.6
                status = f"MUNDUR DARURAT ({'KIRI' if turn_direction > 0 else 'KANAN'})"
                arm_sh = 0.9
                arm_el = 1.4

                if backup_ticks <= 0:
                    mode = "AVOID"
                    avoid_lock_ticks = 16

            elif mode == "AVOID":
                if avoid_lock_ticks > 0:
                    avoid_lock_ticks -= 1

                # Belok tegas dengan kecepatan sudut tinggi
                v_lin = 0.20
                v_ang = turn_direction * 2.5
                status = f"MENGHINDAR ({'BELOK KIRI' if turn_direction > 0 else 'BELOK KANAN'})"
                arm_sh = 0.7
                arm_el = 1.0

                # Histeresis: Hanya kembali ke patroli jika depan sudah benar-benar lapang (>1.6m)
                # DAN masa kunci komitmen arah sudah habis (avoid_lock_ticks == 0)
                if front > 1.60 and avoid_lock_ticks == 0 and left > 0.6 and right > 0.6:
                    mode = "CRUISE"

            else:  # CRUISE (Patroli Jalur Bersih)
                # Maju cepat dengan stabilisasi posisi di tengah lorong
                side_diff = left - right
                # Koreksi halus agar tetap di tengah
                v_ang = math.tanh(side_diff * 0.5)
                v_lin = 0.85

                # Animasikan lengan memindai secara dinamis
                arm_sh = 0.25 * math.sin(t * 2.2)
                arm_el = 0.35 * math.cos(t * 2.2)
                status = "PATROLI JALUR BERSIH"

            # Kirim perintah kendali ke engine WebAssembly
            await bot.drive(v_lin, v_ang)
            await bot.set_arm(arm_sh, arm_el)

            # Tampilkan telemetri di konsol tiap ~200ms
            if int(t * 20) % 4 == 0:
                print(
                    f"\r[{status: <24}] "
                    f"Pose: ({sensors.x: >5.2f}, {sensors.y: >5.2f})m "
                    f"| Jarak Dpn: {front: >4.2f}m, Kiri: {left: >4.2f}m, Kanan: {right: >4.2f}m "
                    f"| End-Effector: ({sensors.end_effector_x: >4.2f}, {sensors.end_effector_z: >4.2f})m",
                    end="",
                    flush=True
                )

            await asyncio.sleep(0.05)

    except KeyboardInterrupt:
        print("\n\n[robozim] Menghentikan robot secara aman...")
        await bot.drive(0.0, 0.0)
        await bot.set_arm(0.0, 0.0)
        await bot.close()
        print("✓ Misi selesai. Robot diparkir.")

if __name__ == "__main__":
    asyncio.run(autonomous_mission())
