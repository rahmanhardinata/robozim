#!/usr/bin/env python3
"""
robozim: Closed-Loop Waypoint Navigation (PID Odometry Controller)
Mendukung Klik Target di Browser 3D (Click-to-Goal) dan Rute Patroli Koordinat Otonom.
"""

import asyncio
import math
import sys
import os

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from robozim.robot import Robot

# Daftar rute waypoint patroli default (bila belum ada klik di browser)
DEFAULT_PATROL = [
    (1.5, 1.5),
    (-1.5, 1.5),
    (-1.5, -1.5),
    (1.5, -1.5),
    (0.0, 0.0)
]

def normalize_angle(angle: float) -> float:
    """Menjaga rentang sudut selalu di antara [-pi, +pi]"""
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle

async def run_waypoint_navigator():
    bot = Robot("127.0.0.1", 8765)

    print("=" * 70)
    print("  ROBOZIM - CLOSED-LOOP WAYPOINT NAVIGATION (PID CONTROLLER)")
    print("=" * 70)
    print("Menghubungkan ke simulator...")

    try:
        await bot.connect()
    except Exception as e:
        print(f"✗ Gagal terhubung ke simulator: {e}")
        print("Pastikan 'python bridge.py' sedang berjalan!")
        return

    print("✓ Terhubung!")
    print("TIP: Klik di mana saja pada lantai 3D browser untuk mengirim target baru!")
    print("Tekan Ctrl+C untuk berhenti.\n")

    current_idx = 0
    t = 0.0

    try:
        while True:
            t += 0.05
            sensors = bot.get_sensors()

            # 1. Cek apakah pengguna mengklik target baru di browser
            user_goal = bot.get_goal()
            if user_goal:
                target_x, target_y = user_goal
                goal_source = "KLIK BROWSER"
            else:
                target_x, target_y = DEFAULT_PATROL[current_idx]
                goal_source = f"PATROLI #{current_idx + 1}"

            # 2. Hitung Eror Jarak dan Heading
            dx = target_x - sensors.x
            dy = target_y - sensors.y
            dist_to_goal = math.hypot(dx, dy)
            target_heading = math.atan2(dy, dx)
            heading_err = normalize_angle(target_heading - sensors.theta)

            # 3. Cek apakah sudah sampai di target (toleransi 0.22 meter)
            if dist_to_goal < 0.22:
                # Target Tercapai!
                await bot.drive(0.0, 0.0)
                # Lambaikan capit lengan sebagai tanda perayaan
                await bot.set_arm(0.8 * math.sin(t * 8.0), 1.0)
                print(f"\n🎯 [WAYPOINT TERCAPAI] Berhasil tiba di ({target_x:.2f}, {target_y:.2f})m!")

                if user_goal:
                    bot.clear_goal()
                else:
                    current_idx = (current_idx + 1) % len(DEFAULT_PATROL)

                await asyncio.sleep(1.0)
                continue

            # 4. Kontroler Kemudi Proporsional & Proteksi Tabrakan Rintangan
            front = sensors.dist_front
            left = sensors.dist_left
            right = sensors.dist_right

            if front < 0.75:
                # Override darurat: Ada rintangan di depan jalur menuju target
                v_lin = 0.15
                v_ang = 2.4 if left > right else -2.4
                status = "MENGHINDAR RINTANGAN"
                arm_sh = 0.7
                arm_el = 1.2
            elif abs(heading_err) > 0.75:
                # Eror sudut besar (> 43°) -> Putar badan di tempat terlebih dahulu
                v_lin = 0.08
                v_ang = max(-2.4, min(2.4, heading_err * 2.8))
                status = "MENYESUAIKAN HEADING"
                arm_sh = 0.2
                arm_el = 0.4
            else:
                # Menuju target secara mulus (Kecepatan berkurang saat mendekat)
                v_lin = max(0.3, min(0.95, dist_to_goal * 0.85))
                v_ang = max(-2.0, min(2.0, heading_err * 2.2))
                status = "MENUJU TARGET"
                arm_sh = 0.2 * math.sin(t * 2.0)
                arm_el = 0.3 * math.cos(t * 2.0)

            # Kirim perintah gerak
            await bot.drive(v_lin, v_ang)
            await bot.set_arm(arm_sh, arm_el)

            # Cetak telemetri
            if int(t * 20) % 3 == 0:
                print(
                    f"\r[{status: <21}] Target [{goal_source}]: ({target_x: >5.2f}, {target_y: >5.2f})m "
                    f"| Sisa Jarak: {dist_to_goal: >4.2f}m, Eror Sudut: {math.degrees(heading_err): >5.1f}° "
                    f"| Pose: ({sensors.x: >5.2f}, {sensors.y: >5.2f})m",
                    end="",
                    flush=True
                )

            await asyncio.sleep(0.05)

    except KeyboardInterrupt:
        print("\n\n[robozim] Menghentikan navigasi...")
        await bot.drive(0.0, 0.0)
        await bot.set_arm(0.0, 0.0)
        await bot.close()
        print("✓ Navigator berhenti aman.")

if __name__ == "__main__":
    asyncio.run(run_waypoint_navigator())
