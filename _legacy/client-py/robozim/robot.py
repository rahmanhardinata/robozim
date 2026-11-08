"""
robozim.robot: Client API Pengendali Robotika
Didesain ultra-ringan dengan latensi <5ms menggunakan Python Standard Library (Zero-Dependency).
"""

import asyncio
import base64
import json
import os
import struct
from dataclasses import dataclass
from typing import Optional, Callable

@dataclass
class Telemetry:
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0
    v_linear: float = 0.0
    dist_front: float = 5.0
    dist_left: float = 5.0
    dist_right: float = 5.0
    arm_shoulder: float = 0.0
    arm_elbow: float = 0.0
    end_effector_x: float = 0.0
    end_effector_z: float = 0.28

class Robot:
    def __init__(self, host: str = "127.0.0.1", port: int = 8765):
        self.host = host
        self.port = port
        self.reader: Optional[asyncio.StreamReader] = None
        self.writer: Optional[asyncio.StreamWriter] = None
        self.telemetry: Telemetry = Telemetry()
        self.connected = False
        self._listener_task: Optional[asyncio.Task] = None
        self.on_telemetry: Optional[Callable[[Telemetry], None]] = None
        self.target_goal: Optional[tuple[float, float]] = None

    async def connect(self):
        """Membuka koneksi WebSocket ke simulator RoboSim"""
        self.reader, self.writer = await asyncio.open_connection(self.host, self.port)

        # RFC 6455 Client Handshake
        key = base64.b64encode(os.urandom(16)).decode("utf-8")
        req = (
            f"GET / HTTP/1.1\r\n"
            f"Host: {self.host}:{self.port}\r\n"
            f"Upgrade: websocket\r\n"
            f"Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\n"
            f"Sec-WebSocket-Version: 13\r\n\r\n"
        )
        self.writer.write(req.encode("utf-8"))
        await self.writer.drain()

        # Baca respon 101 Switching Protocols
        resp = b""
        while b"\r\n\r\n" not in resp:
            chunk = await self.reader.read(1024)
            if not chunk:
                raise ConnectionError("Gagal menyambung ke WebSocket RoboSim Studio.")
            resp += chunk

        self.connected = True
        # Identifikasikan diri sebagai kontroler
        await self._send_json({"role": "controller"})

        # Mulai background task penerima telemetri
        self._listener_task = asyncio.create_task(self._listen_loop())
        print(f"✓ [robozim] Terhubung ke simulator di {self.host}:{self.port}")

    async def _send_json(self, data: dict):
        if not self.connected or not self.writer:
            return

        payload = json.dumps(data).encode("utf-8")
        length = len(payload)

        # RFC 6455 Client-to-Server Masked Frame
        mask = os.urandom(4)
        masked_payload = bytearray(length)
        for i in range(length):
            masked_payload[i] = payload[i] ^ mask[i % 4]

        # Byte 0: 0x81 (FIN + Text), Byte 1: 0x80 | length (Masked)
        if length <= 125:
            header = bytes([0x81, 0x80 | length])
        elif length <= 65535:
            header = bytes([0x81, 0x80 | 126]) + struct.pack(">H", length)
        else:
            header = bytes([0x81, 0x80 | 127]) + struct.pack(">Q", length)

        try:
            self.writer.write(header + mask + masked_payload)
            await self.writer.drain()
        except Exception:
            self.connected = False

    async def _listen_loop(self):
        try:
            while self.connected and self.reader:
                head = await self.reader.readexactly(2)
                b1, b2 = head[0], head[1]
                payload_len = b2 & 0x7F

                if payload_len == 126:
                    data = await self.reader.readexactly(2)
                    payload_len = struct.unpack(">H", data)[0]
                elif payload_len == 127:
                    data = await self.reader.readexactly(8)
                    payload_len = struct.unpack(">Q", data)[0]

                raw = await self.reader.readexactly(payload_len)
                txt = raw.decode("utf-8", errors="ignore")

                try:
                    data = json.loads(txt)
                    if data.get("type") == "goal_waypoint":
                        self.target_goal = (float(data["x"]), float(data["y"]))
                        print(f"\n[robozim] Target Waypoint baru dari klik browser: ({self.target_goal[0]:.2f}, {self.target_goal[1]:.2f})m")
                        continue

                    self.telemetry = Telemetry(
                        x=data.get("x", 0.0),
                        y=data.get("y", 0.0),
                        theta=data.get("theta", 0.0),
                        v_linear=data.get("v_linear", 0.0),
                        dist_front=data.get("dist_front", 5.0),
                        dist_left=data.get("dist_left", 5.0),
                        dist_right=data.get("dist_right", 5.0),
                        arm_shoulder=data.get("arm_shoulder", 0.0),
                        arm_elbow=data.get("arm_elbow", 0.0),
                        end_effector_x=data.get("end_effector_x", 0.0),
                        end_effector_z=data.get("end_effector_z", 0.28),
                    )
                    if self.on_telemetry:
                        self.on_telemetry(self.telemetry)
                except Exception:
                    pass

        except Exception:
            self.connected = False

    async def drive(self, linear_velocity: float, angular_velocity: float):
        """
        Mengatur kecepatan pergerakan bodi robot.
        :param linear_velocity: Maju/Mundur dalam m/s (misal: 0.8)
        :param angular_velocity: Putar dalam rad/s (misal: 1.5 belok kiri, -1.5 belok kanan)
        """
        await self._send_json({
            "type": "cmd_drive",
            "linear": float(linear_velocity),
            "angular": float(angular_velocity)
        })

    async def set_wheel_speeds(self, left_rad_per_sec: float, right_rad_per_sec: float):
        """Mengatur kecepatan masing-masing roda secara langsung (rad/s)"""
        await self._send_json({
            "type": "cmd_wheels",
            "left": float(left_rad_per_sec),
            "right": float(right_rad_per_sec)
        })

    async def set_arm(self, shoulder_rad: float, elbow_rad: float):
        """
        Mengatur sudut sendi lengan artikulasi 2-DOF.
        :param shoulder_rad: Sudut bahu [-1.57 s.d. +1.57 radian]
        :param elbow_rad: Sudut siku [-2.2 s.d. +2.2 radian]
        """
        await self._send_json({
            "type": "cmd_arm",
            "shoulder": float(shoulder_rad),
            "elbow": float(elbow_rad)
        })

    async def reset(self, x: float = 0.0, y: float = 0.0, theta: float = 0.0):
        """Mereset posisi robot ke koordinat tertentu"""
        await self._send_json({
            "type": "cmd_reset",
            "x": float(x),
            "y": float(y),
            "theta": float(theta)
        })

    def get_sensors(self) -> Telemetry:
        """Mengambil data telemetri sensor terbaru"""
        return self.telemetry

    def get_goal(self) -> Optional[tuple[float, float]]:
        """Mengambil koordinat target waypoint yang diklik dari browser (jika ada)"""
        return self.target_goal

    def clear_goal(self):
        """Menghapus target waypoint yang telah tercapai"""
        self.target_goal = None

    async def close(self):
        """Menutup koneksi"""
        self.connected = False
        if self._listener_task:
            self._listener_task.cancel()
        if self.writer:
            self.writer.close()
