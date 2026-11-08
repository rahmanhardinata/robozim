#!/usr/bin/env python3
"""
robozim: Local Hub & WebSocket Broker
Zero-dependency HTTP Server & RFC 6455 WebSocket Broker menggunakan Python Standard Library.
Menyajikan 3D Web Visualizer dan menghubungkan skrip kontrol Python ke browser simulator.
"""

import asyncio
import base64
import hashlib
import http.server
import json
import os
import socket
import socketserver
import struct
import threading
import time
from typing import Set

CANDIDATE_HTTP_PORTS = [8088, 8008, 5000, 3000, 8888, 8082, 8085]
DEFAULT_WS_PORT = 8765
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

class ReusableTCPServer(socketserver.TCPServer):
    allow_reuse_address = True

def find_available_http_port() -> int:
    """Mencari port HTTP bebas yang tidak diblokir Windows Hyper-V / NAT (WinError 10013 / 10048)"""
    for port in CANDIDATE_HTTP_PORTS:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                s.bind(("127.0.0.1", port))
                return port
            except OSError:
                continue
    return 8088

def find_available_ws_port(start_port: int = 8765) -> int:
    """Mencari port WebSocket yang bebas"""
    for port in range(start_port, start_port + 10):
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            try:
                s.bind(("127.0.0.1", port))
                return port
            except OSError:
                continue
    return start_port

# ------------------------------------------------------------- 1. HTTP Server Statis
def run_http_server(port: int):
    base_dir = os.path.dirname(os.path.abspath(__file__))
    web_dir = os.path.join(base_dir, "web")

    class QuietHTTPHandler(http.server.SimpleHTTPRequestHandler):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, directory=web_dir, **kwargs)

        def log_message(self, format, *args):
            pass

    try:
        with ReusableTCPServer(("127.0.0.1", port), QuietHTTPHandler) as httpd:
            print(f"[HTTP] Web Simulator aktif di   -> http://localhost:{port}")
            httpd.serve_forever()
    except Exception as e:
        print(f"[HTTP] Gagal menjalankan HTTP server pada port {port}: {e}")

# ------------------------------------------------------------- 2. Pure-Python WebSocket Server
class PureWebSocketConnection:
    def __init__(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
        self.reader = reader
        self.writer = writer
        self.role = None
        self.closed = False

    async def handshake(self) -> bool:
        request = b""
        while b"\r\n\r\n" not in request:
            chunk = await self.reader.read(1024)
            if not chunk:
                return False
            request += chunk

        lines = request.decode("utf-8", errors="ignore").split("\r\n")
        headers = {}
        for line in lines[1:]:
            if ": " in line:
                k, v = line.split(": ", 1)
                headers[k.lower()] = v

        key = headers.get("sec-websocket-key")
        if not key:
            return False

        # Hitung Sec-WebSocket-Accept berdasarkan RFC 6455
        accept_raw = hashlib.sha1((key + WS_GUID).encode("utf-8")).digest()
        accept_str = base64.b64encode(accept_raw).decode("utf-8")

        response = (
            "HTTP/1.1 101 Switching Protocols\r\n"
            "Upgrade: websocket\r\n"
            "Connection: Upgrade\r\n"
            f"Sec-WebSocket-Accept: {accept_str}\r\n\r\n"
        )
        self.writer.write(response.encode("utf-8"))
        await self.writer.drain()
        return True

    async def read_frame(self) -> str:
        head = await self.reader.readexactly(2)
        b1, b2 = head[0], head[1]
        opcode = b1 & 0x0F
        masked = (b2 & 0x80) != 0
        payload_len = b2 & 0x7F

        if opcode == 0x08:  # Close frame
            self.closed = True
            return None

        if payload_len == 126:
            data = await self.reader.readexactly(2)
            payload_len = struct.unpack(">H", data)[0]
        elif payload_len == 127:
            data = await self.reader.readexactly(8)
            payload_len = struct.unpack(">Q", data)[0]

        mask = await self.reader.readexactly(4) if masked else None
        payload = await self.reader.readexactly(payload_len)

        if mask:
            unmasked = bytearray(payload_len)
            for i in range(payload_len):
                unmasked[i] = payload[i] ^ mask[i % 4]
            return unmasked.decode("utf-8", errors="ignore")
        return payload.decode("utf-8", errors="ignore")

    async def send_text(self, text: str):
        if self.closed:
            return
        payload = text.encode("utf-8")
        length = len(payload)

        # Frame Text: 0x81
        if length <= 125:
            header = bytes([0x81, length])
        elif length <= 65535:
            header = bytes([0x81, 126]) + struct.pack(">H", length)
        else:
            header = bytes([0x81, 127]) + struct.pack(">Q", length)

        try:
            self.writer.write(header + payload)
            await self.writer.drain()
        except Exception:
            self.closed = True

class WebSocketBroker:
    def __init__(self):
        self.simulators: Set[PureWebSocketConnection] = set()
        self.controllers: Set[PureWebSocketConnection] = set()

    async def handle_client(self, reader: asyncio.StreamReader, writer: asyncio.StreamWriter):
        conn = PureWebSocketConnection(reader, writer)
        if not await conn.handshake():
            writer.close()
            return

        try:
            # Pesan pertama adalah handshake peran (role)
            init_msg = await conn.read_frame()
            if not init_msg:
                return

            data = json.loads(init_msg)
            conn.role = data.get("role", "controller")

            if conn.role == "simulator":
                self.simulators.add(conn)
                print("✓ [BROKER] Simulator 3D (Browser) terhubung!")
            else:
                self.controllers.add(conn)
                print("✓ [BROKER] Skrip Kontrol (Python) terhubung!")

            # Router pesan dua arah
            while not conn.closed:
                msg = await conn.read_frame()
                if msg is None:
                    break

                if conn.role == "simulator":
                    # Broadcast telemetri dari simulator ke seluruh kontroler Python
                    for ctrl in list(self.controllers):
                        await ctrl.send_text(msg)
                else:
                    # Broadcast perintah dari Python ke simulator
                    for sim in list(self.simulators):
                        await sim.send_text(msg)

        except Exception as e:
            pass
        finally:
            if conn.role == "simulator":
                self.simulators.discard(conn)
                print("✗ [BROKER] Simulator 3D terputus.")
            else:
                self.controllers.discard(conn)
                print("✗ [BROKER] Skrip Kontrol terputus.")
            try:
                writer.close()
            except Exception:
                pass

async def main():
    print("=" * 70)
    print("  ROBOZIM STUDIO - 3D ROBOTICS SIMULATOR BROKER")
    print("=" * 70)

    # Cari port bebas otomatis untuk menghindari WinError 10048 / 10013
    http_port = find_available_http_port()
    ws_port = find_available_ws_port()

    # Jalankan HTTP server di thread terpisah
    http_thread = threading.Thread(target=run_http_server, args=(http_port,), daemon=True)
    http_thread.start()
    time.sleep(0.1)

    # Jalankan WebSocket server
    broker = WebSocketBroker()
    server = await asyncio.start_server(broker.handle_client, "127.0.0.1", ws_port)
    print(f"[WS]   WebSocket Broker siap di   -> ws://localhost:{ws_port}")
    print("=" * 70)
    print("Langkah Penggunaan:")
    print(f"1. Buka browser Anda: http://localhost:{http_port}")
    if ws_port != DEFAULT_WS_PORT:
        print(f"   (Catatan: WebSocket berjalan di port alternatif {ws_port})")
    print("2. Jalankan skrip kontrol: python client-py/control.py")
    print("=" * 70)

    async with server:
        await server.serve_forever()

if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\n[HUB] Menghentikan server...")
