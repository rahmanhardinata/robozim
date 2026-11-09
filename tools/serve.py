#!/usr/bin/env python3
"""Developer server for the web viewer: serves web/ AND compiles models on request.

    python tools/serve.py [port]          (default 8765, localhost only)

Why it exists: MuJoCo's model compiler (XML -> MJB) cannot run in WebAssembly, so the "New project" builder
POSTs its MJCF text to /compile; this server runs the native `mjcompile` (zig build mjcompile) on it and
returns the MJB bytes. Everything else is plain static file serving, like `python -m http.server`.
Standard library only.
"""
import http.server
import json
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
MAX_BODY = 1_000_000  # bytes of MJCF; a project is a few KB


def find_mjcompile():
    for name in ("mjcompile.exe", "mjcompile"):
        p = ROOT / "zig-out" / "bin" / name
        if p.exists():
            return p
    return None


class Handler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(ROOT / "web"), **kwargs)

    def end_headers(self):
        self.send_header("Cache-Control", "no-cache")  # during development a reload must pick up edits
        super().end_headers()

    def reply_json(self, code, obj):
        body = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        if self.path != "/compile":
            self.send_error(404, "only /compile accepts POST")
            return
        length = int(self.headers.get("Content-Length") or 0)
        if length <= 0 or length > MAX_BODY:
            self.reply_json(413, {"error": f"model text must be 1..{MAX_BODY} bytes"})
            return
        mjcf = self.rfile.read(length)
        exe = find_mjcompile()
        if exe is None:
            self.reply_json(500, {"error": "mjcompile is not built: run `zig build mjcompile` first"})
            return
        with tempfile.TemporaryDirectory() as tmp:
            src, out = Path(tmp) / "model.xml", Path(tmp) / "model.mjb"
            src.write_bytes(mjcf)
            try:
                run = subprocess.run([str(exe), str(src), str(out)], capture_output=True, text=True, timeout=30)
            except subprocess.TimeoutExpired:
                self.reply_json(500, {"error": "the compiler took more than 30 s"})
                return
            if run.returncode != 0 or not out.exists():
                msg = (run.stderr or run.stdout).strip() or "compile failed"
                self.reply_json(400, {"error": msg.replace(str(src), "model.xml")})
                return
            data = out.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", "application/octet-stream")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)


def main():
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8765
    with http.server.ThreadingHTTPServer(("127.0.0.1", port), Handler) as httpd:
        exe = find_mjcompile()
        print(f"viewer: http://localhost:{port}   (compiler: {exe if exe else 'NOT BUILT, run zig build mjcompile'})")
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
