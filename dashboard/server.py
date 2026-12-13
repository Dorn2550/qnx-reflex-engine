#!/usr/bin/env python3
"""
Host bridge for the Deterministic Robot Collision & Thruster Reflex Engine.

    QNX node --UDP :5005 (JSON telemetry)--> server.py --WebSocket :8765--> browser
    browser  --WebSocket (commands)-------> server.py --UDP :5006---------> QNX node

It also serves index.html on http://127.0.0.1:8080 so the dashboard and
the WebSocket share an origin. Standard library + `websockets` only.

    pip install websockets
    python server.py                    # learns the QNX address from telemetry
    python server.py --qnx-ip 192.168.7.2
"""
import argparse
import asyncio
import functools
import http.server
import json
import os
import socket
import sys
import threading
import time

try:  # websockets >= 13: new asyncio implementation
    from websockets.asyncio.server import serve as ws_serve
except ImportError:  # websockets 10.1 .. 12
    from websockets import serve as ws_serve  # type: ignore

ALLOWED_COMMANDS = {"SPAWN_OBSTACLE", "TOGGLE_STRESS", "RESET_SIM"}
HERE = os.path.dirname(os.path.abspath(__file__))


class Bridge:
    def __init__(self, args):
        self.args = args
        self.clients = set()
        self.qnx_addr = (args.qnx_ip, args.cmd_port) if args.qnx_ip else None
        self.cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.packets = 0
        self.bad_packets = 0
        self.last_rx = 0.0
        self.rate = 0.0
        self._rate_count = 0
        self._rate_t0 = time.monotonic()

    # ---- QNX -> browser ------------------------------------------------
    def on_telemetry(self, data: bytes, addr):
        try:
            text = data.decode("utf-8")
            if not text.startswith("{"):
                raise ValueError("not a JSON object")
        except (UnicodeDecodeError, ValueError):
            self.bad_packets += 1
            return

        if not self.args.qnx_ip:
            learned = (addr[0], self.args.cmd_port)
            if learned != self.qnx_addr:
                self.qnx_addr = learned
                print(f"[bridge] telemetry from {addr[0]}:{addr[1]} -> commands go to "
                      f"{learned[0]}:{learned[1]}")

        self.packets += 1
        self._rate_count += 1
        self.last_rx = time.monotonic()
        self.broadcast(text)

    def broadcast(self, text: str):
        for ws in list(self.clients):
            asyncio.ensure_future(self._safe_send(ws, text))

    async def _safe_send(self, ws, text):
        try:
            await ws.send(text)
        except Exception:
            self.clients.discard(ws)

    # ---- browser -> QNX ------------------------------------------------
    def send_command(self, cmd: str) -> bool:
        if cmd not in ALLOWED_COMMANDS:
            return False
        if not self.qnx_addr:
            print(f"[bridge] {cmd} dropped: QNX address unknown (no telemetry yet, "
                  f"or pass --qnx-ip)")
            return False
        self.cmd_sock.sendto(cmd.encode("ascii"), self.qnx_addr)
        print(f"[bridge] -> {self.qnx_addr[0]}:{self.qnx_addr[1]}  {cmd}")
        return True

    def status(self) -> str:
        now = time.monotonic()
        dt = now - self._rate_t0
        if dt >= 1.0:
            self.rate = self._rate_count / dt
            self._rate_count = 0
            self._rate_t0 = now
        return json.dumps({
            "type": "bridge",
            "qnx": f"{self.qnx_addr[0]}:{self.qnx_addr[1]}" if self.qnx_addr else None,
            "pkts": self.packets,
            "bad": self.bad_packets,
            "rate": round(self.rate, 1),
            "age_ms": int((now - self.last_rx) * 1000) if self.last_rx else None,
        })


class TelemetryProtocol(asyncio.DatagramProtocol):
    def __init__(self, bridge: Bridge):
        self.bridge = bridge

    def datagram_received(self, data, addr):
        self.bridge.on_telemetry(data, addr)


def start_http(bind: str, port: int):
    handler = functools.partial(QuietHandler, directory=HERE)
    httpd = http.server.ThreadingHTTPServer((bind, port), handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    return httpd


class QuietHandler(http.server.SimpleHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()


async def main(args):
    bridge = Bridge(args)
    loop = asyncio.get_running_loop()

    await loop.create_datagram_endpoint(
        lambda: TelemetryProtocol(bridge),
        local_addr=(args.udp_bind, args.telem_port),
    )

    async def ws_handler(ws):
        bridge.clients.add(ws)
        try:
            await ws.send(bridge.status())
            async for raw in ws:
                cmd = raw
                try:
                    obj = json.loads(raw)
                    if isinstance(obj, dict):
                        cmd = str(obj.get("cmd", ""))
                except (ValueError, TypeError):
                    pass
                ok = bridge.send_command(str(cmd).strip().upper())
                await ws.send(json.dumps({"type": "ack", "cmd": cmd, "ok": ok}))
        except Exception:
            pass
        finally:
            bridge.clients.discard(ws)

    async def status_loop():
        while True:
            await asyncio.sleep(1.0)
            bridge.broadcast(bridge.status())

    start_http(args.bind, args.http_port)
    async with ws_serve(ws_handler, args.bind, args.ws_port):
        print("=" * 64)
        print(" QNX Reflex Engine - host bridge")
        print(f"  UDP telemetry in : {args.udp_bind}:{args.telem_port}")
        print(f"  UDP commands out : "
              f"{(args.qnx_ip + ':' + str(args.cmd_port)) if args.qnx_ip else 'auto (learned from telemetry)'}")
        print(f"  WebSocket        : ws://{args.bind}:{args.ws_port}")
        print(f"  Dashboard        : http://{args.bind}:{args.http_port}/")
        print("=" * 64)
        await status_loop()


def parse_args():
    p = argparse.ArgumentParser(description="QNX telemetry <-> WebSocket bridge")
    p.add_argument("--telem-port", type=int, default=5005, help="UDP port to receive telemetry")
    p.add_argument("--cmd-port", type=int, default=5006, help="UDP port the QNX node listens on")
    p.add_argument("--qnx-ip", default=None, help="QNX node IP (default: learn from telemetry)")
    p.add_argument("--udp-bind", default="0.0.0.0", help="interface for UDP telemetry")
    p.add_argument("--bind", default="127.0.0.1", help="interface for HTTP + WebSocket")
    p.add_argument("--ws-port", type=int, default=8765)
    p.add_argument("--http-port", type=int, default=8080)
    return p.parse_args()


if __name__ == "__main__":
    try:
        asyncio.run(main(parse_args()))
    except KeyboardInterrupt:
        print("\n[bridge] bye")
        sys.exit(0)
