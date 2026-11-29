#!/usr/bin/env python3
"""Minimal zero-dependency Python 3 client for Cisco Precision 60 (TTC8-07) over DORIC.

Connects directly to TCP port 13496 over TLS 1.2, reads the camera's 143-byte
DORIC introduction first, and mirrors the swapped interface hash sets back so it
works across Precision 60 firmware revisions without codec pairing or reflashing.

Examples:
    ./sample_control.py 192.168.1.50 status
    ./sample_control.py 192.168.1.50 goto --pan 0.25 --tilt 0.3 --zoom 0.2
    ./sample_control.py 192.168.1.50 drive --pan -1 --speed 5 --seconds 1.5
    ./sample_control.py 192.168.1.50 home --zoom-wide
    ./sample_control.py 192.168.1.50 sweep
"""

from __future__ import annotations

import argparse
import json
import select
import socket
import ssl
import sys
import time

DORIC_PORT = 13496
SALUTATION = b"DORIC\n\x1b"

SW_UPDATER_HASH = bytes.fromhex("142176358c1ef069ced27be3c1d796929737dbb56b479a29fcea1be6200bccfb")
SW_OBSERVER_HASH = bytes.fromhex("9bab1c04b4bb64fd14210e47561c87ca88d251ede373fe956452e729e314092c")


# ------------------------------------------------------------------ wire codec


def enc_uvar(v: int) -> bytes:
    out = [v & 0x7F]
    v >>= 7
    while v:
        out.append((v & 0x7F) | 0x80)
        v >>= 7
    return bytes(reversed(out))


def enc_svar(v: int) -> bytes:
    neg = v < 0
    m = -v if neg else v
    sign = 0x40 if neg else 0x00
    if m < 64:
        return bytes([sign | m])
    tail = []
    while m >= 64:
        tail.append(m & 0x7F)
        m >>= 7
    out = [0x80 | sign | m]
    for i, ch in enumerate(reversed(tail)):
        out.append(ch if i == len(tail) - 1 else (0x80 | ch))
    return bytes(out)


def dec_uvar(buf: bytes, off: int) -> tuple[int, int]:
    v = 0
    while True:
        b = buf[off]
        off += 1
        v = (v << 7) | (b & 0x7F)
        if not (b & 0x80):
            return v, off


def dec_svar(buf: bytes, off: int) -> tuple[int, int]:
    b = buf[off]
    off += 1
    neg = bool(b & 0x40)
    v = b & 0x3F
    while b & 0x80:
        b = buf[off]
        off += 1
        v = (v << 7) | (b & 0x7F)
    return (-v if neg else v), off


def dec_bytes(buf: bytes, off: int) -> tuple[bytes, int]:
    n, off = dec_uvar(buf, off)
    return buf[off : off + n], off + n


def enc_set(items: list[bytes]) -> bytes:
    return enc_uvar(len(items)) + b"".join(enc_uvar(len(it)) + it for it in items)


def encode_invocation(svc: int, obj: int, method_id: int, params: bytes = b"") -> bytes:
    body = enc_uvar(svc) + enc_uvar(obj) + enc_uvar(method_id) + params
    return enc_uvar(len(body)) + body


def encode_ptzf(
    pan: int | None = None,
    tilt: int | None = None,
    zoom: int | None = None,
    focus: int | None = None,
) -> bytes:
    return b"".join(
        (enc_svar(0) + b"\x00") if v is None else (enc_svar(v) + b"\x01")
        for v in (pan, tilt, zoom, focus)
    )


# ---------------------------------------------------------------------- client


class Precision60:
    def __init__(self, host: str, port: int = DORIC_PORT, timeout: float = 5.0) -> None:
        self.host = host
        self.port = port
        self.timeout = timeout
        self.sock: ssl.SSLSocket | None = None
        self.rx_buf = b""
        self.ctrl_svc = 1
        self.obs_svc = 1
        self.sw_upd_svc: int | None = None
        self.sw_obs_svc: int | None = None
        self.model: str | None = None
        self.caps = {
            "pan": (-3600, 3600),
            "tilt": (-650, 650),
            "zoom": (4128, 14864),
            "focus": (4096, 4890),
        }
        self.position: tuple[int, int, int, int] | None = None
        self.status: dict | None = None

    def __enter__(self) -> "Precision60":
        self.connect()
        return self

    def __exit__(self, *_exc) -> None:
        self.close()

    def _read_exact(self, n: int) -> bytes:
        assert self.sock is not None
        buf = b""
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise EOFError("camera closed connection")
            buf += chunk
        return buf

    def connect(self) -> None:
        ctx = ssl.create_default_context()
        ctx.check_hostname = False
        ctx.verify_mode = ssl.CERT_NONE
        ctx.set_ciphers("ALL:@SECLEVEL=0")

        raw = socket.create_connection((self.host, self.port), timeout=self.timeout)
        raw.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock = ctx.wrap_socket(raw, server_hostname=self.host.split("%", 1)[0])
        self.sock.settimeout(self.timeout)

        # 1. Read the camera's DORIC introduction first (dynamic hash negotiation).
        if self._read_exact(7) != SALUTATION:
            raise RuntimeError("invalid DORIC salutation from camera")
        flen = 0
        while True:
            b = self._read_exact(1)[0]
            flen = (flen << 7) | (b & 0x7F)
            if not (b & 0x80):
                break
        intro = self._read_exact(flen)

        off = 0
        cnt, off = dec_uvar(intro, off)
        cam_tx = []
        for _ in range(cnt):
            h, off = dec_bytes(intro, off)
            cam_tx.append(h)
        cnt, off = dec_uvar(intro, off)
        cam_rx = []
        for _ in range(cnt):
            h, off = dec_bytes(intro, off)
            cam_rx.append(h)

        self.sw_upd_svc = next((i for i, h in enumerate(cam_rx) if h == SW_UPDATER_HASH), None)
        self.sw_obs_svc = next((i for i, h in enumerate(cam_tx) if h == SW_OBSERVER_HASH), None)
        self.ctrl_svc = next(i for i, h in enumerate(cam_rx) if h != SW_UPDATER_HASH)
        self.obs_svc = next(i for i, h in enumerate(cam_tx) if h != SW_OBSERVER_HASH)

        # 2. Mirror the camera's swapped hash sets back.
        reply_body = enc_set(cam_rx) + enc_set(cam_tx)
        self.sock.sendall(SALUTATION + enc_uvar(len(reply_body)) + reply_body)

        # 3. Subscribe observers and query capabilities, status, and position.
        if self.sw_upd_svc is not None:
            self.sock.sendall(encode_invocation(self.sw_upd_svc, 1, 0x01, enc_uvar(1)))
        self.send_ctrl(0x01, enc_uvar(1))  # HalleyController.subscribe(1)
        self.send_ctrl(0x16)  # get_capabilities
        self.send_ctrl(0x14)  # get_status
        self.send_ctrl(0x15)  # get_position
        self.poll(1.0)

    def send_ctrl(self, method_id: int, params: bytes = b"") -> None:
        assert self.sock is not None
        self.sock.sendall(encode_invocation(self.ctrl_svc, 1, method_id, params))

    def poll(self, duration: float = 0.5) -> None:
        assert self.sock is not None
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            r, _, _ = select.select([self.sock], [], [], min(0.1, max(0.01, deadline - time.monotonic())))
            if not r:
                continue
            chunk = self.sock.recv(4096)
            if not chunk:
                break
            self.rx_buf += chunk
            self._drain_frames()

    def _drain_frames(self) -> None:
        off = 0
        while off < len(self.rx_buf):
            try:
                flen, o2 = dec_uvar(self.rx_buf, off)
            except IndexError:
                break
            if o2 + flen > len(self.rx_buf):
                break
            body = self.rx_buf[o2 : o2 + flen]
            off = o2 + flen
            bo = 0
            svc, bo = dec_uvar(body, bo)
            _oid, bo = dec_uvar(body, bo)
            mid, bo = dec_uvar(body, bo)
            params = body[bo:]

            if svc == self.sw_obs_svc and mid == 0x01:
                s, _ = dec_bytes(params, 0)
                self.model = s.decode("utf-8", errors="replace")
            elif svc == self.obs_svc and mid == 0x0B:
                self._parse_caps(params)
            elif svc == self.obs_svc and mid == 0x09 and len(params) >= 5:
                fm, u = dec_uvar(params, 2)
                self.status = {
                    "flipped": bool(params[0]),
                    "mirrored": bool(params[1]),
                    "focus_mode": fm,
                    "powered": bool(params[u]),
                    "upside_down": bool(params[u + 1]),
                }
            elif svc == self.obs_svc and mid == 0x0A:
                po = 0
                vals = []
                for _ in range(4):
                    v, po = dec_svar(params, po)
                    vals.append(v)
                self.position = (vals[0], vals[1], vals[2], vals[3])
        self.rx_buf = self.rx_buf[off:]

    def _parse_caps(self, params: bytes) -> None:
        # Compact 9-svar layout (older P60 builds)
        try:
            po = 0
            vals = []
            for _ in range(9):
                v, po = dec_svar(params, po)
                vals.append(v)
            if po == len(params) and vals[1] < vals[2] and vals[3] < vals[4]:
                self.caps = {
                    "pan": (vals[1], vals[2]),
                    "tilt": (vals[3], vals[4]),
                    "zoom": (vals[5], vals[6]),
                    "focus": (vals[7], vals[8]),
                }
                return
        except (IndexError, ValueError):
            pass
        # Extended HC9.15.0.11 layout (camera_id, serial, sw_id, 8 ranges)
        po = 0
        _, po = dec_svar(params, po)
        _, po = dec_bytes(params, po)
        sw, po = dec_bytes(params, po)
        self.model = sw.decode("utf-8", errors="replace")
        vals = []
        for _ in range(8):
            v, po = dec_svar(params, po)
            vals.append(v)
        self.caps = {
            "pan": (vals[0], vals[1]),
            "tilt": (vals[2], vals[3]),
            "zoom": (vals[4], vals[5]),
            "focus": (vals[6], vals[7]),
        }

    def get_position(self) -> tuple[int, int, int, int] | None:
        self.send_ctrl(0x15)
        self.poll(0.4)
        return self.position

    def set_ptzf(
        self,
        pan: int | None = None,
        tilt: int | None = None,
        zoom: int | None = None,
        focus: int | None = None,
    ) -> None:
        self.send_ctrl(0x13, encode_ptzf(pan, tilt, zoom, focus))

    def goto_norm(
        self,
        pan: float | None = None,
        tilt: float | None = None,
        zoom: float | None = None,
    ) -> None:
        """pan: -1 (left) .. +1 (right); tilt: -1 (down) .. +1 (up); zoom: 0 (wide) .. 1 (tele)."""
        pmin, pmax = self.caps["pan"]
        tmin, tmax = self.caps["tilt"]
        zmin, zmax = self.caps["zoom"]
        # Native P60 pan is +left / -right.
        np = round(pmin + ((-max(-1.0, min(1.0, pan)) + 1.0) / 2.0) * (pmax - pmin)) if pan is not None else None
        nt = round(tmin + ((max(-1.0, min(1.0, tilt)) + 1.0) / 2.0) * (tmax - tmin)) if tilt is not None else None
        nz = round(zmin + max(0.0, min(1.0, zoom)) * (zmax - zmin)) if zoom is not None else None
        self.set_ptzf(pan=np, tilt=nt, zoom=nz)

    def drive(self, pan_dir: int = 0, tilt_dir: int = 0, speed: int = 6) -> None:
        sp = max(1, min(15, speed))
        key = (1 if pan_dir > 0 else (-1 if pan_dir < 0 else 0), 1 if tilt_dir > 0 else (-1 if tilt_dir < 0 else 0))
        table = {
            (0, 0): (0x1F, b""),
            (-1, 0): (0x17, enc_svar(sp)),
            (1, 0): (0x18, enc_svar(sp)),
            (0, 1): (0x19, enc_svar(sp)),
            (0, -1): (0x1A, enc_svar(sp)),
            (-1, 1): (0x1B, enc_svar(sp) + enc_svar(sp)),
            (1, 1): (0x1C, enc_svar(sp) + enc_svar(sp)),
            (-1, -1): (0x1D, enc_svar(sp) + enc_svar(sp)),
            (1, -1): (0x1E, enc_svar(sp) + enc_svar(sp)),
        }
        mid, params = table[key]
        self.send_ctrl(mid, params)

    def zoom_drive(self, direction: int = 0, speed: int = 6) -> None:
        sp = max(1, min(15, speed))
        if direction > 0:
            self.send_ctrl(0x21, enc_svar(sp))
        elif direction < 0:
            self.send_ctrl(0x22, enc_svar(sp))
        else:
            self.send_ctrl(0x23)

    def close(self) -> None:
        if self.sock is not None:
            try:
                self.sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            self.sock.close()
            self.sock = None


def main() -> int:
    ap = argparse.ArgumentParser(description="Sample zero-dependency Cisco Precision 60 DORIC controller")
    ap.add_argument("camera", help="Camera IP or hostname")
    ap.add_argument("--port", type=int, default=DORIC_PORT)
    sub = ap.add_subparsers(dest="cmd", required=True)

    sub.add_parser("status", help="Print model, capabilities, status, and position")

    g = sub.add_parser("goto", help="Move to normalised pan (-1..1), tilt (-1..1), zoom (0..1)")
    g.add_argument("--pan", type=float)
    g.add_argument("--tilt", type=float)
    g.add_argument("--zoom", type=float)
    g.add_argument("--wait", type=float, default=1.5)

    d = sub.add_parser("drive", help="Continuous pan/tilt/zoom drive for --seconds")
    d.add_argument("--pan", type=int, default=0, help="-1=left, 0=stop, 1=right")
    d.add_argument("--tilt", type=int, default=0, help="-1=down, 0=stop, 1=up")
    d.add_argument("--zoom", type=int, default=0, help="-1=out, 0=stop, 1=in")
    d.add_argument("--speed", type=int, default=6)
    d.add_argument("--seconds", type=float, default=1.0)

    h = sub.add_parser("home", help="Center pan/tilt")
    h.add_argument("--zoom-wide", action="store_true")

    sub.add_parser("sweep", help="Run a visible left/right/up/down/zoom test sweep")
    sub.add_parser("osd-clear", help="Clear camera OSD")
    led = sub.add_parser("led", help="Set front call LED")
    led.add_argument("state", choices=["on", "off", "blink"])
    sub.add_parser("reboot", help="Reboot camera over DORIC")

    args = ap.parse_args()
    with Precision60(args.camera, args.port) as cam:
        if args.cmd == "status":
            print(json.dumps({"model": cam.model, "caps": cam.caps, "status": cam.status, "position": cam.position}, indent=2))
        elif args.cmd == "goto":
            cam.goto_norm(args.pan, args.tilt, args.zoom)
            time.sleep(max(0.0, args.wait))
            print("position:", cam.get_position())
        elif args.cmd == "drive":
            if args.pan or args.tilt:
                cam.drive(args.pan, args.tilt, args.speed)
            if args.zoom:
                cam.zoom_drive(args.zoom, args.speed)
            time.sleep(max(0.0, args.seconds))
            cam.drive(0, 0)
            cam.zoom_drive(0)
            print("position:", cam.get_position())
        elif args.cmd == "home":
            cam.set_ptzf(pan=0, tilt=0, zoom=cam.caps["zoom"][0] if args.zoom_wide else None)
            time.sleep(1.5)
            print("position:", cam.get_position())
        elif args.cmd == "sweep":
            for label, p, t, z in [
                ("Left + Up", -0.6, 0.7, 0.0),
                ("Right + Down", 0.6, -0.7, 0.0),
                ("Center + Zoom 50%", 0.0, 0.0, 0.5),
                ("Home + Wide", 0.0, 0.0, 0.0),
            ]:
                print(f"-> {label}", flush=True)
                cam.goto_norm(p, t, z)
                time.sleep(2.0)
                print("   pos =", cam.get_position(), flush=True)
        elif args.cmd == "osd-clear":
            cam.send_ctrl(0x0A)
        elif args.cmd == "led":
            cam.send_ctrl(0x0C, enc_uvar({"on": 0, "off": 1, "blink": 2}[args.state]))
        elif args.cmd == "reboot":
            cam.send_ctrl(0x11)
    return 0


if __name__ == "__main__":
    sys.exit(main())
