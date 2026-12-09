"""LiDAR sürücüleri: RPLIDAR (A1/A2/A3/C1) ve LDROBOT LD06/LD19 + demo.

Her biri tam bir 360° taramayı [(açı_derece, mesafe_mm, kalite), ...] olarak
`on_scan` geri çağrısına verir. Açı: 0° = LiDAR’ın önü, saat yönünde artar.
Bağlantı koparsa kendiliğinden yeniden dener.
"""
from __future__ import annotations

import glob
import logging
import math
import os
import struct
import threading
import time

log = logging.getLogger("lidar")

try:
    import serial
except Exception:
    serial = None


def find_lidar_port() -> str | None:
    if os.path.exists("/dev/rover-lidar"):          # tools/99-rover.rules
        return "/dev/rover-lidar"
    for p in sorted(glob.glob("/dev/serial/by-id/*")):
        n = p.lower()
        if "cp210" in n or "silicon_labs" in n:
            return p
    return None


class LidarBase(threading.Thread):
    def __init__(self, cfg: dict, on_scan):
        super().__init__(daemon=True, name="lidar")
        self.cfg = cfg
        self.on_scan = on_scan
        self.status = "başlatılıyor"
        self.connected = False
        self.port = ""
        self.scan_hz = 0.0
        self.points = 0
        self._halt = threading.Event()
        self._last_scan_t = 0.0

    def _emit(self, scan):
        now = time.monotonic()
        if self._last_scan_t:
            dt = now - self._last_scan_t
            if dt > 0:
                self.scan_hz = round(0.8 * self.scan_hz + 0.2 / dt, 1) if self.scan_hz else round(1 / dt, 1)
        self._last_scan_t = now
        self.points = sum(1 for p in scan if p[1] > 0)
        self.misses = len(scan) - self.points
        self.on_scan(scan)

    def _port(self):
        p = self.cfg.get("port", "auto")
        return find_lidar_port() if p in (None, "", "auto") else p

    def run(self):
        if serial is None:
            self.status = "pyserial yok"
            return
        while not self._halt.is_set():
            port = self._port()
            if not port or not os.path.exists(port):
                self.status, self.connected = "port bulunamadı", False
                self._halt.wait(2.0)
                continue
            try:
                self.port = port
                self._session(port)
            except Exception as e:
                if self.connected:
                    log.warning("LiDAR koptu: %s", e)
                self.status = f"hata: {e}"
            self.connected = False
            self._halt.wait(2.0)

    def stop(self):
        self._halt.set()

    def snapshot(self) -> dict:
        return {"type": self.cfg.get("type"), "connected": self.connected, "status": self.status,
                "port": self.port, "scan_hz": self.scan_hz, "points": self.points,
                "misses": getattr(self, "misses", 0)}


class RPLidar(LidarBase):
    SYNC = b"\xa5"

    def _cmd(self, s, cmd, payload=b""):
        if payload:
            pkt = bytes([0xA5, cmd, len(payload)]) + payload
            cs = 0
            for b in pkt:
                cs ^= b
            s.write(pkt + bytes([cs]))
        else:
            s.write(bytes([0xA5, cmd]))

    def _session(self, port):
        s = serial.Serial(port, self.cfg.get("baud", 115200), timeout=1)
        try:
            s.dtr = False                                   # A1: motoru çalıştır
            self._cmd(s, 0xF0, struct.pack("<H", 660))      # A2/A3: motor PWM (A1 yok sayar)
            self._cmd(s, 0x25)                              # varsa önceki taramayı durdur
            time.sleep(0.05)
            s.reset_input_buffer()
            self._cmd(s, 0x20)                              # SCAN
            desc = s.read(7)
            if len(desc) != 7 or desc[:2] != b"\xa5\x5a":
                raise IOError("RPLIDAR cevap vermedi (baud/port?)")
            self.connected, self.status = True, "tarıyor"
            log.info("RPLIDAR taramaya başladı: %s", port)
            scan, buf = [], b""
            last_data = time.monotonic()
            while not self._halt.is_set():
                chunk = s.read(max(5, s.in_waiting))
                if chunk:
                    last_data = time.monotonic()
                elif time.monotonic() - last_data > 2:
                    raise IOError("veri gelmiyor")
                buf += chunk
                i = 0
                while len(buf) - i >= 5:
                    b0, b1, b2, b3, b4 = buf[i:i + 5]
                    start = b0 & 1
                    if start == ((b0 >> 1) & 1) or not (b1 & 1):
                        i += 1          # senkron kaydı → bir bayt kaydır
                        continue
                    i += 5
                    if start and scan:
                        self._emit(scan)
                        scan = []
                    q = b0 >> 2
                    ang = ((b1 >> 1) | (b2 << 7)) / 64.0
                    dist = (b3 | (b4 << 8)) / 4.0
                    # dönüş gelmeyen örnekler de (mesafe 0) tutulur: SLAM "engel yok/bilinmiyor"u
                    # "örnek yok"tan ayırabilsin. Diğer kullanıcılar 0'ı zaten atlar.
                    scan.append((ang, dist if q > 0 else 0.0, q))
                buf = buf[i:]
        finally:
            try:
                self._cmd(s, 0x25)
                s.dtr = True                                # A1: motoru durdur
                s.close()
            except Exception:
                pass


def _crc8_table(poly=0x4D):
    t = []
    for i in range(256):
        c = i
        for _ in range(8):
            c = ((c << 1) ^ poly) & 0xFF if c & 0x80 else (c << 1) & 0xFF
        t.append(c)
    return t


_CRC8 = _crc8_table()


def ld06_crc(data: bytes) -> int:
    c = 0
    for b in data:
        c = _CRC8[(c ^ b) & 0xFF]
    return c


class LD06(LidarBase):
    """LDROBOT LD06 / LD19 (230400 baud, 47 baytlık paketler)."""

    def _session(self, port):
        s = serial.Serial(port, self.cfg.get("baud", 230400), timeout=1)
        try:
            self.connected, self.status = True, "tarıyor"
            buf, scan, last_ang = b"", [], None
            last_data = time.monotonic()
            while not self._halt.is_set():
                chunk = s.read(max(47, s.in_waiting))
                if chunk:
                    last_data = time.monotonic()
                elif time.monotonic() - last_data > 2:
                    raise IOError("veri gelmiyor")
                buf += chunk
                while len(buf) >= 47:
                    j = buf.find(b"\x54\x2c")
                    if j < 0:
                        buf = buf[-1:]
                        break
                    if len(buf) - j < 47:
                        buf = buf[j:]
                        break
                    p = buf[j:j + 47]
                    if ld06_crc(p[:46]) != p[46]:
                        buf = buf[j + 1:]      # sahte başlık → bir bayt ilerle
                        continue
                    buf = buf[j + 47:]
                    start = struct.unpack_from("<H", p, 4)[0] / 100.0
                    end = struct.unpack_from("<H", p, 42)[0] / 100.0
                    if start > 360 or end > 360:
                        continue
                    span = (end - start) % 360.0
                    for k in range(12):
                        d, conf = struct.unpack_from("<HB", p, 6 + 3 * k)
                        ang = (start + span * k / 11.0) % 360.0
                        if last_ang is not None and ang < last_ang - 180 and scan:
                            self._emit(scan)
                            scan = []
                        last_ang = ang
                        if d > 0 and conf > 0:
                            scan.append((ang, float(d), conf))
        finally:
            s.close()


class DemoLidar(LidarBase):
    """Sahte oda (arayüz denemesi için). pose_fn verilirse araç sürüldüğü yerden tarar
    (enkoder odometrisi: x ileri, y sol, yön saat yönü tersi); yoksa yavaşça sallanır."""

    pose_fn = None

    def run(self):
        self.connected, self.status, self.port = True, "DEMO (sahte)", "demo"
        t = 0.0
        while not self._halt.is_set():
            pose = self.pose_fn() if self.pose_fn else None
            if pose:
                px, py, yaw = pose
                px, py = max(-2.6, min(2.6, px)), max(-1.6, min(1.6, py))
            else:
                yaw = -0.15 * math.sin(t * 0.2)
                px, py = 0.6 * math.sin(t * 0.1), 0.0
            scan = []
            for i in range(360):
                a = yaw - math.radians(i)              # lidar açısı saat yönünde → dünya yönü
                dx, dy = math.cos(a), math.sin(a)
                best = 8000.0
                # 6x4 m oda (+ bir kutu)
                for (wx, wy, nx) in ((3.0, None, 1), (-3.0, None, 1), (None, 2.0, 0), (None, -2.0, 0)):
                    if nx and abs(dx) > 1e-6:
                        k = (wx - px) / dx
                    elif not nx and abs(dy) > 1e-6:
                        k = (wy - py) / dy
                    else:
                        continue
                    if 0 < k * 1000 < best:
                        best = k * 1000
                # kutu: merkez (1.5, 0.8), yarıçap 0.3
                cx, cy = 1.5 - px, 0.8 - py
                b = dx * cx + dy * cy
                c = cx * cx + cy * cy - 0.09
                disc = b * b - c
                if disc > 0 and b - math.sqrt(disc) > 0:
                    best = min(best, (b - math.sqrt(disc)) * 1000)
                ang = float(i)
                if self.cfg.get("demo_reverse"):          # test: ters takılı LiDAR taklidi
                    ang = (360.0 - ang) % 360.0
                scan.append((ang, best + (hash((i, int(t * 10))) % 20), 40))
            self._emit(scan)
            t += 0.15
            time.sleep(0.15)


def make_lidar(cfg: dict, on_scan, demo=False):
    if demo:
        return DemoLidar(cfg, on_scan)
    t = (cfg.get("type") or "none").lower()
    if not cfg.get("enabled", True) or t == "none":
        return None
    if t in ("ld06", "ld19"):
        return LD06(cfg, on_scan)
    return RPLidar(cfg, on_scan)
