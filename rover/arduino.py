"""Arduino Mega (AGV, 2×BTS7960) bağlantısı — USB ya da GPIO seri, otomatik port bulma ve yeniden bağlanma.

Arduino yokken program çalışmaya devam eder; motor komutları hesaplanır ve
arayüzde "simülasyon" olarak gösterilir. Arduino takıldığında kendiliğinden bağlanır.
"""
from __future__ import annotations

import glob
import math
import logging
import os
import threading
import time

from . import proto

log = logging.getLogger("arduino")

try:
    import serial
except Exception:
    serial = None


def candidate_ports(exclude: set[str]) -> list[str]:
    byid = (["/dev/rover-arduino"] if os.path.exists("/dev/rover-arduino") else []) + sorted(glob.glob("/dev/serial/by-id/*"))
    # Arduino adı geçenler önce
    byid.sort(key=lambda p: (0 if "arduino" in p.lower() else 1, p))
    out, seen = [], set()
    # LiDAR’ların USB çeviricisi (CP210x) Arduino değildir — gerçek yolunu da atla
    skip = {os.path.realpath(p) for p in byid if "cp210" in p.lower() or "silicon_labs" in p.lower()}
    if os.path.exists("/dev/rover-lidar"):
        skip.add(os.path.realpath("/dev/rover-lidar"))
    # GPIO UART (Pi pin 8/10): raspi-config ile seri port açıldıysa /dev/serial0 olur
    gpio = ["/dev/serial0"] if os.path.exists("/dev/serial0") else []
    for p in byid + sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*")) + gpio:
        real = os.path.realpath(p)
        if real in seen or real in exclude or p in exclude or real in skip:
            continue
        seen.add(real)
        out.append(p)
    return out


class ArduinoLink(threading.Thread):
    def __init__(self, cfg: dict, get_pwm, exclude_ports=(), on_reset=None, odom=None):
        self.odom = odom          # enkoder ($C) gelirse hız/odometri buraya işlenir
        self.on_reset = on_reset or (lambda: None)   # Mega (yeniden) başladı → kontrol nötr beklesin
        super().__init__(daemon=True, name="arduino")
        self.cfg = cfg
        self.get_pwm = get_pwm
        self.exclude = set(cfg.get("exclude_ports") or [])
        for p in exclude_ports:
            if p:
                self.exclude.add(p)
                self.exclude.add(os.path.realpath(p))
        self.ser = None
        self.port = ""
        self.connected = False
        self.status = "pyserial yok" if serial is None else "aranıyor"
        self.version = ""
        self.telemetry = {}
        self.last_rx = 0.0
        self.rtt_ms = None
        self.tx_count = 0
        self.rx_errors = 0
        self._ping_n = 0
        self._ping_sent = {}
        self._halt = threading.Event()
        self.demo = False
        self._warned = {}   # port → son uyarı zamanı (log'u boğmamak için)
        # Yalnızca bu kimliği söyleyen Mega sürülür (yanlış karta yanlış kod gitmesin)
        self.expect_id = str(cfg.get("expect_id") or "AGV_MEGA")
        self.hold = False          # True: portu bırak, bağlanma (Mega güncellenirken)
        self.last_c = ""           # son ham enkoder satırı ($C,...) — arayüzde canlı gösterilir
        self.c_count = 0
        self.c_hz = 0.0
        self._c_t0 = time.monotonic()

    # ---- bağlantı ----------------------------------------------------
    def _handshake(self, port: str):
        s = serial.Serial(port, self.cfg.get("baud", 115200), timeout=0.05, write_timeout=0.5,
                          exclusive=True)          # başka bir program aynı portu açamasın
        try:
            return self._handshake_on(s, port)
        except Exception:
            s.close()
            raise

    def _handshake_on(self, s, port: str):
        # Port kapalıyken USB çipinde (16U2) biriken eski $T/$H satırları açılıştan hemen
        # sonra gelir; onları "kod çalışıyor" sanıp bootloader'a bayt yollamamak için at.
        time.sleep(0.3)
        s.reset_input_buffer()
        t0 = time.monotonic()
        buf = b""
        seen = b""          # teşhis için: Mega'dan gelen ham veri
        # Mega seri port açılınca reset atar ve ~1-2 sn bootloader'da kalır.
        # Bu sırada bayt gönderirsek bootloader onları yükleme komutu sanıp takılır
        # ve rover kodu hiç başlamaz. Bu yüzden önce SESSİZCE bekle: rover kodu
        # açılınca kendiliğinden $H gönderir. Gelmezse (reset atmayan bağlantı, ör.
        # GPIO UART) 2,5 sn sonra $Q ile sor. Zaten akan $T telemetrisi de kimlik sayılır.
        next_q = t0 + 2.5
        while time.monotonic() - t0 < 5.0:
            if time.monotonic() > next_q:
                try:
                    s.write(proto.encode("Q"))
                except Exception:
                    pass
                next_q = time.monotonic() + 0.5
            chunk = s.read(256)
            buf += chunk
            if len(seen) < 120:
                seen += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                f = proto.decode(line.decode("ascii", "ignore"))
                if f and f[0] == "T" and len(f) >= 6 and next_q > time.monotonic():
                    next_q = time.monotonic()      # kod zaten çalışıyor → hemen sor
                if f and f[0] == "H" and len(f) >= 2 and f[1] == self.expect_id:
                    self.version = f[2] if len(f) > 2 else "?"
                    s.reset_input_buffer()
                    return s
        s.close()
        now = time.monotonic()
        if now - self._warned.get(port, -1e9) > 60:
            self._warned[port] = now
            if seen:
                log.warning("%s cevap verdi ama %s kodu değil (Mega'ya agv_mega.ino yüklü mü?). Gelen: %r",
                            port, self.expect_id, seen[:120])
            else:
                log.warning("%s hiç cevap vermedi (yanlış kod / baud / port meşgul?)", port)
        return None

    def _connect(self) -> bool:
        want = self.cfg.get("port", "auto")
        ports = [want] if want and want != "auto" else candidate_ports(self.exclude)
        for p in ports:
            if not os.path.exists(p):
                continue
            try:
                s = self._handshake(p)
            except Exception as e:
                now = time.monotonic()
                if now - self._warned.get(p, -1e9) > 60:
                    self._warned[p] = now
                    log.warning("%s açılamadı: %s", p, e)
                continue
            if s:
                self.ser, self.port, self.connected = s, p, True
                self.status = "bağlı"
                self.last_rx = time.monotonic()
                self.on_reset()
                if self.odom:
                    self.odom._prev = None       # yeni oturum: eski sayımla fark alma
                log.info("Arduino bağlandı: %s (fw %s)", p, self.version)
                return True
        return False

    def _drop(self, why: str):
        if self.connected:
            log.warning("Arduino bağlantısı koptu: %s", why)
        try:
            if self.ser:
                self.ser.close()
        except Exception:
            pass
        self.ser, self.connected = None, False
        self.status = "bağlı değil"
        self.telemetry = {}

    # ---- okuma -------------------------------------------------------
    def _on_line(self, f: list[str]):
        t = f[0]
        if t == "T" and len(f) >= 6:
            vb = int(f[1])
            fl = int(f[4])
            self.telemetry = {
                # 0 mV = Mega'da batarya ölçümü kapalı (VBAT_ENABLED 0) → arayüzde "—"
                "vbat": round(vb / 1000.0, 2) if vb > 0 else None,
                "pwm_l": int(f[2]), "pwm_r": int(f[3]),
                "flags": fl, "uptime_s": int(f[5]) // 1000,
                "watchdog": bool(fl & proto.FLAG_WATCHDOG),
                "lowbat": bool(fl & proto.FLAG_LOWBAT),
                "neutral": bool(fl & proto.FLAG_NEUTRAL),
            }
        elif t == "C" and len(f) >= 4:
            self.last_c = "$" + ",".join(f)
            self.c_count += 1
            if self.odom:
                self.odom.update(int(f[1]), int(f[2]), int(f[3]))
        elif t == "p" and len(f) >= 2:
            sent = self._ping_sent.pop(f[1], None)
            if sent:
                self.rtt_ms = round((time.monotonic() - sent) * 1000, 1)
        elif t == "H":
            self.version = f[2] if len(f) > 2 else self.version
            self.on_reset()
            if self.odom:
                self.odom._prev = None           # Mega resetlendi → sayımlar sıfırdan başlar
            log.info("Arduino yeniden başladı (fw %s)", self.version)
        elif t == "E":
            log.warning("Arduino hata: %s", ",".join(f[1:]))

    def run(self):
        if serial is None:
            log.warning("pyserial kurulu değil; Arduino devre dışı")
            return
        period = 1.0 / max(4, self.cfg.get("send_hz", 25))
        buf = b""
        next_ping = 0.0
        while not self._halt.is_set():
            if self.hold:
                if self.connected or self.ser:
                    self._drop("Mega güncelleniyor")
                self.status = "güncelleniyor (port bırakıldı)"
                self._halt.wait(0.2)
                continue
            if not self.connected:
                self.status = "aranıyor"
                if not self._connect():
                    self.status = "bağlı değil"
                    self._halt.wait(2.0)
                    continue
                buf = b""
            t0 = time.monotonic()
            try:
                l, r = self.get_pwm()
                # Mega susuyorsa (ör. kendi kendine resetlendi, bootloader'da) bayt gönderme:
                # bootloader onları komut sanıp takılır. 10 Hz telemetri gelirken gönder.
                talking = t0 - self.last_rx < 0.3
                if talking:
                    self.ser.write(proto.encode("M", int(l), int(r)))
                    self.tx_count += 1
                if talking and t0 > next_ping:
                    self._ping_n += 1
                    self._ping_sent = {str(self._ping_n): t0}
                    self.ser.write(proto.encode("P", self._ping_n))
                    next_ping = t0 + 1.0
                buf += self.ser.read(self.ser.in_waiting or 0)
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    f = proto.decode(line.decode("ascii", "ignore"))
                    if f is None:
                        self.rx_errors += 1
                        continue
                    self.last_rx = time.monotonic()
                    try:
                        self._on_line(f)
                    except (ValueError, IndexError):
                        self.rx_errors += 1     # checksum'dan geçen bozuk satır: yok say
                if len(buf) > 4096:
                    buf = b""
                if time.monotonic() - self.last_rx > 2.0:
                    raise IOError("2 sn veri yok")
            except Exception as e:
                self._drop(str(e))
                continue
            self._halt.wait(max(0.0, period - (time.monotonic() - t0)))

    def stop(self):
        try:
            if self.ser:
                self.ser.write(proto.encode("S"))
                self.ser.flush()
        except Exception:
            pass
        self._halt.set()

    def snapshot(self) -> dict:
        now = time.monotonic()
        if now - self._c_t0 >= 1.0:
            self.c_hz = round(self.c_count / (now - self._c_t0), 1)
            self.c_count, self._c_t0 = 0, now
        return {
            "last_c": self.last_c, "c_hz": self.c_hz,
            "connected": self.connected, "status": self.status, "port": self.port,
            "version": self.version, "telemetry": self.telemetry, "rtt_ms": self.rtt_ms,
            "rx_errors": self.rx_errors, "demo": self.demo,
        }


class DemoArduino(threading.Thread):
    """--demo: gerçek Arduino yokken sahte telemetri üretir (arayüzü denemek için)."""

    def __init__(self, get_pwm, odom=None):
        super().__init__(daemon=True, name="arduino-demo")
        self.get_pwm = get_pwm
        self.odom = odom
        self._enc = [0.0, 0.0]
        # demo aracının "gerçek" fiziği (kalibrasyon sihirbazı bunları bulmalı)
        self.TRUE_MPC = math.pi * 0.20 / 680.0     # 0,20 m teker, 680 sayım/tur
        self.TRUE_TRACK = 0.50
        self.true_yaw = 0.0                        # derece, + = sola (sahte IMU bunu okur)
        self.connected = True
        self.demo = True
        self.vbat = 25.2
        self.t0 = time.monotonic()
        self.telemetry = {}

    def run(self):
        while True:
            l, r = self.get_pwm()
            load = (abs(l) + abs(r)) / 510.0
            self.vbat = max(21.0, self.vbat - 0.00002 - load * 0.0002)
            if self.odom:
                # sahte enkoder: sol motor %4 zayıf (gerçek araçtaki "düz gitmiyor" durumunu taklit eder)
                dl, dr = 0.96 * l * 0.12, r * 0.12
                self._enc[0] += dl
                self._enc[1] += dr
                self.true_yaw += math.degrees((dr - dl) * self.TRUE_MPC / self.TRUE_TRACK)
                self.odom.update(int(self._enc[0]), int(self._enc[1]), int((time.monotonic() - self.t0) * 1000))
            sag = load * 0.4
            self.telemetry = {"vbat": round(self.vbat - sag, 2), "pwm_l": l, "pwm_r": r,
                              "flags": 0, "uptime_s": int(time.monotonic() - self.t0),
                              "watchdog": False, "lowbat": self.vbat < 21.5, "neutral": False}
            time.sleep(0.1)

    def stop(self):
        pass

    def snapshot(self) -> dict:
        return {"last_c": f"$C,{int(self._enc[0])},{int(self._enc[1])},{int((time.monotonic() - self.t0) * 1000)}",
                "c_hz": 10.0,
                "connected": True, "status": "DEMO (sahte)", "port": "demo", "version": "demo",
                "telemetry": self.telemetry, "rtt_ms": 0.0, "rx_errors": 0, "demo": True}
