"""Büyük AGV ana programı: kol + Arduino Mega (2×BTS7960) + web arayüzü (+ isteğe bağlı kamera/LiDAR).

Çalıştırma:   python3 -m rover --config config.yaml          (gerçek donanım)
              python3 -m rover --demo                        (sahte Arduino + LiDAR)
"""
from __future__ import annotations

import argparse
import asyncio
import json
import logging
import os
import signal
import socket
import subprocess
import time
from pathlib import Path

import yaml
from aiohttp import WSMsgType, web

from . import __version__
from .arduino import ArduinoLink, DemoArduino
from .camera import Camera
from .control import DriveController, clamp, num
from .gamepad import Gamepad
from .lidar import find_lidar_port, make_lidar
from .mapper import Mapper
from .nav import Navigator
from . import tuning
from .imu import DemoImu, Imu
from .odometry import Odometry
from .ros_bridge import RosBridge
from .scanfix import ScanFixer
from .calib import EncoderCalib, load_calibration, save_calibration

log = logging.getLogger("rover")
ROOT = Path(__file__).resolve().parent
WEB = ROOT / "web"

DEFAULTS = {"web": {}, "control": {}, "motors": {}, "gamepad": {}, "arduino": {}, "encoder": {}, "imu": {}, "ros": {},
            "camera": {"width": 640, "height": 480}, "lidar": {}, "map": {}, "nav": {}}


def load_config(path: str | None) -> dict:
    cfg = {k: dict(v) for k, v in DEFAULTS.items()}
    cands = [path] if path else [str(ROOT.parent / "config.yaml"), "/etc/agv/config.yaml"]
    for p in cands:
        if p and os.path.exists(p):
            with open(p, encoding="utf-8") as f:
                data = yaml.safe_load(f) or {}
            for k, v in data.items():
                if isinstance(v, dict):
                    cfg.setdefault(k, {}).update(v)
            log.info("Ayar dosyası: %s", p)
            break
    else:
        log.warning("config.yaml bulunamadı, varsayılanlar kullanılıyor")
    cal = load_calibration()
    if cal:
        cfg["encoder"].update(cal)              # sihirbazın kaydettiği değerler config.yaml'ı ezer
        log.info("Enkoder kalibrasyonu yüklendi: %s", cal)
    # config.yaml'daki sürüş ayarları "varsayılana dön" için saklanır, sonra kayıtlı ayarlar uygulanır
    c = cfg["control"]
    c.setdefault("accel_per_s", 1.5)
    c.setdefault("decel_per_s", 4.0)
    c.setdefault("turn_accel_per_s", c["accel_per_s"])
    c.setdefault("turn_decel_per_s", c["decel_per_s"])
    from .nav import DEFAULTS as NAV_DEFAULTS
    for k, v in NAV_DEFAULTS.items():
        cfg["nav"].setdefault(k, v)
    cfg["_tune_factory"] = {g: {k: cfg[g].get(k) for gg, k, *_ in tuning.SPEC if gg == g} for g in ("control", "nav")}
    tn = tuning.load_tuning()
    for g, vals in tn.items():
        cfg[g].update(vals)
    if tn:
        log.info("Sürüş ayarları yüklendi: %s", tn)
    cfg["camera"].setdefault("width", 640)
    cfg["camera"].setdefault("height", 480)
    return cfg


class SystemInfo:
    """CPU sıcaklığı, yük, IP, düşük voltaj uyarısı (Pi 4 için önemli)."""

    def __init__(self):
        self.data = {}

    def update(self):
        d = {}
        try:
            d["cpu_temp"] = round(int(Path("/sys/class/thermal/thermal_zone0/temp").read_text()) / 1000, 1)
        except Exception:
            d["cpu_temp"] = None
        try:
            d["load"] = round(os.getloadavg()[0], 2)
        except Exception:
            d["load"] = None
        try:
            out = subprocess.run(["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=1).stdout
            val = int(out.strip().split("=")[1], 16)
            d["undervoltage_now"] = bool(val & 0x1)
            d["undervoltage_ever"] = bool(val & 0x10000)
            d["throttled_now"] = bool(val & 0x4)
        except Exception:
            pass
        try:
            out = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=1).stdout
            d["ips"] = out.split()
        except Exception:
            d["ips"] = []
        d["hostname"] = socket.gethostname()
        self.data = d


class Rover:
    def __init__(self, cfg: dict, demo: bool = False):
        self.cfg = cfg
        self.demo = demo
        self.ctrl = DriveController(cfg["control"], cfg["motors"])
        self.gamepad = Gamepad(cfg["gamepad"], self.ctrl.gp, on_button=self.on_button,
                               on_connect=self.on_pad_connect)
        lport = cfg["lidar"].get("port", "auto")
        lport = find_lidar_port() if lport in (None, "", "auto") else lport
        get_pwm = self.safe_pwm
        ecfg = cfg["encoder"]
        self.odom = Odometry(ecfg, swap_sides=cfg["motors"].get("swap_sides", False)) \
            if ecfg.get("enabled", False) else None
        if demo:
            self.arduino = DemoArduino(get_pwm, odom=self.odom)
        else:
            self.arduino = ArduinoLink(cfg["arduino"], get_pwm, on_reset=self.on_arduino_reset, odom=self.odom,
                                       exclude_ports=[lport] if cfg["lidar"].get("enabled", True) else [])
        icfg = cfg["imu"]
        if not icfg.get("enabled", False):
            self.imu = None
        elif demo:
            self.imu = DemoImu(icfg, odom=self.odom, yaw_fn=lambda: getattr(self.arduino, "true_yaw", 0.0))
        else:
            self.imu = Imu(icfg, is_stationary=self.is_stationary)
            if self.odom:
                import math as _m
                self.odom.yaw_provider = lambda: _m.radians(self.imu.yaw) if self.imu.ok else None
        self.calib = EncoderCalib(self.odom, self.imu) if self.odom else None
        self.camera = Camera(cfg["camera"])
        # araç hareket ederken hareket dedektörü duraklar (tüm görüntü kayar)
        self.camera.ego_moving = lambda: abs(self.ctrl.out[0]) + abs(self.ctrl.out[1]) > 0.05
        self.scanfix = ScanFixer(cfg["lidar"], os.path.join(cfg["map"].get("save_dir", "~/rover_maps"), ".lidar_yon.json"),
                                 on_flip=self.on_lidar_flip)
        self.mapper = Mapper(cfg["map"], cfg["lidar"])
        self.mapper.odom_fn = self.odom_for_map
        self.nav = Navigator(cfg["nav"], self.mapper, scan_fn=lambda: self.last_scan,
                             yaw_fn=lambda: self.imu.yaw if (self.imu is not None and self.imu.ok) else None,
                             lidar_offset_deg=float(cfg["lidar"].get("mount_offset_deg", 0)))
        self.last_scan = []
        self.lidar = make_lidar(cfg["lidar"], self.on_scan, demo=demo)
        if demo and self.lidar is not None and self.odom is not None:
            # demo: sahte LiDAR, aracın enkoderle sürüldüğü konumdan tarasın (iki harita karşılaştırılabilsin)
            self.lidar.pose_fn = lambda: (self.odom.x, self.odom.y, self.odom.yaw) if self.odom.calibrated else None
        self.ros = RosBridge(cfg["ros"], self)
        self.sys = SystemInfo()
        self.clients: set[web.WebSocketResponse] = set()
        self.imu_clients: set[web.WebSocketResponse] = set()   # IMU 3B penceresi (30 Hz)
        self.events: list[dict] = []
        self.started = time.time()
        self._frame_evt = None
        self.last_hb = 0.0            # web sayfasından son "buradayım" sinyali

    def attach_loop(self, loop):
        """Kamera iş parçacığından gelen kareleri asyncio olayına çevir (iş parçacığı başına bekleme yok)."""
        self._frame_evt = asyncio.Event()

        def _fire():
            ev, self._frame_evt = self._frame_evt, asyncio.Event()
            ev.set()
        self.camera.buf.listener = lambda: loop.call_soon_threadsafe(_fire)

    # ---- olaylar -----------------------------------------------------
    def event(self, msg: str, level="info"):
        self.events.append({"t": time.strftime("%H:%M:%S"), "msg": msg, "level": level})
        self.events = self.events[-30:]
        getattr(log, "warning" if level == "warn" else "info")(msg)

    def on_button(self, name: str):
        c = self.ctrl
        if name == "B":
            c.set_estop(True, "Kol B düğmesi")
            self.event("E-STOP (kol B)", "warn")
        elif name in ("START", "Y"):          # V5'teki gibi Y de kilidi kaldırır
            if c.estop:
                c.set_estop(False)
                self.event(f"Sürüş etkin (kol {name})")
        elif name == "SELECT":
            c.cycle_mode()
            self.event(f"Sürüş modu: {c.mode}")
        elif name == "DPAD_UP":
            c.set_speed_limit(c.speed_limit + 0.1)
        elif name == "DPAD_DOWN":
            c.set_speed_limit(c.speed_limit - 0.1)
        elif name == "X":
            if c.estop:
                self.event("E-STOP açıkken takip başlatılamaz", "warn")
            elif self.camera.target_id is None and not c.follow:
                self.event("Takip için önce arayüzde bir hedef kilitle", "warn")
            else:
                c.set_follow(not c.follow)
                self.event("Hedef takip: " + ("AÇIK" if c.follow else "KAPALI"))

    def safe_pwm(self):
        """Kontrol döngüsü 0,25 sn güncellenmediyse (takıldı/çöktü) sıfır gönder."""
        if time.monotonic() - self.ctrl.stamp > 0.25:
            return (0, 0)
        return self.ctrl.pwm

    def odom_for_map(self):
        """SLAM ve enkoder haritası için (işaretli toplam yol m, yön °) — enkoder kalibre değilse None.
        Yön önce IMU'dan (patinajdan etkilenmez), IMU yoksa enkoder farkından."""
        o = self.odom
        if not o or not o.calibrated or not o.fresh:
            return None
        if self.imu is not None and self.imu.ok:
            return o.travel, self.imu.yaw
        if o.track > 0:
            import math as _m
            return o.travel, _m.degrees(o.yaw)
        return None

    def is_stationary(self) -> bool:
        """IMU sıfır kayması için: motorlar gerçekten duruyor mu? (komut 0 ve enkoder hızı ~0)"""
        if self.ctrl.pwm != (0, 0) or any(self.ctrl.out):
            return False
        tel = self.arduino.telemetry or {}
        if tel.get("pwm_l") or tel.get("pwm_r"):
            return False
        if self.odom and self.odom.msgs and any(abs(v) > 2 for v in self.odom.cps):
            return False
        return time.monotonic() - getattr(self, "_moved_at", 0.0) > 0.5

    def on_pad_connect(self):
        self.ctrl.need_neutral = True

    def on_arduino_reset(self):
        # Mega yeniden başladıysa: komut tekrar verilmeden (çubuk ortaya dönmeden) hareket yok
        self.ctrl.need_neutral = True
        self.ctrl.set_follow(False)

    def supervised(self) -> bool:
        """Biri aracı izliyor mu? Web sayfası 1 sn içinde sinyal yolladıysa ya da kol son
        30 sn içinde oynatıldıysa. (F710 alıcısı kol kapalıyken de 'bağlı' görünür.)"""
        now = time.monotonic()
        gp = self.gamepad.inp
        return (now - self.last_hb < 1.0) or (gp.connected and now - gp.last_change < 30)

    def on_lidar_flip(self, rev: bool):
        self.event("LiDAR açı yönü IMU ile ölçüldü: " + ("TERS — düzeltildi, harita sıfırlandı" if rev
                   else "normal — düzeltme kaldırıldı, harita sıfırlandı"), "warn")
        self.mapper.reset()

    def on_scan(self, scan):
        imu_ok = self.imu is not None and self.imu.ok
        hz = self.lidar.scan_hz if (self.lidar is not None and self.lidar.scan_hz) else 5.5
        scan = self.scanfix.process(scan, self.imu.yaw if imu_ok else None, self.imu.gz if imu_ok else None,
                                    1.0 / max(hz, 1.0))
        self.last_scan = scan
        self.mapper.push_scan(scan)
        self.ros.on_scan(scan)

    # ---- döngüler ----------------------------------------------------
    async def control_loop(self):
        period = 1.0 / max(10, self.cfg["control"].get("loop_hz", 50))
        prev = (None, None)
        while True:
            try:
                self.ctrl.follow_target = self.camera.target() if self.ctrl.follow else None
                self.ctrl.supervised = self.supervised()
                if self.ctrl.follow and self.camera.target_id is None:
                    self.ctrl.set_follow(False)                # hedef kayboldu → takip kapanır
                    self.event("Hedef kayboldu — takip kapatıldı", "warn")
                if self.imu is not None and self.imu.ok:
                    self.ctrl.imu_yaw, self.ctrl.imu_gz = self.imu.yaw, self.imu.gz
                else:
                    self.ctrl.imu_yaw = None
                now = time.monotonic()
                if self.nav.active and self.ctrl.estop:
                    self.nav.stop("E-STOP")
                    self.event("Otonom sürüş durdu (E-STOP)", "warn")
                nc = self.nav.tick(now, self.ctrl.supervised) if not self.ctrl.estop else None
                self.ctrl.nav_cmd = None if nc is None else (nc[0], nc[1], now)
                self.ctrl.step(now)
                if self.ctrl.nav_cancel and self.nav.active:
                    self.nav.stop("elle müdahale (kol / web)")
                    self.ctrl.nav_cmd = None
                    self.event("Otonom sürüş elle müdahaleyle durduruldu", "warn")
                if self.nav.state in ("arrived", "error") and getattr(self, "_nav_last", None) != (self.nav.state, self.nav.msg):
                    self.event(("✔ " if self.nav.state == "arrived" else "✘ ") + self.nav.msg,
                               "info" if self.nav.state == "arrived" else "warn")
                self._nav_last = (self.nav.state, self.nav.msg)
                if self.calib:
                    self.calib.tick()
                if self.ctrl.pwm != (0, 0):
                    self._moved_at = time.monotonic()
                tel = self.arduino.telemetry or {}
                if self.odom:
                    self.odom.check_stall(int(tel.get("pwm_l") or 0), int(tel.get("pwm_r") or 0), period,
                                          int(self.cfg["motors"].get("min_pwm", 30)))
                if tel.get("neutral") and self.ctrl.pwm != (0, 0) and not self.ctrl.warn:
                    self.ctrl.warn = "Mega nötr bekliyor — çubuğu bir kez ortaya bırak"
            except Exception:
                log.exception("Kontrol adımı hata verdi — güvenlik için E-STOP")
                self.ctrl.set_estop(True, "iç hata")
                self.ctrl.pwm = (0, 0)
            st = (self.gamepad.inp.connected, self.arduino.connected)
            if st != prev:
                if prev[0] is not None and st[0] != prev[0]:
                    self.event("Kol bağlandı: " + self.gamepad.inp.name if st[0] else "Kol bağlantısı koptu",
                               "info" if st[0] else "warn")
                if prev[1] is not None and st[1] != prev[1]:
                    self.event("Arduino bağlandı" if st[1] else "Arduino bağlantısı koptu",
                               "info" if st[1] else "warn")
                prev = st
            await asyncio.sleep(period)

    async def sys_loop(self):
        while True:
            await asyncio.to_thread(self.sys.update)
            await asyncio.sleep(3)

    def state(self) -> dict:
        lid = self.lidar.snapshot() if self.lidar else {"connected": False, "status": "kapalı (config)"}
        return {
            "type": "state", "t": time.time(), "version": __version__, "demo": self.demo,
            "uptime_s": int(time.time() - self.started),
            "drive": self.ctrl.snapshot(),
            "gamepad_status": self.gamepad.status,
            "gamepad_layout": self.gamepad.layout,
            "arduino": self.arduino.snapshot(),
            "encoder": self.odom.snapshot() if self.odom else {"enabled": False},
            "imu": self.imu.snapshot() if self.imu else {"enabled": False},
            "ros": self.ros.snapshot(),
            "scanfix": self.scanfix.snapshot(),
            "calib": self.calib.snapshot() if self.calib else None,
            "enc_cfg": {k: self.cfg["encoder"].get(k) for k in ("counts_per_rev", "counts_per_rev_left",
                        "counts_per_rev_right", "wheel_diameter_m", "track_width_m", "invert_left", "invert_right")},
            "camera": self.camera.snapshot(),
            "lidar": lid,
            "map": self.mapper.snapshot(),
            "nav": self.nav.snapshot(),
            "sys": self.sys.data,
            "events": self.events[-8:],
            "clients": len(self.clients),
        }

    def lidar_msg(self) -> dict:
        off = float(self.cfg["lidar"].get("mount_offset_deg", 0))
        mx = float(self.cfg["lidar"].get("max_range_m", 8)) * 1000
        pts = self.last_scan
        step = max(1, len(pts) // 360)
        return {"type": "scan", "trail": self.mapper.trail[-300:], "otrail": self.mapper.odom_trail[-300:],
                "pts": [[round((a + off) % 360, 1), round(d / 1000, 3)]
                        for a, d, _ in pts[::step] if 0 < d < mx]}

    async def imu_loop(self):
        """IMU 3B penceresine akıcı görüntü için 30 Hz (yalnızca o pencere açıkken)."""
        while True:
            await asyncio.sleep(1 / 30)
            if not self.imu_clients or self.imu is None:
                continue
            m = json.dumps({"type": "imu", "t": time.time(), "imu": self.imu.snapshot(),
                            "hold": {"active": self.ctrl.hold_target is not None, "target": self.ctrl.hold_target,
                                     "corr": round(self.ctrl.hold_corr, 3)}})
            for ws in list(self.imu_clients):
                try:
                    await ws.send_str(m)
                except Exception:
                    self.imu_clients.discard(ws)

    async def broadcast_loop(self):
        rate = max(2, self.cfg["web"].get("state_rate_hz", 15))
        srate = max(1, self.cfg["lidar"].get("scan_rate_hz", 5))
        n, every = 0, max(1, round(rate / srate))
        while True:
            await asyncio.sleep(1.0 / rate)
            if not self.clients:
                continue
            msgs = [json.dumps(self.state())]
            n += 1
            if n % every == 0 and self.last_scan:
                msgs.append(json.dumps(self.lidar_msg()))
            for ws in list(self.clients):
                try:
                    for m in msgs:
                        await ws.send_str(m)
                except Exception:
                    self.clients.discard(ws)

    # ---- web uçları --------------------------------------------------
    async def h_index(self, req):
        return web.FileResponse(WEB / "index.html", headers={"Cache-Control": "no-cache"})

    async def h_stream(self, req):
        resp = web.StreamResponse(headers={
            "Content-Type": "multipart/x-mixed-replace; boundary=FRAME",
            "Cache-Control": "no-cache, private", "Pragma": "no-cache"})
        await resp.prepare(req)
        last = 0
        buf = self.camera.buf
        try:
            while True:
                if req.transport is None or req.transport.is_closing():
                    break                      # istemci gitti
                if buf.count == last:
                    try:
                        await asyncio.wait_for(self._frame_evt.wait(), 1.0)
                    except asyncio.TimeoutError:
                        continue
                frame, cnt = buf.frame, buf.count
                if frame is None or cnt == last:
                    continue
                last = cnt
                await resp.write(b"--FRAME\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                 + str(len(frame)).encode() + b"\r\n\r\n" + frame + b"\r\n")
        except (ConnectionResetError, asyncio.CancelledError):
            pass
        return resp

    async def h_snapshot(self, req):
        f = self.camera.buf.frame
        if not f:
            raise web.HTTPNotFound(text="kamera karesi yok")
        return web.Response(body=f, content_type="image/jpeg",
                            headers={"Content-Disposition": f'attachment; filename="agv_{int(time.time())}.jpg"'})

    async def h_map(self, req):
        m = self.mapper
        return web.Response(body=await asyncio.to_thread(m.map_bytes), content_type="application/octet-stream",
                            headers={"X-Size": str(m.size), "Cache-Control": "no-cache"})

    async def h_odomap(self, req):
        m = self.mapper
        return web.Response(body=await asyncio.to_thread(m.odom_bytes), content_type="application/octet-stream",
                            headers={"X-Size": str(m.size), "Cache-Control": "no-cache"})

    async def h_imu_page(self, req):
        return web.FileResponse(WEB / "imu.html", headers={"Cache-Control": "no-cache"})

    async def h_mega_flash(self, req):
        """Mega'ya projeyle gelen agv_mega.hex dosyasını avrdude ile yükle (arayüzdeki düğme)."""
        import shutil
        from .arduino import candidate_ports
        if getattr(self, "_flashing", False):
            return web.json_response({"ok": False, "log": "Zaten yükleniyor"})
        if self.demo:
            return web.json_response({"ok": False, "log": "Demo modunda Mega yok"})
        hexf = ROOT.parent / "arduino" / "agv_mega" / "agv_mega.hex"
        if not hexf.exists():
            return web.json_response({"ok": False, "log": f"{hexf} yok"})
        if not shutil.which("avrdude"):
            return web.json_response({"ok": False, "log": "avrdude kurulu değil. Pi'de: sudo apt install avrdude "
                                      "(ya da: bash ~/agv-pi/tools/arduino-yukle.sh)"})
        self._flashing = True
        self.ctrl.set_estop(True, "Mega güncelleniyor")
        self.event("Mega güncelleniyor — motorlar kilitli", "warn")
        a = self.arduino
        port = a.port
        a.hold = True
        try:
            for _ in range(30):
                if not a.connected and a.ser is None:
                    break
                await asyncio.sleep(0.1)
            if not port:
                lport = self.cfg["lidar"].get("port", "auto")
                lport = find_lidar_port() if lport in (None, "", "auto") else lport
                ports = candidate_ports({lport} if lport else set())
                port = ports[0] if ports else ""
            if not port:
                return web.json_response({"ok": False, "log": "Mega portu bulunamadı"})
            await asyncio.sleep(0.5)
            proc = await asyncio.create_subprocess_exec(
                "avrdude", "-p", "atmega2560", "-c", "wiring", "-P", port, "-b", "115200", "-D",
                "-U", f"flash:w:{hexf}:i", stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
            out, _ = await asyncio.wait_for(proc.communicate(), 120)
            ok = proc.returncode == 0
            log_txt = out.decode(errors="ignore")[-1500:]
            if ok:
                try:
                    import hashlib
                    (Path.home() / ".agv-mega-hex.sha").write_text(hashlib.sha256(hexf.read_bytes()).hexdigest())
                except Exception:
                    pass
            self.event("Mega güncellendi (v3)" if ok else "Mega güncellenemedi — ayrıntı arayüzde", "info" if ok else "warn")
            return web.json_response({"ok": ok, "port": port, "log": log_txt})
        except asyncio.TimeoutError:
            return web.json_response({"ok": False, "log": "avrdude 120 sn içinde bitmedi"})
        finally:
            a.hold = False
            self._flashing = False

    async def h_maps(self, req):
        return web.json_response(self.mapper.list_saved())

    async def h_map_file(self, req):
        name = "".join(ch for ch in req.match_info["name"] if ch.isalnum() or ch in "-_")
        p = Path(self.mapper.save_dir) / f"{name}.pgm"
        if not p.exists():
            raise web.HTTPNotFound()
        return web.FileResponse(p, headers={"Content-Disposition": f'attachment; filename="{name}.pgm"'})

    async def h_map_delete(self, req):
        return web.json_response({"ok": self.mapper.delete(req.match_info["name"])})

    async def h_health(self, req):
        return web.json_response({"ok": True, "arduino": self.arduino.connected,
                                  "gamepad": self.gamepad.inp.connected, "camera": self.camera.backend})

    async def h_ws(self, req):
        ws = web.WebSocketResponse(heartbeat=5)
        await ws.prepare(req)
        self.clients.add(ws)
        peer = req.remote or "?"
        self.event(f"Web istemcisi bağlandı ({peer})")
        try:
            await ws.send_str(json.dumps({"type": "hello", "config": {
                "control": self.cfg["control"], "camera": {"width": self.cfg["camera"]["width"],
                                                           "height": self.cfg["camera"]["height"]},
                "lidar_max_m": self.cfg["lidar"].get("max_range_m", 8),
                "tune_spec": tuning.spec_json(), "tune": tuning.current(self.cfg)}}))
            async for msg in ws:
                if msg.type != WSMsgType.TEXT:
                    continue
                try:
                    await self.handle_cmd(json.loads(msg.data), ws, peer)
                except Exception as e:
                    log.debug("Geçersiz web mesajı: %s", e)
        finally:
            self.clients.discard(ws)
            self.imu_clients.discard(ws)
            # bu istemci sürüyorsa hemen bırak
            if self.ctrl.web.client == peer:
                self.ctrl.web.x = self.ctrl.web.y = 0.0
                self.ctrl.web.left = self.ctrl.web.right = None
            self.event(f"Web istemcisi ayrıldı ({peer})")
        return ws

    async def handle_cmd(self, m: dict, ws, peer):
        t = m.get("type")
        c = self.ctrl
        if t == "sub":
            (self.imu_clients.add if m.get("imu") else self.imu_clients.discard)(ws)
            return
        if t == "imu_zero":
            if self.imu:
                self.imu.reset_yaw(0.0)
                self.ctrl.hold_target = None
                self.event("IMU yönü sıfırlandı")
            return
        if t == "hb":
            self.last_hb = time.monotonic()
            return
        if t == "drive":
            self.last_hb = time.monotonic()
            w = c.web
            w.x, w.y = clamp(num(m.get("x"))), clamp(num(m.get("y")))
            lv, rv = m.get("left"), m.get("right")
            w.left = None if lv is None else clamp(num(lv))
            w.right = None if rv is None else clamp(num(rv))
            w.last_msg = time.monotonic()
            w.client = peer
        elif t == "estop":
            on = bool(m.get("on", True))
            c.set_estop(on, "Web arayüzü" if on else "")
            self.event("E-STOP (web)" if on else "Sürüş etkin (web)", "warn" if on else "info")
        elif t == "mode":
            c.set_mode(str(m.get("value")))
            self.event(f"Sürüş modu: {c.mode}")
        elif t == "speed_limit":
            c.set_speed_limit(num(m.get("value"), c.speed_limit))
        elif t == "detect":
            self.camera.detect_enabled = bool(m.get("on", True))
            self.event("AI tespit: " + ("AÇIK" if self.camera.detect_enabled else "KAPALI"))
        elif t == "motion":
            self.camera.motion_enabled = bool(m.get("on", True))
            self.camera.request_motion_reset()
            self.event("Hareket algılama: " + ("AÇIK" if self.camera.motion_enabled else "KAPALI"))
        elif t == "target":
            tid = m.get("id")
            tid = None if tid is None else int(num(tid, -1))
            if self.ctrl.follow:
                self.ctrl.set_follow(False)            # hedef değişince takip kendiliğinden sürmesin
                self.event("Hedef değişti — takip kapatıldı", "warn")
            self.camera.set_target(tid)
            self.event(f"Hedef kilitlendi: #{tid}" if tid is not None else "Hedef kilidi bırakıldı")
        elif t == "follow":
            on = bool(m.get("on", False))
            if on and self.camera.target_id is None:
                self.event("Takip için önce bir hedef kilitle", "warn")
                return
            self.ctrl.set_follow(on)
            self.event("Hedef takip: " + ("AÇIK" if self.ctrl.follow else "KAPALI"))
        elif t == "odom_reset":
            if self.odom:
                self.odom.reset()
            if self.imu:
                self.imu.reset_yaw(0.0)
            self.event("Odometri ve yön sıfırlandı")
        elif t == "heading_hold":
            c.set_heading_hold(bool(m.get("on", True)))
            self.event("Yön tutma (IMU): " + ("AÇIK" if c.heading_hold else "KAPALI"))
        elif t == "calib":
            if not self.calib:
                await ws.send_str(json.dumps({"type": "calib", "ok": False, "error": "Enkoder kapalı (config)"}))
                return
            act = m.get("action")
            if act == "start":
                r = self.calib.start(str(m.get("step")))
            elif act == "stop":
                prm = m.get("params") or {}
                # formdaki henüz kaydedilmemiş ölçümler (1. ve 2. adım) 3. adımda kullanılsın
                form = {k: v for k, v in (prm.get("form") or {}).items() if v not in (None, "", 0, "0")}
                for k in ("counts_per_rev_left", "counts_per_rev_right", "wheel_diameter_m"):
                    if k in form:
                        form[k] = float(num(form[k]))
                r = self.calib.stop(prm, {**self.cfg["encoder"], **form})
            elif act == "cancel":
                r = self.calib.cancel()
            elif act == "save":
                vals = {k: v for k, v in (m.get("values") or {}).items() if v is not None and v != ""}
                for k in ("counts_per_rev", "counts_per_rev_left", "counts_per_rev_right",
                          "wheel_diameter_m", "track_width_m"):
                    if k in vals:
                        vals[k] = float(num(vals[k]))
                for k in ("invert_left", "invert_right"):
                    if k in vals:
                        vals[k] = bool(vals[k])
                merged = {**load_calibration(), **{k: self.cfg["encoder"].get(k) for k in vals}, **vals}
                path = await asyncio.to_thread(save_calibration, merged)
                self.cfg["encoder"].update(merged)
                self.odom.apply(self.cfg["encoder"])
                self.mapper.reset()
                self.event("Enkoder kalibrasyonu kaydedildi ve uygulandı (harita sıfırlandı). "
                           "ROS haritası da kullansın: sudo systemctl restart agv-slam")
                r = {"ok": True, "saved": path, "values": merged}
            else:
                r = {"ok": False, "error": "bilinmeyen işlem"}
            await ws.send_str(json.dumps({"type": "calib", "action": act, **r}))
        elif t == "lidar_recheck":
            self.scanfix.check.reset()
            self.event("LiDAR yön testi yeniden başladı: aracı birkaç kez sağa-sola döndür")
        elif t == "map_reset":
            await asyncio.to_thread(self.mapper.reset)
            self.event("Harita sıfırlandı")
        elif t == "map_pause":
            self.mapper.set_paused(bool(m.get("on", True)))
        elif t == "map_load":
            try:
                r = await asyncio.to_thread(self.mapper.load, str(m.get("name", "")))
                self.nav.stop("")
                self.event(f"Harita yüklendi: {r['name']} — harita donduruldu, yalnızca konum bulunuyor. "
                           "Araç haritalamaya başlanan yerde değilse haritada 'Konumu ayarla' ile göster.")
                await ws.send_str(json.dumps({"type": "map_loaded", "ok": True, **r}))
            except Exception as e:
                self.event(f"Harita yüklenemedi: {e}", "warn")
                await ws.send_str(json.dumps({"type": "map_loaded", "ok": False, "error": str(e)}))
        elif t == "set_pose":
            x, y = self.mapper.px_to_m(num(m.get("px")), num(m.get("py")))
            th = -num(m.get("screen_deg"))
            self.mapper.set_pose(x, y, th)
            self.nav._last_pose = None
            self.event(f"Konum ayarlandı: x {x:.2f} m, y {y:.2f} m, yön {th:.0f}°")
        elif t == "point_set":
            name = str(m.get("name", "")).strip()
            if m.get("delete"):
                self.mapper.set_point(name, None)
                self.event(f"Nokta silindi: {name}")
            else:
                x, y = self.mapper.px_to_m(num(m.get("px")), num(m.get("py")))
                th = None if m.get("screen_deg") is None else -num(m.get("screen_deg"))
                k = self.mapper.set_point(name, x, y, th)
                self.event(f"Nokta {k}: x {x:.2f} m, y {y:.2f} m" + ("" if th is None else f", varış yönü {th:.0f}°")
                           + ("" if self.mapper.loaded_name else " (haritayı kaydedince onunla saklanır)"))
        elif t == "nav_go":
            if c.estop:
                self.event("Otonom sürüş için önce E-STOP kilidini aç", "warn")
                return
            sh = m.get("shuttle")
            if m.get("px") is not None:
                target = self.mapper.px_to_m(num(m.get("px")), num(m.get("py")))
            else:
                target = str(m.get("target", ""))
            ok, err = self.nav.go(target, shuttle=[str(x) for x in sh] if sh else None)
            if ok:
                if not self.mapper.localize:
                    self.event("Uyarı: kayıtlı harita yüklü değil — haritalama sürerken gidiliyor", "warn")
                self.event("Otonom sürüş: " + (" ↔ ".join(sh) + " mekik" if sh else
                                                (target if isinstance(target, str) else "seçilen nokta")))
            else:
                self.event("Otonom sürüş başlamadı: " + err, "warn")
        elif t == "nav_stop":
            self.nav.stop("durduruldu")
            self.event("Otonom sürüş durduruldu")
        elif t == "tune":
            key = str(m.get("key", ""))
            g, _, k = key.partition(".")
            v = tuning.clamp_value(g, k, m.get("value"))
            if v is not None:
                self.cfg[g][k] = v
        elif t == "tune_save":
            p = await asyncio.to_thread(tuning.save_tuning, self.cfg)
            self.event(f"Sürüş ayarları kaydedildi ({p})")
            await ws.send_str(json.dumps({"type": "tune", "values": tuning.current(self.cfg), "saved": True}))
        elif t == "tune_reset":
            for g, vals in self.cfg.get("_tune_factory", {}).items():
                self.cfg[g].update({k: v for k, v in vals.items() if v is not None})
            self.event("Sürüş ayarları config.yaml değerlerine döndü (kaydetmeden kalıcı olmaz)")
            await ws.send_str(json.dumps({"type": "tune", "values": tuning.current(self.cfg)}))
        elif t == "map_save":
            name = await asyncio.to_thread(self.mapper.save, str(m.get("name", "")))
            self.event(f"Harita kaydedildi: {name}")
            await ws.send_str(json.dumps({"type": "saved", "name": name}))

    # ---- başlat / durdur --------------------------------------------
    def build_app(self) -> web.Application:
        app = web.Application()
        app.router.add_get("/", self.h_index)
        app.router.add_get("/stream.mjpg", self.h_stream)
        app.router.add_get("/snapshot.jpg", self.h_snapshot)
        app.router.add_get("/ws", self.h_ws)
        app.router.add_get("/api/map", self.h_map)
        app.router.add_get("/api/odomap", self.h_odomap)
        app.router.add_post("/api/mega/flash", self.h_mega_flash)
        app.router.add_get("/imu", self.h_imu_page)
        app.router.add_get("/api/maps", self.h_maps)
        app.router.add_get("/api/maps/{name}.pgm", self.h_map_file)
        app.router.add_delete("/api/maps/{name}", self.h_map_delete)
        app.router.add_get("/api/health", self.h_health)
        app.router.add_static("/static", WEB)
        return app

    def start_threads(self):
        self.arduino.start()
        self.camera.start()
        self.mapper.start()
        if self.imu:
            self.imu.start()
        if self.lidar:
            self.lidar.start()
        self.ros.start()

    def stop(self):
        self.ctrl.set_estop(True, "kapanıyor")
        self.ctrl.pwm = (0, 0)
        try:
            self.arduino.stop()
        except Exception:
            pass
        if self.lidar:
            self.lidar.stop()
        if self.imu:
            self.imu.stop()
        self.ros.stop()
        self.camera.stop()


async def amain(args):
    cfg = load_config(args.config)
    rover = Rover(cfg, demo=args.demo)
    rover.attach_loop(asyncio.get_running_loop())
    app = rover.build_app()
    runner = web.AppRunner(app, access_log=None)
    await runner.setup()
    host, port = cfg["web"].get("host", "0.0.0.0"), int(args.port or cfg["web"].get("port", 8080))
    await web.TCPSite(runner, host, port).start()   # port doluysa (ikinci kopya) burada durur
    rover.start_threads()                            # donanıma ancak port alındıktan sonra dokun
    rover.sys.update()
    ips = ", ".join(f"http://{ip}:{port}" for ip in rover.sys.data.get("ips", [])[:3]) or f"http://localhost:{port}"
    rover.event(f"AGV hazır → {ips}")

    stop = asyncio.Event()
    loop = asyncio.get_running_loop()
    for s in (signal.SIGINT, signal.SIGTERM):
        try:
            loop.add_signal_handler(s, stop.set)
        except NotImplementedError:
            pass
    tasks = [asyncio.create_task(x) for x in (
        rover.control_loop(), rover.broadcast_loop(), rover.imu_loop(), rover.sys_loop(), rover.gamepad.run())]

    def _died(t: asyncio.Task):
        if not t.cancelled() and t.exception():
            log.critical("Görev öldü: %r — servis yeniden başlatılacak", t.exception())
            rover.stop()
            os._exit(1)                        # systemd Restart=always yeniden başlatır
    for t in tasks:
        t.add_done_callback(_died)
    await stop.wait()
    log.info("Kapanıyor…")
    rover.stop()
    for t in tasks:
        t.cancel()
    await asyncio.sleep(0.3)          # Arduino'ya "dur" komutu gitsin
    try:
        await asyncio.wait_for(runner.cleanup(), 1.5)
    except Exception:
        pass
    logging.shutdown()
    os._exit(0)                       # kamera/iş parçacıkları kapanışı bekletmesin


def main():
    ap = argparse.ArgumentParser(description="Büyük AGV kontrol yazılımı (Raspberry Pi + Arduino Mega)")
    ap.add_argument("--config", help="config.yaml yolu")
    ap.add_argument("--demo", action="store_true", help="sahte Arduino ve LiDAR ile çalış")
    ap.add_argument("--port", type=int, help="web portu (config'i ezer)")
    ap.add_argument("-v", "--verbose", action="store_true")
    args = ap.parse_args()
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(asctime)s %(levelname)-7s %(name)-8s %(message)s", datefmt="%H:%M:%S")
    asyncio.run(amain(args))
