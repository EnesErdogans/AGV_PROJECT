"""Sürüş mantığı: girdi seçimi (kol / web), karıştırma, rampa, güvenlik, PWM.

Bu dosya donanımdan bağımsızdır; tests/ altındaki testler doğrudan bunu dener.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass, field

MODES = ("arcade", "tank", "trigger")


def clamp(v: float, lo: float = -1.0, hi: float = 1.0) -> float:
    return lo if v < lo else hi if v > hi else v


def num(v, default: float = 0.0) -> float:
    """Dışarıdan gelen değeri güvenle sayıya çevir (NaN/inf/metin → varsayılan)."""
    try:
        v = float(v)
    except (TypeError, ValueError):
        return default
    return v if math.isfinite(v) else default


def shape(v: float, deadzone: float, expo: float) -> float:
    """Ölü bölgeyi at, kalan aralığı 0..1'e yeniden ölçekle, expo uygula."""
    a = abs(v)
    if a <= deadzone:
        return 0.0
    a = (a - deadzone) / (1.0 - deadzone)
    a = min(a, 1.0) ** expo
    return math.copysign(a, v)


def mix_arcade(throttle: float, steer: float, steer_gain: float) -> tuple[float, float]:
    s = steer * steer_gain
    left, right = throttle + s, throttle - s
    m = max(1.0, abs(left), abs(right))  # oranı koruyarak 1'e sığdır
    return left / m, right / m


def to_pwm(v: float, min_pwm: int, max_pwm: int) -> int:
    """-1..1 → -max_pwm..max_pwm; motorun ölü bölgesini (min_pwm) atlar."""
    if abs(v) < 0.01:
        return 0
    p = min_pwm + abs(v) * (max_pwm - min_pwm)
    return int(round(math.copysign(min(p, max_pwm), v)))


def slew(cur: float, target: float, accel: float, decel: float, dt: float) -> float:
    """Hedefe rampa ile yaklaş. Sıfıra doğru (yavaşlama) daha hızlı."""
    if target == cur:
        return cur
    slowing = abs(target) < abs(cur) or (target * cur < 0)
    rate = (decel if slowing else accel) * dt
    if abs(target - cur) <= rate:
        return target
    return cur + math.copysign(rate, target - cur)


@dataclass
class GamepadInput:
    connected: bool = False
    name: str = ""
    lx: float = 0.0
    ly: float = 0.0
    rx: float = 0.0
    ry: float = 0.0
    lt: float = 0.0  # 0..1
    rt: float = 0.0  # 0..1
    hat_x: int = 0
    hat_y: int = 0
    buttons: dict = field(default_factory=dict)
    raw: dict = field(default_factory=dict)  # eşleme ayarı için ham eksenler
    last_change: float = 0.0

    def any_input(self, dz: float) -> bool:
        return (
            abs(self.lx) > dz or abs(self.ly) > dz or abs(self.rx) > dz
            or abs(self.ry) > dz or self.lt > dz or self.rt > dz
        )


@dataclass
class WebInput:
    x: float = 0.0
    y: float = 0.0
    left: float | None = None   # tank modu için doğrudan
    right: float | None = None
    last_msg: float = 0.0
    client: str = ""


class DriveController:
    """Girdileri alır, sol/sağ palet komutlarını üretir."""

    def __init__(self, cfg: dict, mcfg: dict):
        self.cfg = cfg
        self.mcfg = mcfg
        self.mode = cfg.get("mode", "arcade")
        if self.mode not in MODES:
            self.mode = "arcade"
        self.speed_limit = float(cfg.get("speed_limit", 0.6))
        self.estop = not bool(cfg.get("auto_arm", True))
        self.estop_reason = "" if not self.estop else "Başlangıçta kilitli (auto_arm: false)"
        self.gp = GamepadInput()
        self.web = WebInput()
        self.source = "yok"
        self.target = (0.0, 0.0)      # rampadan önce
        self.out = (0.0, 0.0)         # rampadan sonra (-1..1)
        self.pwm = (0, 0)
        self.limit_now = self.speed_limit
        self.warn = ""
        self.need_neutral = True      # çubuklar ortaya dönmeden hareket yok
        self.follow = False           # hedef takip modu (kameradaki kilitli hedefe dön/yaklaş)
        self.follow_target = None     # app.py her adımda kameradan doldurur: {ex, ey, w, h, id}
        self.follow_state = ""
        self.supervised = True        # web sayfası açık ya da kol bağlı mı (app.py doldurur)
        self.stamp = 0.0              # son step() zamanı (bayat komut koruması)
        # Yön tutma (IMU): app.py her adımda imu_yaw (derece, + = sola) ve imu_gz (°/sn) doldurur.
        self.heading_hold = bool(cfg.get("heading_hold", True))
        self.ros_cmd = None           # ROS /cmd_vel: (x, y, zaman) — ros_bridge doldurur
        self.nav_cmd = None           # otonom sürüş: (gaz, direksiyon, zaman) — nav.Navigator doldurur
        self.nav_cancel = False       # elle müdahale geldi → app.py otonom sürüşü durdurur
        self.imu_yaw = None           # None = IMU yok / hazır değil → yön tutma devre dışı
        self.imu_gz = 0.0
        self.hold_target = None       # kilitlenen yön (derece)
        self.hold_corr = 0.0          # uygulanan düzeltme (-1..1)
        self._hold_i = 0.0            # integral (sabit motor farkını sıfırlar)
        self._hold_t = None
        self._last = time.monotonic()

    # ---- ayarlar ------------------------------------------------------
    def set_mode(self, mode: str):
        if mode in MODES:
            self.mode = mode

    def cycle_mode(self):
        i = MODES.index(self.mode)
        self.mode = MODES[(i + 1) % len(MODES)]

    def set_speed_limit(self, v: float):
        if not math.isfinite(v):
            return
        self.speed_limit = round(clamp(v, 0.1, 1.0), 2)

    def set_estop(self, on: bool, reason: str = ""):
        self.estop = on
        self.estop_reason = reason if on else ""
        if on:
            self.out = (0.0, 0.0)
            self.follow = False       # E-STOP takip modunu da kapatır
        else:
            self.need_neutral = True
            self.follow = False       # kilit açılınca takip KENDİLİĞİNDEN başlamaz

    def set_heading_hold(self, on: bool):
        self.heading_hold = bool(on)
        self.hold_target = None

    def _hold_heading(self, tgt: tuple[float, float]) -> tuple[float, float]:
        """Sürücü düz komut veriyorsa (direksiyon ≈ 0, gaz > 0) o anki yönü kilitle ve
        IMU'ya göre küçük bir direksiyon düzeltmesi ekle. Direksiyona dokunulunca kilit bırakılır.
        Gaz 0 iken hiçbir düzeltme yapmaz (duran aracı kendi başına döndürmez)."""
        self.hold_corr = 0.0
        if not self.heading_hold or self.imu_yaw is None:
            self.hold_target = None
            return tgt
        l, r = tgt
        thr, turn = (l + r) / 2.0, (l - r) / 2.0
        c = self.cfg
        if abs(thr) < float(c.get("heading_min_throttle", 0.05)) or abs(turn) > float(c.get("heading_release", 0.03)):
            self.hold_target = None   # duruyor ya da sürücü dönüyor → yeni yönü sonra kilitle
            return tgt
        now = self._last
        if self.hold_target is None:
            self.hold_target, self._hold_i, self._hold_t = self.imu_yaw, 0.0, now
        dt = min(max(now - (self._hold_t if self._hold_t is not None else now), 0.0), 0.2)
        self._hold_t = now
        drift = (self.imu_yaw - self.hold_target + 180.0) % 360.0 - 180.0   # + = sola kaydı
        mx = float(c.get("heading_max_corr", 0.25))
        ki = float(c.get("heading_ki", 0.01))
        if ki > 0:
            self._hold_i = clamp(self._hold_i + ki * drift * dt, -mx / 2, mx / 2)   # sınırlı (windup yok)
        corr = clamp(float(c.get("heading_kp", 0.03)) * drift + self._hold_i
                     + float(c.get("heading_kd", 0.004)) * self.imu_gz, -mx, mx)
        corr *= min(1.0, abs(thr) / 0.15)      # çok düşük gazda düzeltmeyi yumuşat
        self.hold_corr = corr
        # corr > 0 → sol teker hızlanır, sağ yavaşlar → araç sağa döner (ileri ve geri yönde aynı)
        l2, r2 = l + corr, r - corr
        m = max(1.0, abs(l2), abs(r2))
        return l2 / m, r2 / m

    def set_follow(self, on: bool):
        self.follow = bool(on) and not self.estop   # E-STOP'tayken takip açılamaz
        self.follow_state = ""

    def _from_follow(self) -> tuple[float, float]:
        """Kilitli hedefi görüntünün ortasında tut; isteğe bağlı yavaşça yaklaş."""
        c = self.cfg
        t = self.follow_target
        if not t:
            self.follow_state = "hedef yok — durdu"
            return 0.0, 0.0
        ex = t["ex"]
        db = float(c.get("follow_deadband", 0.06))
        steer = 0.0 if abs(ex) < db else clamp(float(c.get("follow_turn_gain", 1.6)) * ex,
                                               -float(c.get("follow_max_turn", 0.5)),
                                               float(c.get("follow_max_turn", 0.5)))
        fwd = float(c.get("follow_forward", 0.0))
        thr = 0.0
        if fwd > 0 and abs(ex) < 0.2:                # önce hedefe dön, sonra ilerle
            want_h = float(c.get("follow_target_height", 0.5))
            thr = fwd * clamp((want_h - t["h"]) / want_h, 0.0, 1.0)
        self.follow_state = f"hedef #{t['id']} · sapma {ex * 100:+.0f}%" + (" · yaklaşıyor" if thr > 0 else "")
        return mix_arcade(thr, steer, 1.0)

    # ---- girdi → hedef -----------------------------------------------
    def _from_gamepad(self) -> tuple[float, float]:
        g, dz, ex = self.gp, self.cfg.get("deadzone", 0.08), self.cfg.get("expo", 1.6)
        sg = self.cfg.get("steer_gain", 0.85)
        if self.mode == "tank":
            return shape(g.ly, dz, ex), shape(g.ry, dz, ex)
        if self.mode == "trigger":
            thr = shape(g.rt, dz, ex) - shape(g.lt, dz, ex)
            return mix_arcade(thr, shape(g.lx, dz, ex), sg)
        # arcade: sol çubuk Y = gaz, sağ çubuk X = direksiyon (sağ çubuk boşsa sol X)
        steer = g.rx if abs(g.rx) > dz else g.lx
        return mix_arcade(shape(g.ly, dz, ex), shape(steer, dz, ex), sg)

    def _from_web(self) -> tuple[float, float]:
        w = self.web
        if self.mode == "tank" and w.left is not None and w.right is not None:
            return clamp(w.left), clamp(w.right)
        ex = self.cfg.get("expo", 1.6)
        return mix_arcade(shape(w.y, 0.03, ex), shape(w.x, 0.03, ex),
                          self.cfg.get("steer_gain", 0.85))

    def step(self, now: float | None = None) -> tuple[int, int]:
        now = time.monotonic() if now is None else now
        dt = min(max(now - self._last, 0.0), 0.2)
        self._last = now
        dz = self.cfg.get("deadzone", 0.08)
        self.warn = ""

        # hız sınırı: LB yavaş, RB turbo
        b = self.gp.buttons
        if b.get("TR"):
            self.limit_now = float(self.cfg.get("turbo_limit", 1.0))
        elif b.get("TL"):
            self.limit_now = float(self.cfg.get("slow_limit", 0.3))
        else:
            self.limit_now = self.speed_limit

        web_fresh = (now - self.web.last_msg) < self.cfg.get("web_timeout_s", 0.5)
        web_active = web_fresh and (
            abs(self.web.x) > 0.03 or abs(self.web.y) > 0.03
            or abs(self.web.left or 0) > 0.03 or abs(self.web.right or 0) > 0.03)

        gp_ok = self.gp.connected
        frozen_to = float(self.cfg.get("gamepad_frozen_timeout_s", 0) or 0)
        if gp_ok and frozen_to > 0 and self.gp.any_input(dz) and now - self.gp.last_change > frozen_to:
            gp_ok = False
            self.warn = "Kol değeri donmuş görünüyor — güvenlik için durduruldu"
        gp_active = gp_ok and self.gp.any_input(dz)
        # Ölü adam düğmesi (V5'teki gibi "A basılı → hareket izni"): kol çubukla sürerken
        # bu düğme bırakılırsa araç durur. "" ya da none = kapalı.
        dm = str(self.cfg.get("deadman_button", "") or "").strip()
        deadman_ok = (not dm or dm.lower() == "none") or bool(b.get(dm))

        nav_fresh = self.nav_cmd is not None and now - self.nav_cmd[2] < 0.5
        self.nav_cancel = nav_fresh and (gp_active or web_active)   # elle sürüş otonomu iptal eder
        # öncelik: hareket ettirilen kol > web > otonom > ROS > takip > dur
        if gp_active:
            self.source, tgt = "kol", self._from_gamepad()
            if not deadman_ok:
                tgt = (0.0, 0.0)
                self.warn = f"Sürmek için kolda {dm} düğmesini basılı tut"
        elif web_active:
            self.source, tgt = "web", self._from_web()
        elif nav_fresh:
            thr, steer, _ = self.nav_cmd
            self.source, tgt = "otonom", mix_arcade(clamp(thr), clamp(steer), 1.0)
        elif self.ros_cmd is not None and now - self.ros_cmd[2] < float(self.cfg.get("ros_timeout_s", 0.5)):
            # ROS (Nav2 / teleop) — takip modundaki gibi yalnızca biri izlerken
            if self.supervised:
                rx, ry, _ = self.ros_cmd
                self.source, tgt = "ros", mix_arcade(clamp(ry), clamp(rx), 1.0)
            else:
                self.source, tgt = "ros", (0.0, 0.0)
                self.warn = "ROS komutu geliyor ama gözetim yok (web kapalı, kol yok) — durdu"
        elif self.follow and not self.estop:
            if self.supervised:
                self.source, tgt = "takip", self._from_follow()
            else:
                self.source, tgt = "takip", (0.0, 0.0)
                self.follow_state = "gözetim yok (web kapalı, kol yok) — durdu"
        else:
            self.source, tgt = ("kol" if gp_ok else "web" if web_fresh else "yok"), (0.0, 0.0)

        if self.source in ("kol", "web") and tgt != (0.0, 0.0):
            tgt = self._hold_heading(tgt)
        else:
            self.hold_target, self.hold_corr = None, 0.0

        if self.need_neutral:
            if (gp_ok and self.gp.any_input(dz)) or web_active:
                tgt = (0.0, 0.0)
                self.warn = "Çubukları / joystick'i ortaya bırak — sonra sürüş başlar"
            else:
                self.need_neutral = False

        lim = 1.0 if self.source == "otonom" else self.limit_now   # otonom hızını kendi ayarı belirler
        tgt = (clamp(tgt[0]) * lim, clamp(tgt[1]) * lim)
        if self.estop:
            tgt = (0.0, 0.0)
        self.target = tgt

        # Rampa ayrı ayrı: ileri/geri hız (kalkış/fren) ve dönüş hızı (dönüşe giriş/çıkış).
        # Ağır araçta dönüşü yumuşak, durmayı hızlı yapmak için ikisi bağımsız ayarlanır.
        c = self.cfg
        acc, dec = num(c.get("accel_per_s", 2.5), 2.5), num(c.get("decel_per_s", 6.0), 6.0)
        tacc, tdec = num(c.get("turn_accel_per_s", acc), acc), num(c.get("turn_decel_per_s", dec), dec)
        if self.estop:
            self.out = (0.0, 0.0)
        else:
            vt, wt = (tgt[0] + tgt[1]) / 2.0, (tgt[0] - tgt[1]) / 2.0
            vo, wo = (self.out[0] + self.out[1]) / 2.0, (self.out[0] - self.out[1]) / 2.0
            vo = slew(vo, vt, acc, dec, dt)
            wo = slew(wo, wt, tacc, tdec, dt)
            self.out = (clamp(vo + wo), clamp(vo - wo))

        l, r = self.out
        m = self.mcfg
        # Trim: aynı PWM'de bir motor daha hızlıysa onu biraz kıs (düz gitme ayarı).
        # Enkodersiz geçici çözüm; kapalı çevrim hız kontrolü gelince 0'a çekilebilir.
        trim = clamp(num(m.get("trim", 0.0)), -0.3, 0.3)
        if trim > 0:
            r *= 1.0 - trim       # araç SAĞA çekiyorsa sol güçlü demektir → trim < 0
        elif trim < 0:
            l *= 1.0 + trim
        if m.get("swap_sides"):
            l, r = r, l
        if m.get("invert_left"):
            l = -l
        if m.get("invert_right"):
            r = -r
        mn, mx = int(m.get("min_pwm", 30)), int(m.get("max_pwm", 255))
        self.pwm = (to_pwm(l, mn, mx), to_pwm(r, mn, mx))
        self.stamp = now
        return self.pwm

    def snapshot(self) -> dict:
        g = self.gp
        return {
            "mode": self.mode,
            "estop": self.estop,
            "estop_reason": self.estop_reason,
            "source": self.source,
            "speed_limit": self.speed_limit,
            "limit_now": round(self.limit_now, 2),
            "target": [round(self.target[0], 3), round(self.target[1], 3)],
            "out": [round(self.out[0], 3), round(self.out[1], 3)],
            "pwm": list(self.pwm),
            "warn": self.warn,
            "follow": self.follow, "follow_state": self.follow_state,
            "heading_hold": self.heading_hold, "hold_active": self.hold_target is not None,
            "hold_target": None if self.hold_target is None else round(self.hold_target, 1),
            "hold_corr": round(self.hold_corr, 3),
            "deadman": str(self.cfg.get("deadman_button", "") or ""),
            "gamepad": {
                "connected": g.connected, "name": g.name,
                "lx": round(g.lx, 3), "ly": round(g.ly, 3),
                "rx": round(g.rx, 3), "ry": round(g.ry, 3),
                "lt": round(g.lt, 3), "rt": round(g.rt, 3),
                "hat": [g.hat_x, g.hat_y],
                "buttons": {k: v for k, v in g.buttons.items() if v},
                "raw": g.raw,
            },
        }
