"""Enkoder → teker hızı ve odometri (diferansiyel sürüş).

Mega 20 Hz'de toplam sayımları ve kendi zamanını yollar: $C,<sol>,<sağ>,<ms>
Burada iki mesaj arasındaki farktan teker hızı (m/s), kat edilen yol ve
yön (yaw) hesaplanır. Donanımdan bağımsızdır, testler doğrudan bunu dener.

⚠ Teker enkoderi zemindeki KAYMAYI göremez: teker patinaj yaparsa enkoder
"gittim" der ama araç gitmemiştir. Bu yüzden enkoder yaw'ı kaygan zeminde
kayar; kesin yön için ileride IMU (jiroskop) ya da LiDAR eşleştirmesi gerekir.
"""
from __future__ import annotations

import math
import time


class Odometry:
    def __init__(self, cfg: dict, swap_sides: bool = False):
        self.swap = bool(swap_sides)
        self.apply(cfg, reset=False)
        # IMU bağlıysa yön açısı enkoder farkından değil jiroskoptan alınır (patinajdan etkilenmez).
        # app.py doldurur: radyan döndüren fonksiyon ya da IMU hazır değilse None.
        self.yaw_provider = None
        self.yaw_src = "enkoder"
        self.reset()

    def apply(self, cfg: dict, reset: bool = True):
        """Kalibrasyon değerlerini (yeniden) uygula. Her teker kendi sayım/tur değerini alabilir
        (counts_per_rev_left / _right); yoksa ortak counts_per_rev kullanılır."""
        self.cfg = dict(cfg)
        d = float(cfg.get("wheel_diameter_m", 0) or 0)
        cpr = float(cfg.get("counts_per_rev", 0) or 0)
        cl = float(cfg.get("counts_per_rev_left", 0) or 0) or cpr
        cr = float(cfg.get("counts_per_rev_right", 0) or 0) or cpr
        self.mpc = [math.pi * d / cl if cl > 0 and d > 0 else 0.0,
                    math.pi * d / cr if cr > 0 and d > 0 else 0.0]     # metre / sayım, sol-sağ
        self.m_per_count = (self.mpc[0] + self.mpc[1]) / 2
        self.track = float(cfg.get("track_width_m", 0) or 0)  # iki teker arası (merkezden merkeze)
        self.alpha = float(cfg.get("speed_filter", 0.5))      # 0..1, 1 = filtre yok
        self.inv_l = bool(cfg.get("invert_left"))
        self.inv_r = bool(cfg.get("invert_right"))
        if reset:
            self.reset()

    def reset(self):
        self._prev = None            # (sol, sağ, ms)
        self.count = [0, 0]          # yön düzeltilmiş toplam sayım
        self.raw = [0, 0]            # yön düzeltmesiz (kalibrasyon sihirbazı tersliği bundan anlar)
        self.cps = [0.0, 0.0]        # sayım/sn
        self.speed = [0.0, 0.0]      # m/s
        self.dist = 0.0              # aracın merkezinin kat ettiği yol (m)
        self.travel = 0.0            # işaretli yol (ileri +, geri −) — SLAM'e verilir
        self.last_t = 0.0            # son mesajın Pi zamanı (monotonic)
        self.stall = [0.0, 0.0]      # o teker PWM aldığı hâlde sayım değişmeden geçen süre (sn)
        self.warn = ""
        self.x = self.y = self.yaw = 0.0   # m, m, rad (başlangıca göre; +yaw = sola dönüş)
        self.msgs = 0
        self.glitches = 0

    @property
    def calibrated(self) -> bool:
        return self.mpc[0] > 0 and self.mpc[1] > 0

    def update(self, raw_l: int, raw_r: int, ms: int):
        """Mega'dan gelen ham toplam sayım (Motor 1, Motor 2) ve Mega zamanı."""
        # swap_sides: Pi'nin "sol"u Mega'nın Motor 2'si demektir → enkoderler de yer değiştirir
        l, r = (raw_r, raw_l) if self.swap else (raw_l, raw_r)
        self.raw = [l, r]
        if self.inv_l:
            l = -l
        if self.inv_r:
            r = -r
        self.msgs += 1
        self.last_t = time.monotonic()
        prev, self._prev = self._prev, (l, r, ms)
        self.count = [l, r]
        if prev is None:
            return
        dt = (ms - prev[2]) / 1000.0
        if dt <= 0 or dt > 1.0:          # Mega resetlendi ya da mesaj kaçtı → bu aralığı atla
            self.glitches += 1
            self.cps = [0.0, 0.0]
            self.speed = [0.0, 0.0]
            return
        dl, dr = l - prev[0], r - prev[1]
        a = self.alpha
        self.cps = [a * dl / dt + (1 - a) * self.cps[0], a * dr / dt + (1 - a) * self.cps[1]]
        if not self.calibrated:
            return
        sl, sr = dl * self.mpc[0], dr * self.mpc[1]
        self.speed = [a * sl / dt + (1 - a) * self.speed[0], a * sr / dt + (1 - a) * self.speed[1]]
        ds = (sl + sr) / 2.0
        ext = self.yaw_provider() if self.yaw_provider else None
        if ext is not None:
            dth = math.atan2(math.sin(ext - self.yaw), math.cos(ext - self.yaw))
            self.yaw_src = "IMU"
        else:
            dth = (sr - sl) / self.track if self.track > 0 else 0.0
            self.yaw_src = "enkoder"
        mid = self.yaw + dth / 2.0       # ara açı ile entegrasyon (dönerken daha doğru)
        self.x += ds * math.cos(mid)
        self.y += ds * math.sin(mid)
        self.yaw = math.atan2(math.sin(self.yaw + dth), math.cos(self.yaw + dth))
        self.dist += abs(ds)
        self.travel += ds

    @property
    def fresh(self) -> bool:
        return time.monotonic() - self.last_t < 1.0

    def check_stall(self, pwm_l: int, pwm_r: int, dt: float, min_pwm: int = 30):
        """Motora belirgin PWM gidiyor ama o tarafın sayımı değişmiyorsa uyar (kablo / pin / kod)."""
        self.warn = ""
        if not self.msgs:
            return
        for i, p in enumerate((pwm_l, pwm_r)):
            moving = abs(self.cps[i]) > 1.0
            if abs(p) > min_pwm + 15 and not moving:
                self.stall[i] += dt
            else:
                self.stall[i] = 0.0
        bad = [n for n, t in zip(("sol", "sağ"), self.stall) if t > 1.5]
        if bad:
            self.warn = (" ve ".join(bad) + " enkoder sayım vermiyor: motor dönüyorsa kabloyu ve pinleri "
                         "kontrol et (sol A→D2 B→D4, sağ A→D3 B→D24)")

    def snapshot(self) -> dict:
        sl, sr = self.speed
        # düz giderken iki teker hızının farkı (%) — "araç neden sağa çekiyor" teşhisi
        avg = (abs(sl) + abs(sr)) / 2
        # yalnızca DÜZ giderken anlamlı: iki teker aynı yönde ve hızları birbirine yakın (dönüş değil)
        straight = sl * sr > 0 and abs(sl - sr) < 0.3 * avg
        diff = round((sl - sr) / avg * 100, 1) if self.calibrated and avg > 0.05 and straight else None
        return {
            "enabled": True, "calibrated": self.calibrated,
            "count": list(self.count),
            "cps": [round(v, 1) for v in self.cps],
            "speed": [round(sl, 3), round(sr, 3)],
            "diff_pct": diff,
            "dist_m": round(self.dist, 3),
            "pose": [round(self.x, 3), round(self.y, 3), round(math.degrees(self.yaw), 1)],
            "msgs": self.msgs, "yaw_src": self.yaw_src, "fresh": self.fresh, "warn": self.warn,
            "travel_m": round(self.travel, 3),
        }
