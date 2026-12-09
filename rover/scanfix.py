"""LiDAR taramasını SLAM'den önce düzeltme (IMU ile).

1) Açı yönü kontrolü. RPLIDAR açıları normalde saat yönünde artar. LiDAR ters (baş aşağı)
   monte edildiyse ya da model farklıysa yön terstir ve SLAM haritası dönüşlerde yelpaze gibi
   üst üste biner (simülasyonda konum hatası 5 cm → 222 cm). Araç döndükçe ardışık iki
   taramanın birbirine göre ne kadar kaydığı ölçülür ve IMU'nun gördüğü dönüşle karşılaştırılır:
     araç SOLA (saat yönü tersi) θ döner → nesneler LiDAR'da saat yönünde +θ kayar (doğru yön)
                                          → −θ kayarsa açı yönü TERS
   Yeterli kanıt toplanınca (varsayılan 12 dönüş örneğinin %80'i) sonuç kesinleşir.

2) Dönme bozulması (deskew). Bir tur ~0,14 sn sürer; araç bu sürede dönerse taramanın başı ile
   sonu farklı yönlerden alınmış olur. IMU dönüş hızıyla her nokta turun SONUNDAKİ araç yönüne
   çevrilir (simülasyonda 30 cm → birkaç cm).
"""
from __future__ import annotations

import math

import numpy as np


def to_bins(scan, reverse: bool = False, n: int = 360) -> np.ndarray:
    """[(açı°, mm, q)] → n elemanlı mesafe dizisi (m), 0 = ölçüm yok."""
    b = np.zeros(n, dtype=np.float32)
    for a, d, _ in scan:
        if d <= 0:
            continue
        if reverse:
            a = -a
        i = int(round(a)) % n
        r = d / 1000.0
        if b[i] == 0 or r < b[i]:
            b[i] = r
    return b


def rotation_shift(prev: np.ndarray, cur: np.ndarray, max_shift: int = 30):
    """cur ≈ prev'in s derece (saat yönünde) kaydırılmışı → (s, güven 0..1). Bulunamazsa (None, 0)."""
    best, best_s, second = 1e9, None, 1e9
    for s in range(-max_shift, max_shift + 1):
        p = np.roll(prev, s)
        m = (p > 0) & (cur > 0) & (p < 6) & (cur < 6)
        if m.sum() < 60:
            continue
        e = float(np.mean(np.abs(p[m] - cur[m])))
        if e < best:
            best, second, best_s = e, best, s
        elif e < second and abs(s - best_s) > 3:
            second = e
    if best_s is None:
        return None, 0.0
    conf = max(0.0, min(1.0, (second - best) / (second + 1e-6)))
    return best_s, conf


def deskew(scan, gz_dps: float, period_s: float):
    """Tarama sırasında araç dönüyorsa her noktayı turun sonundaki yöne çevir.
    gz_dps: + = sola (saat yönü tersi). LiDAR açısı saat yönünde → a' = a + gz·(geçen süre)."""
    n = len(scan)
    if n < 2 or abs(gz_dps) < 2.0 or period_s <= 0:
        return scan
    out = []
    for i, (a, d, q) in enumerate(scan):
        lag = (1.0 - i / (n - 1)) * period_s          # bu nokta turun sonundan ne kadar önce ölçüldü
        out.append(((a + gz_dps * lag) % 360.0, d, q))
    return out


class DirectionCheck:
    """IMU dönüşü ile tarama kaymasını karşılaştırıp LiDAR açı yönünü bulur."""

    def __init__(self, need: int = 12, ratio: float = 0.8):
        self.need, self.ratio = need, ratio
        self.prev = None
        self.prev_yaw = None
        self.ref_t = 0.0
        self.agree = 0
        self.disagree = 0
        self.result = None          # None = henüz bilinmiyor, False = doğru yön, True = ters

    def reset(self):
        self.__init__(self.need, self.ratio)

    def feed(self, scan, yaw_deg, now=None):
        """yaw_deg: IMU yönü (+ = sola). Her taramada çağrılır. Yavaş dönüşlerde de çalışsın diye her
        tarama bir REFERANS taramayla karşılaştırılır: araç referanstan 6–25° dönünce ölçülür."""
        import time as _t
        if self.result is not None or yaw_deg is None:
            return self.result
        now = _t.monotonic() if now is None else now
        cur = None
        if self.prev is None:
            self.prev, self.prev_yaw, self.ref_t = to_bins(scan), yaw_deg, now
            return None
        dyaw = (yaw_deg - self.prev_yaw + 180.0) % 360.0 - 180.0
        if abs(dyaw) < 6.0:
            if now - self.ref_t > 2.0:            # dönmeden uzun süre geçti: referansı tazele
                self.prev, self.prev_yaw, self.ref_t = to_bins(scan), yaw_deg, now
            return None
        if abs(dyaw) <= 25.0:
            cur = to_bins(scan)
            s, conf = rotation_shift(self.prev, cur)
            if s is not None and conf > 0.15 and abs(s) >= 3:
                # doğru yönde: s ≈ +dyaw ; ters yönde: s ≈ −dyaw
                if (s > 0) == (dyaw > 0):
                    self.agree += 1
                else:
                    self.disagree += 1
                tot = self.agree + self.disagree
                if tot >= self.need:
                    if self.disagree / tot >= self.ratio:
                        self.result = True
                    elif self.agree / tot >= self.ratio:
                        self.result = False
        self.prev, self.prev_yaw, self.ref_t = (cur if cur is not None else to_bins(scan)), yaw_deg, now
        return self.result

    def snapshot(self) -> dict:
        return {"agree": self.agree, "disagree": self.disagree,
                "result": None if self.result is None else ("ters" if self.result else "doğru")}


class ScanFixer:
    """Her LiDAR turunu SLAM / ROS / arayüzden önce düzeltir: açı yönü (otomatik) + dönme bozulması.
    lidar.reverse: auto | true | false   ·   lidar.deskew: true | false
    'auto' sonucu dosyaya yazılır; sonraki açılışlarda baştan doğru yönle başlanır."""

    def __init__(self, cfg: dict, state_path: str, on_flip=None):
        import json
        import os
        self.cfg = cfg
        self.state_path = os.path.expanduser(state_path)
        self.on_flip = on_flip or (lambda rev: None)
        self.deskew_on = bool(cfg.get("deskew", True))
        mode = str(cfg.get("reverse", "auto")).lower()
        self.auto = mode == "auto"
        self.reverse = mode in ("true", "1", "yes", "evet")
        self.source = "config"
        if self.auto:
            self.reverse, self.source = False, "varsayılan"
            try:
                with open(self.state_path) as f:
                    self.reverse = bool(json.load(f)["reverse"])
                    self.source = "kayıtlı ölçüm"
            except Exception:
                pass
        self.check = DirectionCheck()

    def _save(self):
        import json
        import os
        try:
            os.makedirs(os.path.dirname(self.state_path), exist_ok=True)
            with open(self.state_path, "w") as f:
                json.dump({"reverse": self.reverse}, f)
        except Exception:
            pass

    def process(self, scan, imu_yaw=None, imu_gz=None, period_s=0.18):
        if self.auto and imu_yaw is not None:
            # kontrol ham tarama üzerinde: ham yön doğruysa False, terse True döner
            r = self.check.feed(scan, imu_yaw)
            if r is not None and r != self.reverse:
                self.reverse, self.source = r, "IMU ile ölçüldü"
                self._save()
                self.on_flip(r)
            elif r is not None and self.source != "IMU ile ölçüldü":
                self.source = "IMU ile doğrulandı"
                self._save()
        if self.reverse:
            scan = [((360.0 - a) % 360.0, d, q) for a, d, q in scan]
        if self.deskew_on and imu_gz is not None:
            scan = deskew(scan, imu_gz, period_s)
        return scan

    def snapshot(self) -> dict:
        c = self.check.snapshot()
        return {"reverse": self.reverse, "auto": self.auto, "source": self.source,
                "deskew": self.deskew_on, "check": c,
                "need": self.check.need}
