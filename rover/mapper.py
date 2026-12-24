"""LiDAR haritalama — iki harita birden:

1) SLAM haritası (BreezySLAM RMHC-SLAM). Taramaları birbiriyle eşleştirerek hem haritayı
   hem aracın konumunu bulur. Enkoder (yol) + IMU (yön) varsa bunlar SLAM'e ön tahmin
   olarak verilir (pose_change); yoksa yalnızca tarama eşleştirmeyle çalışır.
2) Enkoder haritası (odometri haritası). LiDAR noktaları YALNIZCA enkoder + IMU'nun
   bulduğu konuma göre yerleştirilir, eşleştirme yapılmaz. SLAM ile karşılaştırınca
   enkoder/IMU'nun ne kadar kaydığını gösterir (patinaj, kalibrasyon hatası).

Koordinatlar (ikisinde de aynı, ROS map_server ile uyumlu):
  araç başlangıçta haritanın ortasında, SAĞA (+x) bakar · +y = yukarı (aracın solu)
  yön açısı + = saat yönünün tersine (sola dönüş)
Harita gri tonlu bayt dizisi, satır 0 = en üst: 0 = engel (siyah), 127 = bilinmiyor, 255 = boş.

RPLIDAR açıları saat yönünde ve 0° = önde verir. BreezySLAM saat yönünün tersini ve
0° = arkayı bekler. Dönüşüm: slam_açı = 180 − lidar_açı (simülasyonla doğrulandı).
"""
from __future__ import annotations

import json
import logging
import math
import os
import threading
import time

import numpy as np

log = logging.getLogger("map")

try:
    from breezyslam.algorithms import RMHC_SLAM
    from breezyslam.sensors import Laser
except Exception:
    RMHC_SLAM = None


def lidar_to_slam_angle(a_deg: float) -> float:
    """RPLIDAR (saat yönü, 0° = ön) → BreezySLAM (saat yönü tersi, 0° = arka)."""
    return (180.0 - a_deg) % 360.0


SLAM_BINS = 361          # BreezySLAM dilim i ↔ yön (−180 + i)°, saat yönü tersi, 0 = ön → lidar açısı 180 − i
UNKNOWN = 1              # BreezySLAM bu değeri (≤ hole_width/2) hiç işlemez: "ölçüm yok, bilinmiyor"


def slam_bins(scan, offset_deg=0.0, max_mm=8000.0, min_mm=150.0, gap=2, no_return="skip"):
    """LiDAR turunu BreezySLAM'in sabit 1°'lik dizisine çevir (açı listesi VERMEDEN).

    Açı listesi verilirse BreezySLAM eksik ışınları komşular arasında enterpolasyonla doldurur:
    dönüş gelmeyen yönlere (uzak koridor, cam, siyah yüzey) SAHTE DUVAR çizer. Burada:
      ölçüm var            → mesafe (mm)
      yalnızca 'dönüş yok' → no_return='skip': bilinmiyor (atla) · 'free': o yön 8 m'ye kadar boş
      hiç örnek yok        → en fazla `gap` dilimlik boşluk, iki yanı AYNI yüzeyse doldurulur; değilse bilinmiyor
    """
    hit = [0.0] * 360
    miss = [False] * 360
    for a, d, _ in scan:
        i = int(round(180.0 - (a + offset_deg))) % 360
        if min_mm <= d < max_mm:
            if hit[i] == 0.0 or d < hit[i]:
                hit[i] = d
        elif d <= 0 or d >= max_mm:
            miss[i] = True
    out = [UNKNOWN] * SLAM_BINS
    for i in range(360):
        if hit[i]:
            out[i] = int(hit[i])
        elif miss[i] and no_return == "free":
            out[i] = 0
        else:
            lj = next((j for j in range(1, gap + 1) if hit[(i - j) % 360]), None)
            rj = next((j for j in range(1, gap + 1) if hit[(i + j) % 360]), None)
            if lj and rj:
                dl, dr = hit[(i - lj) % 360], hit[(i + rj) % 360]
                if abs(dl - dr) < 0.08 * min(dl, dr):
                    out[i] = int(dl + (dr - dl) * lj / (lj + rj))
    out[360] = out[0]
    return out


class Mapper(threading.Thread):
    def __init__(self, mcfg: dict, lcfg: dict):
        super().__init__(daemon=True, name="mapper")
        self.size = int(mcfg.get("size_px", 400))
        self.meters = float(mcfg.get("size_m", 16))
        self.res = self.size / self.meters                     # piksel / metre
        self.save_dir = os.path.expanduser(mcfg.get("save_dir", "~/rover_maps"))
        self.max_mm = float(lcfg.get("max_range_m", 8)) * 1000
        self.offset = float(lcfg.get("mount_offset_deg", 0))
        self.scan_hz = float(lcfg.get("scan_hz", 5.5))
        self.hole_mm = int(mcfg.get("hole_width_mm", 400))
        self.quality = int(mcfg.get("map_quality", 50))
        want = str(mcfg.get("slam", "auto")).lower()
        self.use_slam = RMHC_SLAM is not None and want != "off"
        self.slam_odom = str(mcfg.get("slam_odometry", "auto")).lower() != "off"
        self.no_return = str(mcfg.get("no_return", "skip")).lower()
        if self.use_slam:
            self.mode = "SLAM (BreezySLAM)"
        elif RMHC_SLAM is None and want != "off":
            self.mode = "SLAM KURULU DEĞİL — yalnızca anlık noktalar (bash install.sh)"
        else:
            self.mode = "yerel ızgara (SLAM kapalı)"
        # app.py doldurur: () -> (toplam_yol_m (işaretli), yön_derece) ya da None (odometri yok)
        self.odom_fn = None
        self.paused = False
        self.lock = threading.Lock()
        self._new = threading.Event()
        self._scan = None
        self.updates = 0
        self.map_version = 0
        self.odom_used = False
        self.localize = False                  # True: kayıtlı harita yüklendi → harita DONDURULUR, yalnızca konum bulunur
        self.loaded_name = None
        self.points: dict[str, list[float]] = {}   # adlandırılmış noktalar (A, B, istasyonlar…) metre, harita koordinatı
        self.pose_seq = 0                      # her SLAM konum güncellemesinde artar (navigasyon için)
        self._reset_state()

    def _reset_state(self):
        with self.lock:
            c = self.size / 2
            if self.use_slam:
                self.laser = Laser(SLAM_BINS, self.scan_hz, 360, int(self.max_mm))
                self.slam = RMHC_SLAM(self.laser, self.size, self.meters,
                                      map_quality=self.quality, hole_width_mm=self.hole_mm)
                self._raw = bytearray(self.size * self.size)
                self._grid = None
            else:
                self._grid = np.full((self.size, self.size), 127.0, dtype=np.float32)
            self.mapbytes = bytes([127]) * (self.size * self.size)
            self._ogrid = np.full((self.size, self.size), 127, dtype=np.uint8)   # enkoder haritası
            self.odombytes = self._ogrid.tobytes()
            self.pose = (0.0, 0.0, 0.0)            # SLAM: x_m, y_m, yön° (başlangıca göre)
            self.pose_px = (c, c, 0.0)             # ekran: px, py (satır aşağı), ekran açısı° (saat yönü)
            self.trail: list[tuple[float, float]] = []
            self.odom_pose = None                  # (x_m, y_m, yön°) başlangıca göre
            self.odom_px = (c, c, 0.0)
            self.odom_trail: list[tuple[float, float]] = []
            self._odom0 = None                     # sıfırlamadaki (yol, yön)
            self._odom_last = None                 # son taramadaki (yol, yön, zaman)
            self._ox = self._oy = 0.0
            self.updates = 0
            self.map_version += 1

    # ---- dış arayüz --------------------------------------------------
    def push_scan(self, scan):
        self._scan = scan
        self._new.set()

    def reset(self):
        self.localize = False
        self.loaded_name = None
        self.points = {}
        self._reset_state()
        log.info("Harita sıfırlandı")

    # ---- kayıtlı haritada çalışma (lokalizasyon) ---------------------
    def _safe(self, name: str) -> str:
        return "".join(ch for ch in str(name) if ch.isalnum() or ch in "-_")

    def load(self, name: str, pose: tuple[float, float, float] | None = None) -> dict:
        """Kayıtlı haritayı yükle ve DONDUR: SLAM artık haritayı değiştirmez, yalnızca aracın
        bu haritadaki konumunu bulur (fabrika rotaları için). pose verilmezse araç haritanın
        başlangıç noktasında (haritalamaya başlanan yer) ve başlangıç yönünde kabul edilir."""
        if not self.use_slam:
            raise RuntimeError("SLAM yok (BreezySLAM kurulu değil) — harita yüklenemez")
        safe = self._safe(name)
        base = os.path.join(self.save_dir, safe)
        with open(base + ".pgm", "rb") as f:
            raw = f.read()
        parts = raw.split(b"\n", 3)
        if parts[0].strip() != b"P5":
            raise ValueError("PGM değil")
        w, h = (int(v) for v in parts[1].split())
        data = parts[3]
        if w != self.size or h != self.size or len(data) < w * h:
            raise ValueError(f"harita boyutu {w}×{h}, ayardaki {self.size}×{self.size} ile aynı olmalı")
        meta = {}
        if os.path.exists(base + ".json"):
            try:
                with open(base + ".json", encoding="utf-8") as f:
                    meta = json.load(f)
            except Exception:
                meta = {}
        if abs(float(meta.get("size_m", self.meters)) - self.meters) > 1e-6:
            raise ValueError(f"harita {meta.get('size_m')} m, ayardaki {self.meters} m ile aynı olmalı")
        screen = np.frombuffer(data[:w * h], dtype=np.uint8).reshape(h, w)
        self._reset_state()
        with self.lock:
            self.slam.setmap(bytearray(screen[::-1].tobytes()))     # ekran → BreezySLAM (y yukarı)
            self.mapbytes = screen.tobytes()
        self.localize = True
        self.loaded_name = safe
        self.points = {k: [float(t) for t in v[:3]] for k, v in (meta.get("points") or {}).items()}
        self.set_pose(*(pose or (0.0, 0.0, 0.0)))
        log.info("Harita yüklendi (lokalizasyon): %s", safe)
        return {"name": safe, "points": self.points}

    def set_pose(self, x_m: float, y_m: float, th_deg: float):
        """Aracın haritadaki konumunu elle ver (RViz'deki '2D Pose Estimate' gibi)."""
        if not self.use_slam:
            return
        half = self.meters / 2
        with self.lock:
            p = self.slam.position
            p.x_mm, p.y_mm, p.theta_degrees = (x_m + half) * 1000.0, (y_m + half) * 1000.0, float(th_deg)
            self.slam.position = p
        self.pose = (x_m, y_m, float(th_deg))
        self.pose_px = ((x_m + half) * self.res, self.size - (y_m + half) * self.res, -float(th_deg))
        self.trail = []
        self.pose_seq += 1
        self._odom_last = None

    def set_point(self, name: str, x_m: float | None, y_m: float | None = None, th_deg: float | None = None):
        """Adlandırılmış nokta kaydet/sil. th_deg verilirse araç o noktaya o yöne dönerek varır.
        Yüklü haritaya bağlıysa onun .json dosyasına da yazılır."""
        key = self._safe(name)[:20] or "N"
        if x_m is None:
            self.points.pop(key, None)
        else:
            v = [round(float(x_m), 3), round(float(y_m), 3)]
            if th_deg is not None:
                v.append(round((float(th_deg) + 180.0) % 360.0 - 180.0, 1))
            self.points[key] = v
        if self.loaded_name:
            p = os.path.join(self.save_dir, self.loaded_name + ".json")
            try:
                meta = {}
                if os.path.exists(p):
                    with open(p, encoding="utf-8") as f:
                        meta = json.load(f)
                meta["points"] = self.points
                with open(p, "w", encoding="utf-8") as f:
                    json.dump(meta, f)
            except Exception as e:
                log.warning("Nokta kaydedilemedi: %s", e)
        return key

    def m_to_px(self, x_m: float, y_m: float) -> tuple[float, float]:
        half = self.meters / 2
        return (x_m + half) * self.res, self.size - (y_m + half) * self.res

    def px_to_m(self, px: float, py: float) -> tuple[float, float]:
        half = self.meters / 2
        return px / self.res - half, (self.size - py) / self.res - half

    def set_paused(self, p: bool):
        self.paused = p

    def run(self):
        while True:
            self._new.wait()
            self._new.clear()
            scan = self._scan
            if scan is None or self.paused:
                continue
            try:
                self._update(scan)
            except Exception as e:
                log.warning("Harita güncellenemedi: %s", e)
                time.sleep(0.5)

    # ---- odometri ----------------------------------------------------
    def _odom_step(self):
        """Enkoder yolu + yönünden bu taramaya kadarki değişim: (dyol_mm, dyön°, dt) ya da None."""
        o = self.odom_fn() if self.odom_fn else None
        now = time.monotonic()
        if o is None:
            self._odom_last = None
            return None
        dist, yaw = o
        if self._odom0 is None:
            self._odom0 = (dist, yaw)
        # enkoder haritası için başlangıca göre konum (yönü de başlangıca göre)
        last = self._odom_last
        self._odom_last = (dist, yaw, now)
        if last is None:
            self.odom_pose = (self._ox, self._oy, yaw - self._odom0[1])
            return None
        dd = dist - last[0]
        dth = (yaw - last[1] + 180.0) % 360.0 - 180.0
        if abs(dd) > 1.0 or abs(dth) > 45.0:
            # bir taramada 1 m / 45° olamaz: odometri ya da IMU sıfırlandı → bu adımı atla, yeni başlangıç al
            self._odom0 = (dist - (last[0] - self._odom0[0]), yaw - (last[1] - self._odom0[1]))
            return None
        mid = math.radians((last[1] - self._odom0[1]) + dth / 2)
        self._ox += dd * math.cos(mid)
        self._oy += dd * math.sin(mid)
        self.odom_pose = (self._ox, self._oy, yaw - self._odom0[1])
        return dd * 1000.0, dth, max(now - last[2], 1e-3)

    def _paint_odom(self, scan):
        """LiDAR noktalarını enkoder/IMU konumuna göre enkoder haritasına işle."""
        x0, y0, th = self.odom_pose
        c, res = self.size / 2, self.res
        a = np.array([p[0] for p in scan], dtype=np.float32)
        d = np.array([p[1] for p in scan], dtype=np.float32) / 1000.0
        ok = (d > 0.05) & (d < self.max_mm / 1000.0)
        w = np.radians(th - (a[ok] + self.offset))          # dünya açısı (saat yönü tersi)
        px = (c + (x0 + d[ok] * np.cos(w)) * res).astype(np.int32)
        py = (c - (y0 + d[ok] * np.sin(w)) * res).astype(np.int32)
        m = (px >= 0) & (px < self.size) & (py >= 0) & (py < self.size)
        g = self._ogrid
        g[py[m], px[m]] = np.maximum(g[py[m], px[m]].astype(np.int16) - 60, 0).astype(np.uint8)
        # aracın geçtiği yer boş (beyaz) işaretlenir
        cx, cy = int(c + x0 * res), int(c - y0 * res)
        if 1 <= cx < self.size - 1 and 1 <= cy < self.size - 1:
            g[cy - 1:cy + 2, cx - 1:cx + 2] = 255
        self.odombytes = g.tobytes()
        self.odom_px = (c + x0 * res, c - y0 * res, -th)
        if not self.odom_trail or math.dist(self.odom_trail[-1], self.odom_px[:2]) > 1.5:
            self.odom_trail.append((round(self.odom_px[0], 1), round(self.odom_px[1], 1)))
            self.odom_trail = self.odom_trail[-2000:]

    # ---- güncelleme --------------------------------------------------
    def _update(self, scan):
        step = self._odom_step()
        if self.odom_pose is not None:
            self._paint_odom(scan)
        if self.use_slam:
            if sum(1 for _, d, _ in scan if 0 < d < self.max_mm) < 60:
                return
            bins = slam_bins(scan, self.offset, self.max_mm, no_return=self.no_return)
            pc = step if (self.slam_odom and step is not None) else None
            self.odom_used = pc is not None
            with self.lock:
                self.slam.update(bins, pose_change=pc, should_update_map=not self.localize)
                x_mm, y_mm, th = self.slam.getpos()
                self.slam.getmap(self._raw)
                # BreezySLAM satırları y yukarı doğru artar → ekran için dikey çevir
                flipped = np.frombuffer(bytes(self._raw), dtype=np.uint8).reshape(self.size, self.size)[::-1]
                self.mapbytes = flipped.tobytes()
            half = self.meters / 2
            self.pose = (x_mm / 1000 - half, y_mm / 1000 - half, th)
            self.pose_px = (x_mm / 1000 * self.res, self.size - y_mm / 1000 * self.res, -th)
            self.pose_seq += 1
            if not self.trail or math.dist(self.trail[-1], self.pose_px[:2]) > 1.5:
                self.trail.append((round(self.pose_px[0], 1), round(self.pose_px[1], 1)))
                self.trail = self.trail[-2000:]
        else:
            # SLAM yok: araç merkezli anlık iz (araç ortada, SAĞA bakar — diğer haritalarla aynı yön)
            g = self._grid
            g += (127.0 - g) * 0.15
            c, res = self.size / 2, self.res
            for a, d, _ in scan:
                if not (0 < d < self.max_mm):
                    continue
                w = math.radians(-(a + self.offset))
                px, py = int(c + d / 1000 * math.cos(w) * res), int(c - d / 1000 * math.sin(w) * res)
                if 0 <= px < self.size and 0 <= py < self.size:
                    g[py, px] = max(0.0, g[py, px] - 90)
            with self.lock:
                self.mapbytes = g.astype(np.uint8).tobytes()
            self.pose_px = (self.size / 2, self.size / 2, 0.0)
        self.updates += 1

    def map_bytes(self) -> bytes:
        with self.lock:
            return bytes(self.mapbytes)

    def odom_bytes(self) -> bytes:
        return bytes(self.odombytes)

    # ---- kaydetme ----------------------------------------------------
    def save(self, name: str = "") -> str:
        os.makedirs(self.save_dir, exist_ok=True)
        safe = "".join(ch for ch in name if ch.isalnum() or ch in "-_") or time.strftime("harita_%Y%m%d_%H%M%S")
        base = os.path.join(self.save_dir, safe)
        with open(base + ".pgm", "wb") as f:
            f.write(f"P5\n{self.size} {self.size}\n255\n".encode() + self.map_bytes())
        with open(base + "_enkoder.pgm", "wb") as f:
            f.write(f"P5\n{self.size} {self.size}\n255\n".encode() + self.odom_bytes())
        # ROS map_server uyumlu yaml (resolution m/piksel, origin = sol alt köşe)
        half = self.meters / 2
        with open(base + ".yaml", "w") as f:
            f.write(f"image: {safe}.pgm\nresolution: {1 / self.res:.4f}\norigin: [{-half:.3f}, {-half:.3f}, 0.0]\n"
                    "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
        with open(base + ".json", "w") as f:
            json.dump({"size_px": self.size, "size_m": self.meters, "mode": self.mode,
                       "pose": self.pose, "trail": self.trail[-500:], "odom_trail": self.odom_trail[-500:],
                       "points": self.points,
                       "saved": time.strftime("%Y-%m-%d %H:%M:%S")}, f)
        log.info("Harita kaydedildi: %s.pgm", base)
        if self.localize:
            self.loaded_name = safe
        return safe

    def list_saved(self) -> list[dict]:
        if not os.path.isdir(self.save_dir):
            return []
        out = []
        for fn in sorted(os.listdir(self.save_dir), reverse=True):
            if fn.endswith(".pgm") and not fn.endswith("_enkoder.pgm"):
                p = os.path.join(self.save_dir, fn)
                out.append({"name": fn[:-4], "kb": round(os.path.getsize(p) / 1024, 1),
                            "time": time.strftime("%Y-%m-%d %H:%M", time.localtime(os.path.getmtime(p)))})
        return out

    def delete(self, name: str) -> bool:
        safe = "".join(ch for ch in name if ch.isalnum() or ch in "-_")
        ok = False
        for ext in (".pgm", "_enkoder.pgm", ".yaml", ".json"):
            p = os.path.join(self.save_dir, safe + ext)
            if os.path.exists(p):
                os.remove(p)
                ok = True
        return ok

    def snapshot(self) -> dict:
        return {"mode": self.mode, "slam": self.use_slam, "paused": self.paused,
                "size_px": self.size, "size_m": self.meters, "updates": self.updates,
                "odom_used": self.odom_used, "odom": self.odom_pose is not None,
                "pose": [round(self.pose[0], 3), round(self.pose[1], 3), round(self.pose[2], 1)],
                "pose_px": [round(v, 1) for v in self.pose_px],
                "odom_px": [round(v, 1) for v in self.odom_px],
                "odom_pose": None if self.odom_pose is None else [round(v, 3) for v in self.odom_pose],
                "version": self.map_version,
                "localize": self.localize, "loaded": self.loaded_name, "points": self.points,
                "res": self.res}
