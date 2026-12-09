"""Hedef takibi.

MotionDetector : kamera görüntüsünde hareket eden bölgeleri bulur (AI'nın tanımadığı
                 nesneler dahil). Düşük çözünürlüklü gri kare + arka plan farkı.
                 OpenCV gerektirmez; Pi 4'te 160x120 için ~1-2 ms.
Tracker        : AI tespitlerini ve hareket bölgelerini kareler arası eşleştirir,
                 her hedefe kalıcı bir numara (#id), iz, hız ve "hareketli" bayrağı verir.

Tüm koordinatlar normalize: 0..1 (x sağa, y aşağı). Hız: görüntü genişliği / saniye.
NOT: Araç hareket ederken tüm görüntü kayar; bu yüzden araç sürülürken hareket
dedektörü duraklatılır ve hızlar "araç hareketli" diye işaretlenir.
"""
from __future__ import annotations

import math
from collections import deque

import numpy as np


def iou(a, b) -> float:
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ix = max(0.0, min(ax + aw, bx + bw) - max(ax, bx))
    iy = max(0.0, min(ay + ah, by + bh) - max(ay, by))
    inter = ix * iy
    u = aw * ah + bw * bh - inter
    return inter / u if u > 0 else 0.0


def coverage(m, a) -> float:
    """m kutusunun ne kadarı a kutusunun içinde (0..1)."""
    ix = max(0.0, min(m[0] + m[2], a[0] + a[2]) - max(m[0], a[0]))
    iy = max(0.0, min(m[1] + m[3], a[1] + a[3]) - max(m[1], a[1]))
    area = m[2] * m[3]
    return ix * iy / area if area > 0 else 0.0


def center(b):
    return b[0] + b[2] / 2, b[1] + b[3] / 2


class MotionDetector:
    def __init__(self, cfg: dict):
        self.cols, self.rows = 16, 12
        self.sens = float(cfg.get("motion_sensitivity", 0.5))  # 0..1, yüksek = daha hassas
        self.bg = None
        self.prev = None
        self.warm = 0

    def reset(self):
        self.bg = None
        self.prev = None
        self.warm = 0

    def update(self, gray: np.ndarray) -> list[dict]:
        """gray: 2B uint8 dizi (herhangi boyut, ~160x120 önerilir)."""
        g = gray.astype(np.float32)
        if self.bg is None or self.bg.shape != g.shape:
            self.bg, self.prev, self.warm = g, g, 0
            return []
        thr = 40 - 25 * self.sens                  # piksel farkı eşiği (15..40)
        diff = np.abs(g - self.bg)
        changing = np.abs(g - self.prev) > thr * 0.5
        self.prev = g
        # Uyarlamalı arka plan: değişen pikseller yavaş öğrenilir (hareketli nesne kaybolmaz),
        # artık değişmeyenler hızlı öğrenilir (duran nesne / nesnenin eski yerindeki "hayalet" ~0,5 sn'de silinir).
        alpha = np.where(changing, 0.02, 0.2).astype(np.float32)
        self.bg += (g - self.bg) * alpha
        self.warm += 1
        if self.warm < 8:
            return []
        mask = diff > thr
        h, w = mask.shape
        ch, cw = h // self.rows, w // self.cols
        cells = mask[: ch * self.rows, : cw * self.cols].reshape(self.rows, ch, self.cols, cw).mean(axis=(1, 3))
        act = cells > (0.15 - 0.1 * self.sens)
        n_act = int(act.sum())
        if n_act == 0 or n_act > 0.45 * act.size:  # hiç yok ya da ışık değişimi / kamera sarsıntısı
            return []
        # komşu hücreleri birleştir (flood fill, 8 komşuluk)
        seen = np.zeros_like(act)
        blobs = []
        for r in range(self.rows):
            for c in range(self.cols):
                if not act[r, c] or seen[r, c]:
                    continue
                stack, pts = [(r, c)], []
                seen[r, c] = True
                while stack:
                    y, x = stack.pop()
                    pts.append((y, x))
                    for dy in (-1, 0, 1):
                        for dx in (-1, 0, 1):
                            ny, nx = y + dy, x + dx
                            if 0 <= ny < self.rows and 0 <= nx < self.cols and act[ny, nx] and not seen[ny, nx]:
                                seen[ny, nx] = True
                                stack.append((ny, nx))
                if len(pts) < 2:                    # tek hücre = gürültü
                    continue
                ys = [p[0] for p in pts]
                xs = [p[1] for p in pts]
                x0, x1 = min(xs) / self.cols, (max(xs) + 1) / self.cols
                y0, y1 = min(ys) / self.rows, (max(ys) + 1) / self.rows
                blobs.append({"label": "motion", "label_tr": "hareket", "score": round(min(1.0, len(pts) / 12), 2),
                              "box": [round(x0, 4), round(y0, 4), round(x1 - x0, 4), round(y1 - y0, 4)],
                              "src": "motion"})
        return blobs


class Track:
    __slots__ = ("id", "label", "label_tr", "score", "box", "src", "first", "last", "hits",
                 "vx", "vy", "trail", "moving_since")

    def __init__(self, tid, det, t):
        self.id = tid
        self.label, self.label_tr = det["label"], det["label_tr"]
        self.score, self.box, self.src = det["score"], det["box"], det.get("src", "ai")
        self.first = self.last = t
        self.hits = 1
        self.vx = self.vy = 0.0
        self.trail = deque([center(det["box"])], maxlen=24)
        self.moving_since = None

    def update(self, det, t):
        dt = max(1e-3, t - self.last)
        (ox, oy), (nx, ny) = center(self.box), center(det["box"])
        a = 0.35                                    # hız için üstel yumuşatma
        self.vx = (1 - a) * self.vx + a * (nx - ox) / dt
        self.vy = (1 - a) * self.vy + a * (ny - oy) / dt
        self.box, self.score, self.last = det["box"], det["score"], t
        if det.get("src") == "ai":                  # AI etiketi hareket etiketinden önceliklidir
            self.label, self.label_tr, self.src = det["label"], det["label_tr"], "ai"
        self.hits += 1
        self.trail.append((nx, ny))

    @property
    def speed(self):
        return math.hypot(self.vx, self.vy)


class Tracker:
    def __init__(self, cfg: dict):
        self.move_thr = float(cfg.get("moving_speed", 0.06))   # genişlik/sn
        self.max_age = float(cfg.get("track_timeout_s", 1.0))
        self.tracks: dict[int, Track] = {}
        self.next_id = 1

    def reset(self):
        self.tracks.clear()

    def update(self, ai: list[dict], motion: list[dict], t: float) -> list[Track]:
        for d in ai:
            d.setdefault("src", "ai")
        # AI kutusuyla çakışan hareket bölgesini at (aynı nesne)
        # (hareket bölgesinin merkezi AI kutusunun içindeyse ya da tersi → aynı nesne)
        dets = list(ai) + [m for m in motion
                           if all(coverage(m["box"], a["box"]) < 0.3
                                  and not _inside(center(a["box"]), m["box"]) for a in ai)]
        # açgözlü eşleştirme: IoU, yoksa merkez mesafesi
        pairs = []
        for tid, tr in self.tracks.items():
            for j, d in enumerate(dets):
                if tr.src == "ai" and d["src"] == "ai" and tr.label != d["label"]:
                    continue
                if tr.src == "ai" and d["src"] == "motion":
                    continue                    # hareket bölgesi AI hedefinin yerini almasın
                ov = iou(tr.box, d["box"])
                dist = math.dist(center(tr.box), center(d["box"]))
                score = ov if ov > 0.1 else (0.1 - dist) if dist < 0.12 else None
                if score is not None:
                    pairs.append((score, tid, j))
        pairs.sort(reverse=True)
        used_t, used_d = set(), set()
        for _, tid, j in pairs:
            if tid in used_t or j in used_d:
                continue
            self.tracks[tid].update(dets[j], t)
            used_t.add(tid)
            used_d.add(j)
        for j, d in enumerate(dets):
            if j not in used_d:
                self.tracks[self.next_id] = Track(self.next_id, d, t)
                self.next_id += 1
        for tid in [k for k, tr in self.tracks.items() if t - tr.last > self.max_age]:
            del self.tracks[tid]
        for tr in self.tracks.values():
            mv = tr.hits >= 3 and tr.speed > self.move_thr
            if tr.src == "motion":
                mv = mv or tr.hits >= 3                # hareket dedektöründen geliyorsa zaten hareketli
            tr.moving_since = (tr.moving_since or t) if mv else None
        return list(self.tracks.values())

    @staticmethod
    def to_dict(tr: Track, t: float, ego_moving: bool) -> dict:
        return {"id": tr.id, "label": tr.label, "label_tr": tr.label_tr, "score": tr.score,
                "box": tr.box, "src": tr.src, "age": round(t - tr.first, 1),
                "stale": round(t - tr.last, 2),
                "vel": [round(tr.vx, 3), round(tr.vy, 3)], "speed": round(tr.speed, 3),
                "moving": tr.moving_since is not None and not ego_moving,
                "trail": [[round(x, 3), round(y, 3)] for x, y in tr.trail]}


def _inside(p, b) -> bool:
    return b[0] <= p[0] <= b[0] + b[2] and b[1] <= p[1] <= b[1] + b[3]
