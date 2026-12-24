"""Kayıtlı haritada iki nokta arası otonom sürüş (fabrikada A ↔ B yük taşıma).

1) PLANLAMA — A* (en kısa yol):
   SLAM haritası ~8 cm'lik hücrelere indirilir. Engeller aracın yarıçapı kadar şişirilir
   (araç merkezi o bölgeye giremez = duvara sürtmez); bir güvenlik payı daha "pahalı" sayılır
   (rota koridorun ortasını tercih eder). Bilinmeyen (gri) alan varsayılan olarak yasak.
   LiDAR'ın o an gördüğü engeller de (insan, palet, forklift) plana engel olarak eklenir.
   Bulunan zikzak yol, görüş hattı kısaltmasıyla düz parçalara indirilir.
2) TAKİP — pure pursuit + PID:
   Yol üzerinde aracın `lookahead_m` önündeki noktaya bakılır. Bu noktaya olan açı farkı
   PID ile dönüş komutuna çevrilir. Fark `rotate_deg`'den büyükse araç önce yerinde döner.
   Hedefe yaklaşırken (`slow_radius_m`) ve önünde engel varken yavaşlar; engel `stop_dist_m`
   içine girerse durur, `blocked_replan_s` sonra engelin etrafından yeni yol arar.
3) Kalkış / duruş / dönüş ivmesi control.py'deki rampalardan gelir (arayüzdeki PID penceresi).

Koordinatlar Mapper ile aynı: metre, harita başlangıcı (0,0), +x sağ, +y yukarı, açı + = sola (saat yönü tersi).
Komut çıkışı: (gaz, direksiyon) −1..1 — direksiyon > 0 = sağa (control.mix_arcade ile aynı).
"""
from __future__ import annotations

import heapq
import logging
import math
import threading
import time

import numpy as np

log = logging.getLogger("nav")

DEFAULTS = {
    # planlama
    "robot_radius_m": 0.45,     # aracın merkezden en uzak köşesine mesafe (+ biraz pay)
    "safety_margin_m": 0.25,    # bu kadar daha yakın geçmek "pahalı" (rota ortadan gider)
    "cell_m": 0.08,             # planlama hücresi
    "free_thresh": 140,         # harita pikseli bundan açıksa boş
    "occ_thresh": 90,           # bundan koyuysa engel
    "allow_unknown": False,     # gri (hiç görülmemiş) alandan geçmeye izin
    "wall_cost": 6.0,           # duvara yakınlık cezası (büyük = koridorun tam ortasından gider)
    # takip
    "speed": 0.35,              # düz yolda gaz (0..1, hız sınırından bağımsız)
    "min_speed": 0.12,          # yavaşlarken inilecek en düşük gaz
    "turn_max": 0.45,           # en fazla dönüş komutu (0..1)
    "lookahead_m": 0.7,         # pure pursuit bakış mesafesi (büyük = yumuşak, küçük = yola sıkı)
    "kp": 1.2,                  # dönüş PID: açı farkı (radyan) → dönüş
    "ki": 0.0,
    "kd": 0.15,
    "rotate_deg": 50.0,         # açı farkı bundan büyükse önce yerinde dön
    "goal_tol_m": 0.25,         # hedefe bu kadar yaklaşınca vardı say
    "heading_tol_deg": 8.0,     # noktaya yön verildiyse varışta bu toleransa kadar yerinde döner
    "corner_slow": 0.5,         # keskin virajda hız bu orana kadar düşer (1 = virajda yavaşlama yok)
    "corner_look_m": 1.5,       # virajı bu kadar önceden görür
    "off_path_m": 0.8,          # rotadan bu kadar uzaklaşırsa yeni yol hesaplar
    "stuck_s": 5.0,             # komut verildiği halde bu süre hiç ilerlemezse durur (sıkıştı / patinaj)
    "slow_radius_m": 1.0,       # hedefe bu mesafeden itibaren yavaşla
    # güvenlik
    "stop_dist_m": 0.6,         # önde bu mesafede engel → dur
    "slow_dist_m": 1.2,         # önde bu mesafede engel → yavaşla
    "stop_cone_deg": 35.0,      # "önde" sayılan açı (± derece)
    "blocked_replan_s": 3.0,    # engel bu kadar kalırsa etrafından yeni yol ara
    "blocked_give_up_s": 30.0,  # bu kadar açılmazsa görevi bırak
    "shuttle_wait_s": 5.0,      # mekik modunda her noktada bekleme (yükleme/boşaltma)
    "require_supervision": True,  # web sayfası açık ya da kol bağlı değilse sürme
    "max_pose_jump_m": 1.0,     # konum bir taramada bundan fazla sıçrarsa (konum kayboldu) dur
}

SQ2 = math.sqrt(2.0)


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


# ======================================================================== planlama
def dilate(mask: np.ndarray, r: int) -> np.ndarray:
    """İkili maskeyi r hücre yarıçaplı daireyle genişlet (scipy gerektirmez)."""
    if r <= 0:
        return mask.copy()
    H, W = mask.shape
    out = mask.copy()
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if (dx == 0 and dy == 0) or dx * dx + dy * dy > r * r:
                continue
            src = mask[max(0, -dy):H - max(0, dy), max(0, -dx):W - max(0, dx)]
            out[max(0, dy):H - max(0, -dy), max(0, dx):W - max(0, -dx)] |= src
    return out


def distance_cells(occ: np.ndarray) -> np.ndarray:
    """Her hücrenin en yakın engele uzaklığı (hücre). OpenCV varsa gerçek Öklid mesafesi,
    yoksa 8 komşulu dalga yayılımı (biraz kaba ama yeterli)."""
    free = (~occ).astype(np.uint8)
    try:
        import cv2
        return cv2.distanceTransform(free, cv2.DIST_L2, 5).astype(np.float32)
    except Exception:
        pass
    d = np.where(occ, 0.0, np.inf).astype(np.float32)
    H, W = d.shape
    changed = True
    while changed:                     # iki yönlü chamfer geçişi, sabitlenene kadar
        old = d.copy()
        for dy, dx, w in ((0, 1, 1.0), (1, 0, 1.0), (1, 1, SQ2), (1, -1, SQ2)):
            for sy, sx in ((dy, dx), (-dy, -dx)):
                src = d[max(0, -sy):H - max(0, sy), max(0, -sx):W - max(0, sx)] + w
                dst = d[max(0, sy):H - max(0, -sy), max(0, sx):W - max(0, -sx)]
                np.minimum(dst, src, out=dst)
        changed = not np.array_equal(old, d)
    return d


class Grid:
    """Planlama ızgarası. Hücre (satır, sütun) ↔ harita pikseli ↔ metre."""

    def __init__(self, mapbytes: bytes, size: int, res: float, meters: float, cfg: dict,
                 extra_obstacles_m=()):
        self.size, self.res, self.meters = size, res, meters
        self.ds = ds = max(1, int(round(float(cfg["cell_m"]) * res)))
        n = size // ds
        self.n = n
        img = np.frombuffer(mapbytes, dtype=np.uint8).reshape(size, size)[:n * ds, :n * ds]
        blk = img.reshape(n, ds, n, ds)
        occ = (blk < int(cfg["occ_thresh"])).any(axis=(1, 3))
        free = blk.mean(axis=(1, 3)) > float(cfg["free_thresh"])
        for x, y in extra_obstacles_m:          # LiDAR'ın şu an gördüğü engeller
            r, c = self.m_to_cell(x, y)
            if 0 <= r < n and 0 <= c < n:
                occ[r, c] = True
        self.cell_m = ds / res
        self.occ = occ
        unknown = ~free & ~occ
        # duvar mesafesi (hücre): araç yarıçapından yakını yasak, güvenlik payı içinde
        # duvara yaklaştıkça artan ceza → rota koridorun ortasından ve köşelerden uzak gider
        dist = distance_cells(occ) * self.cell_m
        rad = float(cfg["robot_radius_m"])
        margin = max(float(cfg["safety_margin_m"]), 1e-3)
        self.hard = dist <= rad
        if not cfg.get("allow_unknown"):
            self.hard |= unknown
        pen = np.clip((rad + margin - dist) / margin, 0.0, 1.0)
        self.cost = (float(cfg.get("wall_cost", 6.0)) * pen * pen).astype(np.float32)
        self.cost[self.hard] = 0.0
        self.dist_m = dist
        self.free = free

    # ---- dönüşümler
    def m_to_cell(self, x: float, y: float) -> tuple[int, int]:
        half = self.meters / 2
        px, py = (x + half) * self.res, self.size - (y + half) * self.res
        return int(py // self.ds), int(px // self.ds)

    def cell_to_m(self, r: int, c: int) -> tuple[float, float]:
        half = self.meters / 2
        px, py = (c + 0.5) * self.ds, (r + 0.5) * self.ds
        return px / self.res - half, (self.size - py) / self.res - half

    def inside(self, r: int, c: int) -> bool:
        return 0 <= r < self.n and 0 <= c < self.n

    def nearest_free(self, r: int, c: int, max_r: int) -> tuple[int, int] | None:
        """(r,c) yasaksa en yakın serbest hücre (spiral arama)."""
        if self.inside(r, c) and not self.hard[r, c]:
            return r, c
        best, bd = None, 1e9
        for dr in range(-max_r, max_r + 1):
            for dc in range(-max_r, max_r + 1):
                rr, cc = r + dr, c + dc
                d = dr * dr + dc * dc
                if d < bd and d <= max_r * max_r and self.inside(rr, cc) and not self.hard[rr, cc]:
                    best, bd = (rr, cc), d
        return best

    def line_free(self, a: tuple[int, int], b: tuple[int, int]) -> bool:
        """a→b doğrusu yasak hücreye değmiyor mu (Bresenham)."""
        (r0, c0), (r1, c1) = a, b
        dr, dc = abs(r1 - r0), abs(c1 - c0)
        sr, sc = (1 if r1 > r0 else -1), (1 if c1 > c0 else -1)
        err = dc - dr
        r, c = r0, c0
        while True:
            if self.hard[r, c]:
                return False
            if (r, c) == (r1, c1):
                return True
            e2 = 2 * err
            if e2 > -dr:
                err -= dr
                c += sc
            if e2 < dc:
                err += dc
                r += sr


_CLIB = None          # None = denenmedi, False = kullanılamıyor


def _c_astar_lib():
    """rover/astar.c'yi bir kez derleyip yükle (~/.cache/agv). gcc yoksa False."""
    global _CLIB
    if _CLIB is not None:
        return _CLIB
    _CLIB = False
    try:
        import ctypes
        import hashlib
        import os
        import subprocess
        src = os.path.join(os.path.dirname(os.path.abspath(__file__)), "astar.c")
        with open(src, "rb") as f:
            tag = hashlib.sha1(f.read()).hexdigest()[:10]
        cache = os.path.expanduser("~/.cache/agv")
        os.makedirs(cache, exist_ok=True)
        so = os.path.join(cache, f"libagv_astar_{tag}.so")
        if not os.path.exists(so):
            tmp = so + f".{os.getpid()}.tmp"
            subprocess.run(["gcc", "-O2", "-shared", "-fPIC", src, "-o", tmp, "-lm"],
                           check=True, capture_output=True, timeout=60)
            os.replace(tmp, so)
        lib = ctypes.CDLL(so)
        lib.agv_astar.restype = ctypes.c_int
        lib.agv_astar.argtypes = [ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int, ctypes.c_int,
                                  ctypes.c_void_p, ctypes.c_int]
        _CLIB = lib
        log.info("A* hızlı (C) sürümü kullanılıyor")
    except Exception as e:
        log.info("A* C sürümü kullanılamıyor (%s) — Python sürümü kullanılacak", e)
    return _CLIB


def astar(grid: Grid, start: tuple[int, int], goal: tuple[int, int], use_c: bool = True):
    """8 komşulu A*. Köşe kesmez (iki yanı da serbest değilse çapraz geçmez).
    Önce C sürümü (≈30–50 kat hızlı), olmazsa aynı algoritmanın Python sürümü."""
    lib = _c_astar_lib() if use_c else False
    if lib:
        n = grid.n
        hard = np.ascontiguousarray(grid.hard, dtype=np.uint8)
        cost = np.ascontiguousarray(grid.cost, dtype=np.float32)
        out = np.empty(n * n, dtype=np.int32)
        k = lib.agv_astar(n, hard.ctypes.data, cost.ctypes.data, start[0] * n + start[1],
                          goal[0] * n + goal[1], out.ctypes.data, n * n)
        if k > 0:
            return [divmod(int(i), n) for i in out[:k]]
        if k == 0:
            return None
    return _astar_py(grid, start, goal)


def _astar_py(grid: Grid, start: tuple[int, int], goal: tuple[int, int]) -> list[tuple[int, int]] | None:
    """Python A* (C derlenemezse). Sıcak döngü düz listelerle (numpy tek eleman erişimi yavaş)."""
    n = grid.n
    hard = grid.hard.ravel().tolist()
    cost = grid.cost.ravel().tolist()
    sr, sc = start
    gr, gc = goal
    INF = float("inf")
    N = n * n
    g = [INF] * N
    parent = [-1] * N
    closed = bytearray(N)
    s0 = sr * n + sc
    goal_i = gr * n + gc
    g[s0] = 0.0
    K = SQ2 - 2.0

    def h(i):
        r, c = divmod(i, n)
        dr, dc = abs(r - gr), abs(c - gc)
        return dr + dc + K * (dr if dr < dc else dc)

    heap = [(h(s0), s0)]
    push, pop = heapq.heappush, heapq.heappop
    orth = (-n, n, -1, 1)
    diag = ((-n - 1, -n, -1), (-n + 1, -n, 1), (n - 1, n, -1), (n + 1, n, 1))
    while heap:
        _, i = pop(heap)
        if closed[i]:
            continue
        closed[i] = 1
        if i == goal_i:
            break
        gi = g[i]
        c = i % n
        for d in orth:
            j = i + d
            if j < 0 or j >= N or (d == -1 and c == 0) or (d == 1 and c == n - 1) or hard[j] or closed[j]:
                continue
            ng = gi + 1.0 + cost[j]
            if ng < g[j]:
                g[j] = ng
                parent[j] = i
                push(heap, (ng + h(j), j))
        for d, dv, dh in diag:
            j = i + d
            if j < 0 or j >= N or (dh == -1 and c == 0) or (dh == 1 and c == n - 1) or hard[j] or closed[j]:
                continue
            if hard[i + dv] or hard[i + dh]:
                continue
            ng = gi + SQ2 * (1.0 + cost[j])
            if ng < g[j]:
                g[j] = ng
                parent[j] = i
                push(heap, (ng + h(j), j))
    if not closed[goal_i]:
        return None
    path, i = [], goal_i
    while i != -1:
        path.append(divmod(i, n))
        i = parent[i]
    return path[::-1]


def shortcut(grid: Grid, cells: list[tuple[int, int]]) -> list[tuple[int, int]]:
    """Görüş hattı kısaltması: zikzakları düz parçalara indir (güvenlik payını da gözeterek)."""
    if len(cells) <= 2:
        return cells
    out = [cells[0]]
    i = 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1:
            if grid.line_free(cells[i], cells[j]) and not _crosses_soft(grid, cells[i], cells[j], cells, i, j):
                break
            j -= 1
        out.append(cells[j])
        i = j
    return out


def _crosses_soft(grid, a, b, cells, i, j) -> bool:
    """Kısaltma, A*'ın kaçındığı duvar kenarına orijinal yoldan daha fazla girmesin
    (toplam duvar cezası, küçük bir pay ile, artmamalı)."""
    def pen(pts):
        return float(sum(grid.cost[r, c] for r, c in pts))
    return pen(_bresenham(a, b)) > pen(cells[i:j + 1]) + 0.5


def _bresenham(a, b):
    (r0, c0), (r1, c1) = a, b
    dr, dc = abs(r1 - r0), abs(c1 - c0)
    sr, sc = (1 if r1 > r0 else -1), (1 if c1 > c0 else -1)
    err = dc - dr
    r, c, out = r0, c0, []
    while True:
        out.append((r, c))
        if (r, c) == (r1, c1):
            return out
        e2 = 2 * err
        if e2 > -dr:
            err -= dr
            c += sc
        if e2 < dc:
            err += dc
            r += sr


def plan(mapbytes: bytes, size: int, res: float, meters: float, cfg: dict,
         start_m: tuple[float, float], goal_m: tuple[float, float], extra_obstacles_m=()) -> dict:
    """Metre cinsinden en kısa güvenli yol. Dönüş: {"ok", "path" [(x,y)…], "length_m", "msg", "ms"}"""
    t0 = time.perf_counter()
    cfg = {**DEFAULTS, **cfg}
    grid = Grid(mapbytes, size, res, meters, cfg, extra_obstacles_m)
    s = grid.m_to_cell(*start_m)
    gcell = grid.m_to_cell(*goal_m)
    if not grid.inside(*s) or not grid.inside(*gcell):
        return {"ok": False, "msg": "başlangıç ya da hedef haritanın dışında", "path": []}
    # araç bir engele yakın duruyorsa (şişirilmiş bölgede) en yakın serbest hücreden başla
    s2 = grid.nearest_free(*s, max_r=int(math.ceil(1.0 / grid.cell_m)))
    if s2 is None:
        return {"ok": False, "msg": "araç engellerin içinde görünüyor — konumu kontrol et", "path": []}
    g2 = grid.nearest_free(*gcell, max_r=int(math.ceil(0.8 / grid.cell_m)))
    if g2 is None:
        return {"ok": False, "msg": "hedef bir engelin üstünde ya da bilinmeyen alanda", "path": []}
    cells = astar(grid, s2, g2)
    if cells is None:
        return {"ok": False, "msg": "yol bulunamadı (geçit araç için dar ya da kapalı)", "path": [],
                "ms": round((time.perf_counter() - t0) * 1000)}
    cells = shortcut(grid, cells)
    pts = [tuple(start_m)] + [grid.cell_to_m(r, c) for r, c in cells[1:-1]] + [tuple(goal_m) if g2 == gcell
                                                                              else grid.cell_to_m(*g2)]
    length = sum(math.dist(pts[k], pts[k + 1]) for k in range(len(pts) - 1))
    return {"ok": True, "path": pts, "length_m": round(length, 2), "msg": "",
            "ms": round((time.perf_counter() - t0) * 1000), "cell_m": round(grid.cell_m, 3)}


def densify(pts, step=0.1):
    out = [pts[0]]
    for a, b in zip(pts, pts[1:]):
        d = math.dist(a, b)
        k = max(1, int(d / step))
        for i in range(1, k + 1):
            out.append((a[0] + (b[0] - a[0]) * i / k, a[1] + (b[1] - a[1]) * i / k))
    return out


# ======================================================================== sürüş
class Navigator:
    """Durumlar: idle · planning · driving · rotating · aligning (varışta yöne dönme) · blocked ·
    waiting (mekik) · arrived · error"""

    ACTIVE = ("planning", "driving", "rotating", "aligning", "blocked", "waiting")

    def __init__(self, cfg: dict, mapper, scan_fn=lambda: [], yaw_fn=lambda: None, lidar_offset_deg=0.0):
        self.cfg = cfg                       # canlı sözlük: arayüzden değişir
        for k, v in DEFAULTS.items():
            self.cfg.setdefault(k, v)
        self.mapper = mapper
        self.scan_fn = scan_fn
        self.yaw_fn = yaw_fn
        self.lidar_offset = float(lidar_offset_deg)
        self.state = "idle"
        self.msg = ""
        self.goal = None                     # (ad, x, y, varış yönü derece | None)
        self.path: list[tuple[float, float]] = []
        self._dense: list[tuple[float, float]] = []
        self._idx = 0
        self.length_m = 0.0
        self.plan_ms = 0
        self.shuttle: list[str] = []
        self._sh_i = 0
        self._wait_until = 0.0
        self._blocked_since = None
        self._replanning = False
        self._i = 0.0
        self._prev_err = None
        self._prev_t = None
        self._pose_seq = -1
        self._yaw_base = None
        self._last_pose = None
        self.front_m = None
        self.err_deg = 0.0
        self.cmd = (0.0, 0.0)
        self.trips = 0
        self._gen = 0                        # eski plan sonuçlarını yok saymak için
        self._at_goal = False                # konuma varıldı, (varsa) yöne dönülüyor
        self._prog = None                    # sıkışma takibi: (zaman, x, y, yön)
        self._offpath_t = -1e9               # son "rotadan saptı" yeniden planlama zamanı
        self.corner = 1.0                    # viraj hız çarpanı (arayüz için)

    @property
    def active(self) -> bool:
        return self.state in self.ACTIVE

    # ---- komutlar
    def go(self, target, shuttle: list[str] | None = None) -> tuple[bool, str]:
        """target: nokta adı ya da (x, y) metre. shuttle: ['A','B'] → sırayla gidip gelir."""
        m = self.mapper
        if not m.use_slam:
            return False, "SLAM yok — otonom sürüş için BreezySLAM gerekli"
        if shuttle:
            miss = [p for p in shuttle if p not in m.points]
            if miss:
                return False, f"önce haritada şu noktaları işaretle: {', '.join(miss)}"
            self.shuttle, self._sh_i = list(shuttle), 0
            target = shuttle[0]
            self.trips = 0
        else:
            self.shuttle = []
        if isinstance(target, str):
            if target not in m.points:
                return False, f"'{target}' noktası haritada yok"
            self.goal = self._point_goal(target)
        else:
            self.goal = ("hedef", float(target[0]), float(target[1]), None)
        self._start_plan()
        return True, ""

    def _point_goal(self, name):
        v = self.mapper.points[name]
        th = float(v[2]) if len(v) > 2 and v[2] is not None else None
        return (name, float(v[0]), float(v[1]), th)

    def stop(self, reason: str = ""):
        was = self.active
        self._gen += 1
        self.state = "idle"
        self.msg = reason
        self.shuttle = []
        self.path, self._dense = [], []
        self.cmd = (0.0, 0.0)
        self._blocked_since = None
        if was and reason:
            log.info("Navigasyon durdu: %s", reason)

    # ---- planlama (ayrı iş parçacığında: kontrol döngüsünü bekletmez)
    def _start_plan(self, replan=False):
        self._gen += 1
        gen = self._gen
        if not replan:
            self.state, self.msg = "planning", "yol hesaplanıyor…"
        self._replanning = True
        threading.Thread(target=self._plan_worker, args=(gen, replan), daemon=True, name="nav-plan").start()

    def obstacles_world(self) -> list[tuple[float, float]]:
        """Şu anki LiDAR taramasındaki 4 m içindeki noktalar → harita metre koordinatı."""
        x, y, th = self.pose()
        out = []
        for a, d, _ in (self.scan_fn() or []):
            if 0 < d < 4000:
                w = math.radians(th - (a + self.lidar_offset))
                out.append((x + d / 1000 * math.cos(w), y + d / 1000 * math.sin(w)))
        return out

    def _plan_worker(self, gen, replan):
        try:
            m = self.mapper
            x, y, _ = self.pose()
            extra = self.obstacles_world() if replan else []
            r = plan(m.map_bytes(), m.size, m.res, m.meters, self.cfg, (x, y), self.goal[1:3], extra)
        except Exception as e:
            log.exception("Planlama hatası")
            r = {"ok": False, "msg": f"planlama hatası: {e}", "path": []}
        self._replanning = False
        if gen != self._gen:
            return                         # bu arada durduruldu / yeni hedef verildi
        if not r["ok"]:
            if replan:
                self.msg = "engel var, etrafından yol yok — bekliyor"
                return
            self.state, self.msg, self.path = "error", r["msg"], []
            self.shuttle = []
            return
        self.path = r["path"]
        self._dense = densify(self.path, 0.1)
        self._idx = 0
        self.length_m, self.plan_ms = r["length_m"], r.get("ms", 0)
        self._i, self._prev_err = 0.0, None
        self._blocked_since = None
        self._at_goal = False
        self._prog = None
        self.state = "driving"
        self.msg = f"{self.goal[0]} noktasına · {self.length_m:.1f} m" + (" (engel etrafından)" if replan else "")
        log.info("Yol: %s → %d nokta, %.1f m, %d ms", self.goal[0], len(self.path), self.length_m, self.plan_ms)

    # ---- konum (SLAM + taramalar arası IMU ile yön)
    def pose(self) -> tuple[float, float, float]:
        m = self.mapper
        x, y, thd = m.pose
        yaw = self.yaw_fn()
        if m.pose_seq != self._pose_seq:
            self._pose_seq = m.pose_seq
            self._yaw_base = yaw
        if yaw is not None and self._yaw_base is not None:
            thd = thd + ((yaw - self._yaw_base + 180.0) % 360.0 - 180.0)
        return x, y, math.radians(thd)

    def front_distance(self) -> float | None:
        cone = float(self.cfg["stop_cone_deg"])
        best = None
        for a, d, _ in (self.scan_fn() or []):
            if d <= 0:
                continue
            ang = ((a + self.lidar_offset + 180.0) % 360.0) - 180.0     # 0 = ön, saat yönü
            if abs(ang) <= cone:
                dm = d / 1000.0
                if dm > 0.08 and (best is None or dm < best):
                    best = dm
        return best

    # ---- her kontrol adımında
    def tick(self, now: float | None = None, supervised: bool = True) -> tuple[float, float] | None:
        """Sürüş komutu (gaz, direksiyon) ya da None (otonom sürüş yok)."""
        now = time.monotonic() if now is None else now
        c = self.cfg
        if self.state == "waiting":
            if now >= self._wait_until:
                self._sh_i = (self._sh_i + 1) % len(self.shuttle)
                nm = self.shuttle[self._sh_i]
                if nm not in self.mapper.points:
                    self.state, self.msg = "error", f"'{nm}' noktası silinmiş"
                    return (0.0, 0.0)
                self.goal = self._point_goal(nm)
                self._start_plan()
            else:
                self.msg = f"{self.goal[0]} noktasında bekliyor · {self._wait_until - now:.0f} sn"
            return (0.0, 0.0)
        if self.state == "planning":
            return (0.0, 0.0)
        if self.state not in ("driving", "rotating", "aligning", "blocked"):
            return None

        x, y, th = self.pose()
        # konum sıçradı mı (SLAM kayboldu)
        if self._last_pose is not None and math.dist(self._last_pose, (x, y)) > float(c["max_pose_jump_m"]):
            self._last_pose = (x, y)
            self.stop("konum aniden sıçradı (SLAM konumu kaybetmiş olabilir) — konumu yeniden ayarla")
            self.state = "error"
            return (0.0, 0.0)
        self._last_pose = (x, y)

        if c.get("require_supervision", True) and not supervised:
            self.msg = "gözetim yok (web sayfası kapalı, kol yok) — bekliyor"
            self.cmd = (0.0, 0.0)
            return self.cmd

        gx, gy, gth = self.goal[1], self.goal[2], self.goal[3]
        dist_goal = math.hypot(gx - x, gy - y)
        if dist_goal < float(c["goal_tol_m"]):
            self._at_goal = True
        if self._at_goal and gth is not None:
            # konuma varıldı → istenen yöne yerinde dön (yükleme rampasına doğru yanaşma)
            herr = wrap_pi(math.radians(gth) - th)
            if abs(math.degrees(herr)) > float(c["heading_tol_deg"]):
                self.state = "aligning"
                tmax = float(c["turn_max"])
                turn = max(-tmax, min(tmax, float(c["kp"]) * herr))
                if abs(turn) < 0.6 * tmax:
                    turn = math.copysign(0.6 * tmax, herr)
                self.err_deg = math.degrees(herr)
                self.msg = f"{self.goal[0]} · yöne dönüyor ({self.err_deg:+.0f}°)"
                self.cmd = (0.0, -turn)
                return self._stuck_check(now, x, y, th)
        if self._at_goal:
            self._at_goal = False
            self.trips += 1
            if self.shuttle:
                self.state = "waiting"
                self._wait_until = now + float(c["shuttle_wait_s"])
                self.msg = f"{self.goal[0]} noktasına varıldı"
            else:
                self.state, self.msg = "arrived", f"{self.goal[0]} noktasına varıldı"
                self.path, self._dense = [], []
            self.cmd = (0.0, 0.0)
            return self.cmd

        # engel
        f = self.front_distance()
        self.front_m = f
        stop_d, slow_d = float(c["stop_dist_m"]), float(c["slow_dist_m"])
        if f is not None and f < stop_d:
            if self._blocked_since is None:
                self._blocked_since = now
            self.state = "blocked"
            waited = now - self._blocked_since
            self.msg = f"önde engel {f:.2f} m — bekliyor ({waited:.0f} sn)"
            if waited > float(c["blocked_give_up_s"]):
                self.stop(f"engel {c['blocked_give_up_s']:.0f} sn kalkmadı — görev bırakıldı")
                self.state = "error"
                return (0.0, 0.0)
            if waited > float(c["blocked_replan_s"]) and not self._replanning:
                self._start_plan(replan=True)
            self.cmd = (0.0, 0.0)
            self._prev_err = None
            self._prog = None
            return self.cmd
        if self.state == "blocked":
            self.state = "driving"
            self._blocked_since = None

        # pure pursuit: yolda en yakın nokta → bakış mesafesi kadar ilerisi
        pts = self._dense
        if not pts:
            return (0.0, 0.0)
        best_i, best_d = self._idx, 1e9
        for i in range(self._idx, min(len(pts), self._idx + 60)):
            d = math.hypot(pts[i][0] - x, pts[i][1] - y)
            if d < best_d:
                best_i, best_d = i, d
        self._idx = best_i
        if best_d > float(c["off_path_m"]) and not self._replanning and now - self._offpath_t > 3.0:
            # kaydı / itildi / elle kaydırıldı: bulunduğu yerden yeni yol
            self._offpath_t = now
            log.info("Rotadan %.2f m saptı — yeni yol hesaplanıyor", best_d)
            self._start_plan(replan=True)
        L = float(c["lookahead_m"])
        ti = best_i
        while ti < len(pts) - 1 and math.hypot(pts[ti][0] - x, pts[ti][1] - y) < L:
            ti += 1
        tx, ty = pts[ti]
        err = wrap_pi(math.atan2(ty - y, tx - x) - th)        # + = hedef solda
        self.err_deg = math.degrees(err)

        dt = 0.02 if self._prev_t is None else min(max(now - self._prev_t, 1e-3), 0.2)
        self._prev_t = now
        derr = 0.0 if self._prev_err is None else wrap_pi(err - self._prev_err) / dt
        self._prev_err = err
        tmax = float(c["turn_max"])
        ki = float(c["ki"])
        if ki > 0:
            self._i = max(-tmax, min(tmax, self._i + ki * err * dt))
        turn = float(c["kp"]) * err + self._i + float(c["kd"]) * derr
        turn = max(-tmax, min(tmax, turn))

        if abs(self.err_deg) > float(c["rotate_deg"]):
            self.state = "rotating"
            thr = 0.0
            if abs(turn) < 0.6 * tmax:                       # yerinde dönüşte motor ölü bölgesini aş
                turn = math.copysign(0.6 * tmax, err)
        else:
            self.state = "driving"
            spd = float(c["speed"])
            thr = spd * max(0.0, math.cos(err))
            sr = float(c["slow_radius_m"])
            if sr > 0 and dist_goal < sr:
                thr *= max(dist_goal / sr, 0.0)
            if f is not None and f < slow_d:
                thr *= max((f - stop_d) / max(slow_d - stop_d, 1e-3), 0.0)
            # virajdan önce yavaşla: önümüzdeki corner_look_m içinde yol ne kadar kırılıyor
            self.corner = self._corner_factor(pts, best_i)
            thr *= self.corner
            thr = max(thr, min(float(c["min_speed"]), spd))
        self.msg = (f"{self.goal[0]} · kalan {dist_goal:.1f} m · açı {self.err_deg:+.0f}°"
                    + (" · yerinde dönüyor" if self.state == "rotating" else ""))
        self.cmd = (thr, -turn)                              # direksiyon > 0 = sağa
        return self._stuck_check(now, x, y, th)

    def _corner_factor(self, pts, i0) -> float:
        c = self.cfg
        look = float(c["corner_look_m"])
        lo = min(max(float(c["corner_slow"]), 0.0), 1.0)
        if lo >= 1.0 or i0 >= len(pts) - 2:
            return 1.0
        a0 = math.atan2(pts[i0 + 1][1] - pts[i0][1], pts[i0 + 1][0] - pts[i0][0])
        dist, dmax, j = 0.0, 0.0, i0 + 1
        while j < len(pts) - 1 and dist < look:
            dist += math.dist(pts[j - 1], pts[j])
            a = math.atan2(pts[j + 1][1] - pts[j][1], pts[j + 1][0] - pts[j][0])
            dmax = max(dmax, abs(wrap_pi(a - a0)))
            j += 1
        return 1.0 - (1.0 - lo) * min(dmax / (math.pi / 2), 1.0)

    def _stuck_check(self, now, x, y, th):
        """Komut verildiği halde araç ne ilerliyor ne dönüyorsa (sıkıştı, teker patinaj, motor
        kapalı) dur — aksi halde motorlar boşuna yüklenir."""
        thr, steer = self.cmd
        moving_cmd = abs(thr) > 0.05 or abs(steer) > 0.15
        if not moving_cmd or self._prog is None:
            self._prog = (now, x, y, th)
            return self.cmd
        t0, x0, y0, th0 = self._prog
        if math.hypot(x - x0, y - y0) > 0.08 or abs(wrap_pi(th - th0)) > math.radians(8):
            self._prog = (now, x, y, th)
        elif now - t0 > float(self.cfg["stuck_s"]):
            self.stop(f"araç {self.cfg['stuck_s']:.0f} sn komuta rağmen ilerlemedi "
                      "(sıkıştı, patinaj ya da motor gücü yok) — kontrol et")
            self.state = "error"
            return (0.0, 0.0)
        return self.cmd

    def snapshot(self) -> dict:
        m = self.mapper
        def px(p):
            a, b = m.m_to_px(p[0], p[1])
            return [round(a, 1), round(b, 1)]
        return {
            "state": self.state, "msg": self.msg, "active": self.active,
            "goal": None if not self.goal else {"name": self.goal[0], "px": px(self.goal[1:])},
            "path_px": [px(p) for p in self.path],
            "length_m": self.length_m, "plan_ms": self.plan_ms,
            "shuttle": self.shuttle, "trips": self.trips,
            "front_m": None if self.front_m is None else round(self.front_m, 2),
            "err_deg": round(self.err_deg, 1),
            "corner": round(self.corner, 2),
            "cmd": [round(self.cmd[0], 3), round(self.cmd[1], 3)],
        }
