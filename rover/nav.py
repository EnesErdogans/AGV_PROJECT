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
        rr = int(math.ceil(float(cfg["robot_radius_m"]) / self.cell_m))
        rm = int(math.ceil((float(cfg["robot_radius_m"]) + float(cfg["safety_margin_m"])) / self.cell_m))
        self.occ = occ
        unknown = ~free & ~occ
        self.hard = dilate(occ, rr)
        if not cfg.get("allow_unknown"):
            self.hard |= unknown
        soft = dilate(occ, rm) & ~self.hard
        self.cost = np.where(soft, 4.0, 0.0)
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


def astar(grid: Grid, start: tuple[int, int], goal: tuple[int, int]) -> list[tuple[int, int]] | None:
    """8 komşulu A*. Köşe kesmez (iki yanı da serbest değilse çapraz geçmez)."""
    n = grid.n
    hard, cost = grid.hard, grid.cost
    sr, sc = start
    gr, gc = goal
    INF = float("inf")
    g = np.full(n * n, INF)
    parent = np.full(n * n, -1, dtype=np.int64)
    closed = np.zeros(n * n, dtype=bool)
    s = sr * n + sc
    g[s] = 0.0

    def h(r, c):
        dr, dc = abs(r - gr), abs(c - gc)
        return (dr + dc) + (SQ2 - 2) * min(dr, dc)

    heap = [(h(sr, sc), 0.0, s)]
    nbrs = ((-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, SQ2), (-1, 1, SQ2), (1, -1, SQ2), (1, 1, SQ2))
    goal_i = gr * n + gc
    while heap:
        _, gcur, i = heapq.heappop(heap)
        if closed[i]:
            continue
        closed[i] = True
        if i == goal_i:
            break
        r, c = divmod(i, n)
        for dr, dc, w in nbrs:
            rr, cc = r + dr, c + dc
            if rr < 0 or cc < 0 or rr >= n or cc >= n or hard[rr, cc]:
                continue
            if dr and dc and (hard[r, cc] or hard[rr, c]):
                continue
            j = rr * n + cc
            if closed[j]:
                continue
            ng = gcur + w + cost[rr, cc] * w
            if ng < g[j]:
                g[j] = ng
                parent[j] = i
                heapq.heappush(heap, (ng + h(rr, cc), ng, j))
    if not closed[goal_i]:
        return None
    path, i = [], goal_i
    while i != -1:
        path.append(divmod(int(i), n))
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
    """Kısaltma, A*'ın kaçındığı 'pahalı' şeride orijinal yoldan daha fazla girmesin."""
    def soft_count(pts):
        return sum(1 for r, c in pts if grid.cost[r, c] > 0)
    line = _bresenham(a, b)
    return soft_count(line) > soft_count(cells[i:j + 1])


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
    """Durumlar: idle · planning · driving · rotating · blocked · waiting (mekik) · arrived · error"""

    ACTIVE = ("planning", "driving", "rotating", "blocked", "waiting")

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
        self.goal = None                     # (ad, x, y)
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
            x, y = m.points[target]
            self.goal = (target, x, y)
        else:
            self.goal = ("hedef", float(target[0]), float(target[1]))
        self._start_plan()
        return True, ""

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
            r = plan(m.map_bytes(), m.size, m.res, m.meters, self.cfg, (x, y), self.goal[1:], extra)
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
                x, y = self.mapper.points.get(nm, (None, None))
                if x is None:
                    self.state, self.msg = "error", f"'{nm}' noktası silinmiş"
                    return (0.0, 0.0)
                self.goal = (nm, x, y)
                self._start_plan()
            else:
                self.msg = f"{self.goal[0]} noktasında bekliyor · {self._wait_until - now:.0f} sn"
            return (0.0, 0.0)
        if self.state == "planning":
            return (0.0, 0.0)
        if self.state not in ("driving", "rotating", "blocked"):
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

        gx, gy = self.goal[1], self.goal[2]
        dist_goal = math.hypot(gx - x, gy - y)
        if dist_goal < float(c["goal_tol_m"]):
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
            thr = max(thr, min(float(c["min_speed"]), spd))
        self.msg = (f"{self.goal[0]} · kalan {dist_goal:.1f} m · açı {self.err_deg:+.0f}°"
                    + (" · yerinde dönüyor" if self.state == "rotating" else ""))
        self.cmd = (thr, -turn)                              # direksiyon > 0 = sağa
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
            "cmd": [round(self.cmd[0], 3), round(self.cmd[1], 3)],
        }
