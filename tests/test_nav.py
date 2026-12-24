"""Otonom sürüş testleri: planlayıcı ve kapalı çevrim sürüş (sahte harita + basit araç fiziği)."""
import math
import os
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from rover.control import DriveController
from rover.nav import DEFAULTS, Navigator, plan

SIZE, METERS = 400, 16.0
RES = SIZE / METERS


def px(x, y):
    half = METERS / 2
    return int((x + half) * RES), int(SIZE - (y + half) * RES)


def room_with_wall(gap_y=(2.0, 3.6)):
    """10 × 8 m oda; ortada (x = 0) duvar, yalnızca gap_y aralığında kapı."""
    img = np.full((SIZE, SIZE), 127, np.uint8)
    x0, y0 = px(-5, 4)
    x1, y1 = px(5, -4)
    img[y0:y1, x0:x1] = 255
    img[y0:y0 + 2, x0:x1] = 0
    img[y1 - 2:y1, x0:x1] = 0
    img[y0:y1, x0:x0 + 2] = 0
    img[y0:y1, x1 - 2:x1] = 0
    wx, _ = px(0, 0)
    for yy in range(y0, y1):
        ym = (SIZE - yy) / RES - METERS / 2
        if not (gap_y[0] <= ym <= gap_y[1]):
            img[yy, wx - 1:wx + 2] = 0
    return img


class FakeMapper:
    def __init__(self, img):
        self.use_slam, self.localize = True, True
        self.size, self.meters, self.res = SIZE, METERS, RES
        self.img = img
        self.pose = (-3.0, -2.0, 0.0)
        self.pose_seq = 0
        self.points = {"A": [-3.0, -2.0], "B": [3.0, -2.0]}

    def map_bytes(self):
        return self.img.tobytes()

    def m_to_px(self, x, y):
        half = self.meters / 2
        return (x + half) * self.res, self.size - (y + half) * self.res


def test_plan_goes_through_door_and_keeps_clearance():
    img = room_with_wall()
    r = plan(img.tobytes(), SIZE, RES, METERS, {}, (-3.0, -2.0), (3.0, -2.0))
    assert r["ok"], r["msg"]
    ys = [p[1] for p in r["path"]]
    assert max(ys) > 2.0                                 # kapıdan (y 2..3.6) geçti
    assert 11.3 < r["length_m"] < 13.5                   # geometrik en kısa ≈ 2×√(3²+4.8²) = 11,3 m
    # yolun her noktası duvarlardan en az araç yarıçapı kadar uzak (yoğun örnekle)
    from rover.nav import densify
    walls = np.argwhere(img == 0)
    wm = np.c_[walls[:, 1] / RES - METERS / 2, (SIZE - walls[:, 0]) / RES - METERS / 2]
    dmin = min(np.min(np.hypot(wm[:, 0] - x, wm[:, 1] - y)) for x, y in densify(r["path"], 0.05)[3:-3])
    assert dmin >= DEFAULTS["robot_radius_m"] - 0.06, dmin


def test_plan_refuses_closed_wall_and_narrow_door():
    img = room_with_wall(gap_y=(10, 11))                # kapı yok
    r = plan(img.tobytes(), SIZE, RES, METERS, {}, (-3.0, -2.0), (3.0, -2.0))
    assert not r["ok"] and "yol" in r["msg"]
    img = room_with_wall(gap_y=(2.0, 2.6))              # 0,6 m kapı: 0,9 m çaplı araç sığmaz
    r = plan(img.tobytes(), SIZE, RES, METERS, {}, (-3.0, -2.0), (3.0, -2.0))
    assert not r["ok"]


def test_plan_uses_live_obstacles():
    img = room_with_wall(gap_y=(-4, 4))                 # duvar yok sayılır (kapı tüm boy)
    free = plan(img.tobytes(), SIZE, RES, METERS, {}, (-3.0, 0.0), (3.0, 0.0))
    assert free["ok"] and free["length_m"] < 6.5
    blocker = [(0.0, y / 10) for y in range(-15, 16)]   # araç önünde 3 m'lik engel (LiDAR)
    r = plan(img.tobytes(), SIZE, RES, METERS, {}, (-3.0, 0.0), (3.0, 0.0), blocker)
    assert r["ok"] and r["length_m"] > free["length_m"] + 0.5
    assert max(abs(p[1]) for p in r["path"]) > 1.5      # engelin etrafından dolandı


def simulate(nav, ctrl, mapper, seconds=90.0, dt=0.02, v_max=0.8, track=0.6, scan_fn=None):
    """Basit diferansiyel sürüş fiziği: komut (−1..1) × v_max = teker hızı."""
    x, y, th = mapper.pose[0], mapper.pose[1], math.radians(mapper.pose[2])
    t = 0.0
    log = []
    while t < seconds:
        cmd = nav.tick(t, True)
        ctrl.nav_cmd = None if cmd is None else (cmd[0], cmd[1], t)
        ctrl.step(t)
        l, r = ctrl.out
        vl, vr = l * v_max, r * v_max
        v, w = (vl + vr) / 2, (vr - vl) / track
        x += v * math.cos(th) * dt
        y += v * math.sin(th) * dt
        th += w * dt
        if int(t / dt) % 9 == 0:                         # SLAM ~5,5 Hz
            mapper.pose = (x, y, math.degrees(th))
            mapper.pose_seq += 1
        log.append((t, x, y, nav.state))
        if nav.state in ("arrived", "error", "idle") and t > 1:
            break
        t += dt
    return log


def wait_plan(nav):
    for _ in range(200):
        if nav.state != "planning":
            return
        time.sleep(0.02)


def test_closed_loop_reaches_goal_without_hitting_walls():
    img = room_with_wall()
    m = FakeMapper(img)
    nav = Navigator({}, m)
    ctrl = DriveController({"auto_arm": True, "accel_per_s": 1.5, "decel_per_s": 4.0,
                            "turn_accel_per_s": 1.0, "turn_decel_per_s": 3.0}, {"min_pwm": 30, "max_pwm": 255})
    ctrl.need_neutral = False
    ok, err = nav.go("B")
    assert ok, err
    wait_plan(nav)
    assert nav.state == "driving", nav.msg
    log = simulate(nav, ctrl, m)
    assert nav.state == "arrived", nav.msg
    _, x, y, _ = log[-1]
    assert math.hypot(x - 3.0, y + 2.0) < 0.35
    # gerçek iz duvarlara çarpmadı
    walls = np.argwhere(img == 0)
    wm = np.c_[walls[:, 1] / RES - METERS / 2, (SIZE - walls[:, 0]) / RES - METERS / 2]
    dmin = min(np.min(np.hypot(wm[:, 0] - px_, wm[:, 1] - py_)) for _, px_, py_, _ in log[::10])
    assert dmin > 0.3, dmin
    assert ctrl.source == "otonom" or ctrl.out == (0.0, 0.0)


def test_obstacle_stops_vehicle_and_manual_input_cancels():
    img = room_with_wall(gap_y=(-4, 4))
    m = FakeMapper(img)
    m.pose = (-3.0, 0.0, 0.0)
    blocked = {"on": False}
    nav = Navigator({"blocked_replan_s": 100}, m,
                    scan_fn=lambda: [(0.0, 400.0, 15)] if blocked["on"] else [])
    m.points["C"] = [3.0, 0.0]
    nav.go("C")
    wait_plan(nav)
    assert nav.tick(0.0) is not None and nav.cmd[0] > 0
    blocked["on"] = True                                # 0,4 m önde engel
    cmd = nav.tick(0.1)
    assert nav.state == "blocked" and cmd == (0.0, 0.0)
    blocked["on"] = False
    nav.tick(0.2)
    assert nav.state in ("driving", "rotating")
    # elle müdahale
    ctrl = DriveController({"auto_arm": True, "accel_per_s": 100, "decel_per_s": 100}, {"min_pwm": 30, "max_pwm": 255})
    ctrl.need_neutral = False
    ctrl.nav_cmd = (0.3, 0.0, 1.0)
    ctrl.web.y, ctrl.web.last_msg = 0.5, 1.0
    ctrl.step(1.0)
    assert ctrl.nav_cancel and ctrl.source == "web"


def test_split_ramps_turn_slower_than_drive():
    c = DriveController({"auto_arm": True, "accel_per_s": 2.0, "decel_per_s": 4.0,
                         "turn_accel_per_s": 0.5, "turn_decel_per_s": 4.0, "expo": 1.0, "steer_gain": 1.0,
                         "speed_limit": 1.0, "web_timeout_s": 10}, {"min_pwm": 30, "max_pwm": 255})
    c.need_neutral = False
    c.web.x, c.web.y, c.web.last_msg = 0.0, 1.0, 0.0
    for i in range(1, 11):                               # 0,2 sn düz gaz
        c.step(i * 0.02)
    v = (c.out[0] + c.out[1]) / 2
    assert abs(v - 0.4) < 0.05                           # 2,0/sn × 0,2 sn
    c.web.x, c.web.y = 1.0, 0.0                          # yerinde dönüş komutu
    for i in range(11, 21):
        c.step(i * 0.02)
    w = (c.out[0] - c.out[1]) / 2
    assert 0.05 < w < 0.15                               # 0,5/sn × 0,2 sn = 0,1


def test_c_and_python_astar_find_same_cost():
    from rover.nav import DEFAULTS as D, Grid, _astar_py, astar
    img = room_with_wall()
    g = Grid(img.tobytes(), SIZE, RES, METERS, dict(D))
    s, e = g.m_to_cell(-3.0, -2.0), g.m_to_cell(3.0, -2.0)

    def cost(cells):
        return sum((math.sqrt(2) if a[0] != b[0] and a[1] != b[1] else 1.0) * (1 + g.cost[b])
                   for a, b in zip(cells, cells[1:]))
    c_path, py_path = astar(g, s, e), _astar_py(g, s, e)
    assert c_path and py_path
    assert abs(cost(c_path) - cost(py_path)) < 1e-3


def test_path_keeps_safety_margin_from_walls():
    """2,4 m koridor, başlangıç/hedef duvara yakın: rota duvardan yarıçap + güvenlik payı
    (0,45 + 0,25 m) uzakta gider, ceza olmasa yarıçap sınırına (0,45 m) yapışırdı."""
    img = np.full((SIZE, SIZE), 255, np.uint8)
    _, ya = px(0, 1.2)
    _, yb = px(0, -1.2)
    img[ya - 2:ya, :] = 0
    img[yb:yb + 2, :] = 0
    from rover.nav import densify
    r = plan(img.tobytes(), SIZE, RES, METERS, {}, (-5.0, 0.7), (5.0, 0.7))
    assert r["ok"]
    wall_gap = [1.2 - abs(y) for x, y in densify(r["path"], 0.1) if -3 < x < 3]
    assert min(wall_gap) >= 0.7 - 0.1, min(wall_gap)
    r0 = plan(img.tobytes(), SIZE, RES, METERS, {"wall_cost": 0.0}, (-5.0, 0.7), (5.0, 0.7))
    gap0 = [1.2 - abs(y) for x, y in densify(r0["path"], 0.1) if -3 < x < 3]
    assert min(gap0) < min(wall_gap) - 0.1                  # ceza kapalıyken duvara daha yakın


def test_arrival_heading_and_stuck_detection():
    img = room_with_wall(gap_y=(-4, 4))
    m = FakeMapper(img)
    m.pose = (-3.0, 0.0, 0.0)
    m.points["D"] = [0.0, 0.0, 90.0]                      # D'ye varınca kuzeye (sola 90°) bak
    nav = Navigator({}, m)
    ctrl = DriveController({"auto_arm": True, "accel_per_s": 2.0, "decel_per_s": 4.0}, {"min_pwm": 30, "max_pwm": 255})
    ctrl.need_neutral = False
    nav.go("D")
    wait_plan(nav)
    log = simulate(nav, ctrl, m)
    assert nav.state == "arrived", nav.msg
    assert "aligning" in [st for *_, st in log]
    assert abs(((m.pose[2] - 90.0) + 180) % 360 - 180) < 12
    # sıkışma: komut var, konum değişmiyor
    m2 = FakeMapper(img)
    m2.pose = (-3.0, 0.0, 0.0)
    m2.points["E"] = [3.0, 0.0]
    nav2 = Navigator({"stuck_s": 2.0}, m2)
    nav2.go("E")
    wait_plan(nav2)
    t = 0.0
    while t < 5 and nav2.state != "error":
        nav2.tick(t)
        t += 0.05
    assert nav2.state == "error" and "ilerlemedi" in nav2.msg


def test_corner_slowdown():
    m = FakeMapper(room_with_wall())
    nav = Navigator({"corner_slow": 0.4, "corner_look_m": 1.5}, m)
    straight = [(x / 10, 0.0) for x in range(30)]
    corner = [(x / 10, 0.0) for x in range(10)] + [(0.9, y / 10) for y in range(1, 20)]
    assert nav._corner_factor(straight, 0) > 0.99
    assert abs(nav._corner_factor(corner, 0) - 0.4) < 0.05


if __name__ == "__main__":
    for n, f in list(globals().items()):
        if n.startswith("test_"):
            f()
            print("✔", n)
