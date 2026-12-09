"""Donanımsız testler:  python3 -m pytest -q tests   (ya da: python3 tests/test_core.py)"""
import os
import pty
import sys
import threading
import time
import tty

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from rover import proto
from rover.control import DriveController, mix_arcade, shape, slew, to_pwm

CFG = {"mode": "arcade", "speed_limit": 1.0, "deadzone": 0.08, "expo": 1.0, "steer_gain": 1.0,
       "accel_per_s": 100, "decel_per_s": 100, "web_timeout_s": 0.5, "auto_arm": True}
MOT = {"min_pwm": 45, "max_pwm": 255}


def test_deadman_button():
    """V5 davranışı: kolla sürerken A basılı değilse araç durur."""
    c = armed(dict(CFG, deadman_button="A"))
    c.gp.connected, c.gp.ly = True, 1.0
    c.step(0.02)
    assert c.pwm == (0, 0) and "A" in c.warn            # A yok → hareket yok
    c.gp.buttons["A"] = True
    c.step(0.04)
    assert c.pwm[0] > 0 and c.pwm[1] > 0                # A basılı → sürer
    c.gp.buttons["A"] = False
    c.step(0.06)
    assert c.pwm == (0, 0)                              # A bırakıldı → durur
    c.web.y, c.web.last_msg = 1.0, 0.06                 # web sürüşünü ölü adam etkilemez
    c.gp.ly = 0.0
    c.step(0.08)
    assert c.source == "web" and c.pwm[0] > 0
    off = armed(dict(CFG, deadman_button=""))           # kapalıyken eski davranış
    off.gp.connected, off.gp.ly = True, 1.0
    off.step(0.02)
    assert off.pwm[0] > 0


def test_proto_roundtrip():
    line = proto.encode("M", 120, -80).decode()
    assert proto.decode(line) == ["M", "120", "-80"]
    assert proto.decode(line.replace("120", "121")) is None


def test_shape_and_mix():
    assert shape(0.05, 0.08, 1.0) == 0.0
    assert abs(shape(1.0, 0.08, 1.6) - 1.0) < 1e-9
    assert mix_arcade(1, 0, 1) == (1, 1)
    l, r = mix_arcade(1, 1, 1)
    assert (l, r) == (1.0, 0.0)               # oran korunur, 1'e sığdırılır
    assert mix_arcade(0, 1, 1) == (1, -1)     # yerinde dönüş


def test_pwm():
    assert to_pwm(0, 45, 255) == 0
    assert to_pwm(1, 45, 255) == 255
    assert to_pwm(-1, 45, 255) == -255
    assert 45 <= to_pwm(0.02, 45, 255) < 50


def test_slew():
    v = 0.0
    for _ in range(10):
        v = slew(v, 1.0, 2.0, 6.0, 0.05)
    assert abs(v - 1.0) < 1e-9
    assert abs(slew(1.0, 0.0, 2.0, 6.0, 0.1) - 0.4) < 1e-9


def armed(cfg=None, mot=None, t=0.0):
    """Nötr bir adım atıp 'ortaya bırak' kilidini çözülmüş denetleyici döndürür."""
    c = DriveController(dict(cfg or CFG), dict(mot or MOT))
    c._last = t
    c.step(t)
    assert not c.need_neutral
    return c


def test_neutral_latch_blocks_held_stick():
    c = DriveController(dict(CFG), MOT)
    c._last = 0
    c.gp.connected, c.gp.ly = True, 1.0          # açılışta çubuk itili
    for i in range(1, 20):
        c.step(i * 0.02)
    assert c.pwm == (0, 0) and c.warn
    c.gp.ly = 0.0
    c.step(0.5)
    c.gp.ly = 1.0
    c.step(0.52)
    assert c.pwm[0] > 0                          # ortaya döndükten sonra sürer
    c.set_estop(True); c.set_estop(False)        # kilit açılınca yine nötr ister
    c.step(0.54)
    assert c.pwm == (0, 0)


def test_bad_web_values_are_safe():
    from rover.control import num, clamp
    assert num("a") == 0.0 and num(float("nan")) == 0.0 and num(None, 5) == 5
    c = armed()
    c.set_speed_limit(float("nan"))
    assert c.speed_limit == 1.0
    c.web.x, c.web.y = clamp(num(float("nan"))), clamp(num("x"))
    c.web.last_msg = 0.01
    c.step(0.02)
    assert c.pwm == (0, 0)


def test_web_timeout_stops():
    t = 100.0
    c = armed(t=t)
    c.web.y, c.web.last_msg = 1.0, t
    c.step(t + 0.02)
    assert c.pwm[0] > 200 and c.pwm[1] > 200 and c.source == "web"
    c.step(t + 1.0)                            # 0.5 sn'den eski → dur
    assert c.pwm == (0, 0)


def test_gamepad_priority_and_estop():
    t = 50.0
    c = armed(t=t)
    c.gp.connected, c.gp.ly = True, 1.0
    c.web.y, c.web.last_msg = -1.0, t
    c.step(t + 0.02)
    assert c.source == "kol" and c.pwm[0] > 0
    c.set_estop(True, "test")
    c.step(t + 0.04)
    assert c.pwm == (0, 0)
    c.gp.connected = False                     # kol koptu + E-STOP kalktı → web
    c.set_estop(False)
    c.web.y = 0.0
    c.step(t + 0.06)                           # nötr → kilit çözülür
    c.web.y, c.web.last_msg = -1.0, t + 0.06
    c.step(t + 0.08)
    assert c.source == "web" and c.pwm[0] < 0


def test_tank_and_trigger_modes():
    c = armed(dict(CFG, mode="tank"))
    c.gp.connected, c.gp.ly, c.gp.ry = True, 1.0, -1.0
    c.step(0.02)
    assert c.pwm[0] > 0 > c.pwm[1]
    c.set_mode("trigger")
    c.gp.ly = c.gp.ry = 0
    c.gp.rt = 1.0
    c.step(0.04)
    assert c.pwm[0] > 0 and c.pwm[1] > 0


def test_invert_and_limit():
    c = armed(dict(CFG, speed_limit=0.5), dict(MOT, invert_left=True))
    c.gp.connected, c.gp.ly = True, 1.0
    c.step(0.02)
    assert c.pwm[0] < 0 < c.pwm[1]
    assert abs(c.pwm[1] - to_pwm(0.5, 45, 255)) <= 1
    c.gp.buttons["TR"] = True                  # turbo
    c.step(0.04)
    assert c.pwm[1] == 255


def test_ld06_crc_rejects_corruption():
    from rover.lidar import ld06_crc
    body = bytes([0x54, 0x2C]) + bytes(range(44))
    pkt = body + bytes([ld06_crc(body)])
    assert ld06_crc(pkt[:46]) == pkt[46]
    bad = bytearray(pkt); bad[10] ^= 1
    assert ld06_crc(bytes(bad[:46])) != bad[46]


def _frame(x, y, size=16):
    import numpy as np
    g = np.full((120, 160), 60, np.uint8)
    g[y:y + size, x:x + size] = 220
    return g


def test_motion_detector_finds_moving_square():
    from rover.tracker import MotionDetector
    md = MotionDetector({"motion_sensitivity": 0.5})
    out = []
    for i in range(20):
        out = md.update(_frame(10 + i * 4, 50))
    assert out, "hareket bulunamadı"
    cx = out[0]["box"][0] + out[0]["box"][2] / 2
    assert 0.4 < cx < 0.75                      # kare sağa kaydı (son konum ~x=86..102/160)
    still = MotionDetector({})
    for _ in range(20):
        r = still.update(_frame(50, 50))
    assert r == []                              # duran nesne → hareket yok


def test_tracker_ids_and_moving_flag():
    from rover.tracker import Tracker
    tr = Tracker({})
    det = lambda x: {"label": "person", "label_tr": "insan", "score": 0.9, "box": [x, 0.3, 0.1, 0.3]}
    ids = set()
    for i in range(10):
        ts = tr.update([det(0.2 + i * 0.02)], [], i * 0.1)   # 0.2 genişlik/sn sağa
        ids.add(ts[0].id)
    assert ids == {1}                           # aynı hedef aynı numara
    d = Tracker.to_dict(ts[0], 1.0, ego_moving=False)
    assert d["moving"] and d["vel"][0] > 0.1
    assert not Tracker.to_dict(ts[0], 1.0, ego_moving=True)["moving"]
    tr.update([], [], 3.0)                      # 1 sn'den uzun görünmedi → silinir
    assert tr.tracks == {}


def test_follow_turns_toward_target_and_is_safe():
    c = armed(dict(CFG, follow_turn_gain=1.6, follow_max_turn=0.5))
    c.set_follow(True)
    c.follow_target = {"id": 1, "ex": 0.3, "ey": 0, "w": 0.1, "h": 0.2}   # hedef sağda
    c.step(0.02)
    assert c.source == "takip" and c.pwm[0] > 0 > c.pwm[1]              # sağa döner (yerinde)
    c.follow_target = {"id": 1, "ex": 0.02, "ey": 0, "w": 0.1, "h": 0.2}  # ortada → dur
    c.step(0.04)
    assert c.pwm == (0, 0)
    c.follow_target = {"id": 1, "ex": -0.3, "ey": 0, "w": 0.1, "h": 0.2}
    c.supervised = False                                                 # web kapalı, kol yok
    c.step(0.06)
    assert c.pwm == (0, 0)
    c.supervised = True
    c.gp.connected, c.gp.ly = True, 0.8                                  # elle sürüş önceliklidir
    c.step(0.08)
    assert c.source == "kol" and c.pwm[0] > 0 and c.pwm[1] > 0
    c.set_estop(True)
    assert c.follow is False                                             # E-STOP takibi kapatır


def test_follow_cannot_start_from_estop():
    c = armed()
    c.set_estop(True)
    c.set_follow(True)                     # kolda X, E-STOP açıkken
    assert c.follow is False
    c.follow = True                        # bir şekilde açık kalmış olsa bile…
    c.set_estop(False)                     # …kilit açılınca takip kapanır
    assert c.follow is False
    c.follow_target = {"id": 1, "ex": 0.4, "ey": 0, "w": 0.1, "h": 0.2}
    c.step(0.02)
    assert c.pwm == (0, 0)


def _fake_mega(fd, stop, log, boot_s=1.5, stale=False, ident="AGV_MEGA", vbat=0, enc=False):
    """pty üzerinde Arduino taklidi: Q'ya H, P'ye p, M'yi kaydeder, T yollar.
    İlk boot_s saniye 'bootloader': bu sırada bayt gelirse gerçek Mega gibi takılır."""
    import select
    buf = b""
    last_t = 0
    if stale:   # 16U2 tamponunda kalmış eski satır: port açıldıktan birkaç ms SONRA gelir
        time.sleep(0.08)
        os.write(fd, proto.encode("T", 12000, 0, 0, 0, 999))
    t0 = time.monotonic()
    while time.monotonic() - t0 < boot_s:            # bootloader
        r, _, _ = select.select([fd], [], [], 0.02)
        if r:
            os.read(fd, 1024)
            log.append("BOOTLOADER_TAKILDI")
            return
    os.write(fd, proto.encode("H", ident, 2))  # setup() içindeki açılış mesajı
    while not stop.is_set():
        try:
            import select
            r, _, _ = select.select([fd], [], [], 0.02)
            if r:
                buf += os.read(fd, 1024)
        except OSError:
            break
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            f = proto.decode(line.decode())
            if not f:
                continue
            if f[0] == "Q":
                os.write(fd, proto.encode("H", ident, 2))
            elif f[0] == "P":
                os.write(fd, proto.encode("p", f[1]))
            elif f[0] == "M":
                log.append((int(f[1]), int(f[2])))
        if time.monotonic() - last_t > 0.1:
            last_t = time.monotonic()
            lm = log[-1] if log else (0, 0)
            os.write(fd, proto.encode("T", vbat, lm[0], lm[1], 0, 1234))
            if enc:
                ms = int((time.monotonic() - t0) * 1000)
                os.write(fd, proto.encode("C", ms, -ms // 2, ms))   # sol +1000/sn, sağ -500/sn


def test_odometry_straight_turn_and_glitch():
    import math
    from rover.odometry import Odometry
    cfg = {"counts_per_rev": 1000, "wheel_diameter_m": 1 / math.pi, "track_width_m": 0.5, "speed_filter": 1.0}
    o = Odometry(cfg)                         # 1 sayım = 1 mm
    o.update(0, 0, 0)
    o.update(500, 500, 1000)                  # 1 sn'de 0,5 m düz
    assert abs(o.x - 0.5) < 1e-9 and abs(o.yaw) < 1e-9
    assert o.speed == [0.5, 0.5] and o.snapshot()["diff_pct"] == 0.0
    o.update(500 - 196, 500 + 196, 2000)      # yerinde dönüş: 2·0,196/0,5 ≈ 0,785 rad ≈ 45°
    assert abs(math.degrees(o.yaw) - 45) < 0.2 and abs(o.x - 0.5) < 1e-9
    x = o.x
    o.update(0, 0, 50)                        # Mega resetlendi (zaman geri gitti) → atla
    assert o.glitches == 1 and o.x == x and o.speed == [0.0, 0.0]
    # swap + invert: Pi'nin solu Mega'nın Motor 2'si
    s = Odometry(dict(cfg, invert_right=True), swap_sides=True)
    s.update(0, 0, 0)
    s.update(-100, 300, 1000)                 # ham M1=-100, M2=300
    assert s.count == [300, 100]
    # kalibre edilmemişse yalnızca sayım/sn
    u = Odometry({"speed_filter": 1.0})
    u.update(0, 0, 0)
    u.update(40, 20, 500)
    assert u.cps == [80.0, 40.0] and not u.calibrated and u.x == 0


def test_trim_balances_sides():
    c = armed(CFG, dict(MOT, trim=0.1))       # sağı %10 kıs
    c.web.y, c.web.last_msg = 1.0, 0.0
    c.step(0.02)
    assert c.pwm[0] == 255 and c.pwm[1] < c.pwm[0]
    c = armed(CFG, dict(MOT, trim=-0.1))      # solu %10 kıs
    c.web.y, c.web.last_msg = 1.0, 0.0
    c.step(0.02)
    assert c.pwm[1] == 255 and c.pwm[0] < c.pwm[1]
    c = armed(CFG, dict(MOT, trim="bozuk"))   # bozuk değer → trim yok
    c.web.y, c.web.last_msg = 1.0, 0.0
    c.step(0.02)
    assert c.pwm == (255, 255)


class _FakeI2C:
    """ICM20948 ya da MPU6050 taklidi: WHO_AM_I + sabit ivme/jiro."""
    def __init__(self, chip="icm", addr=0x68, gz_dps=0.0):
        self.chip, self.addr, self.gz = chip, addr, gz_dps
        self.writes = []

    def write_byte_data(self, a, r, v):
        if a != self.addr:
            raise OSError("NACK")
        self.writes.append((r, v))

    def read_byte_data(self, a, r):
        if a != self.addr:
            raise OSError("NACK")
        if self.chip == "icm":
            return 0xEA if r == 0x00 else 0
        return 0x68 if r == 0x75 else 0

    def read_i2c_block_data(self, a, r, n):
        raw = int(self.gz * 65.5)
        hi, lo = (raw >> 8) & 0xFF, raw & 0xFF
        az = (16384 >> 8, 0)
        if self.chip == "icm":   # ivme x,y,z + jiro x,y,z
            return [0, 0, 0, 0, *az, 0, 0, 0, 0, hi, lo][:n]
        return [0, 0, 0, 0, *az, 0, 0, 0, 0, 0, 0, hi, lo][:n]

    def close(self):
        pass


def test_imu_detects_chips():
    from rover.imu import detect
    d, a = detect(_FakeI2C("icm", 0x69))
    assert d.name == "ICM20948" and a == 0x69
    acc, gyro = d.read()
    assert abs(acc[2] - 1.0) < 0.01
    d, a = detect(_FakeI2C("mpu", 0x68, gz_dps=10.0))
    assert d.name == "MPU6050" and abs(d.read()[1][2] - 10.0) < 0.05
    assert detect(_FakeI2C("icm", 0x50)) is None


def test_imu_calibration_and_still_lock():
    from rover.imu import Imu
    imu = Imu({"rate_hz": 100, "calib_s": 0.5}, bus_factory=lambda: None)
    for _ in range(50):                                  # 0,5 sn dururken 1,5 °/sn sabit sıfır kayması
        imu.step((0, 0, 1), (0, 0, 1.5), 0.01, still=True)
    assert imu.calibrated and abs(imu.bias - 1.5) < 1e-6
    for _ in range(100):                                 # park halinde yaw kaymamalı
        imu.step((0, 0, 1), (0, 0, 1.6), 0.01, still=True)
    assert abs(imu.yaw) < 0.05
    for _ in range(100):                                 # 1 sn boyunca 10 °/sn sola dönüş
        imu.step((0, 0, 1), (0, 0, 11.5), 0.01, still=False)
    assert abs(imu.yaw - 10.0) < 0.1
    inv = Imu({"rate_hz": 100, "calib_s": 0.1, "yaw_axis": "-z"}, bus_factory=lambda: None)
    for _ in range(10):
        inv.step((0, 0, 1), (0, 0, 0), 0.01, still=True)
    inv.step((0, 0, 1), (0, 0, 10), 0.1, still=False)
    assert inv.yaw < 0                                   # ters takılı kart


def test_heading_hold_corrects_drift_and_is_safe():
    c = armed(dict(CFG, heading_hold=True, heading_kp=0.03, heading_kd=0.0))
    c.imu_yaw, c.imu_gz = 0.0, 0.0
    c.web.y, c.web.last_msg = 0.6, 0.0
    c.step(0.02)
    assert c.hold_target == 0.0 and c.pwm[0] == c.pwm[1]
    c.imu_yaw = 5.0                                      # araç sola kaydı → sağa dönmeli: sol > sağ
    c.web.last_msg = 0.04
    c.step(0.04)
    assert c.pwm[0] > c.pwm[1] and c.hold_corr > 0
    c.web.y, c.web.last_msg = -0.6, 0.06                 # geri giderken de sola kayma → yine sol tarafa göre düzelt
    c.hold_target, c.imu_yaw = 0.0, 5.0
    c.step(0.06)
    assert c.out[0] - c.out[1] > 0                       # sol daha az negatif = sağa dönüş momenti
    c.web.x, c.web.y, c.web.last_msg = 0.8, 0.6, 0.08    # sürücü dönüyorsa kilit bırakılır
    c.step(0.08)
    assert c.hold_target is None
    c.web.x, c.web.y, c.web.last_msg = 0.0, 0.0, 0.10    # gaz yokken düzeltme yok (duran araç dönmez)
    c.imu_yaw = 40.0
    c.step(0.10)
    assert c.target == (0.0, 0.0)
    c.imu_yaw = None                                     # IMU yok → düz açık çevrim
    c.web.y, c.web.last_msg = 0.6, 0.12
    c.step(0.12)
    assert c.hold_target is None and c.hold_corr == 0.0


def test_odometry_uses_imu_yaw():
    import math
    from rover.odometry import Odometry
    o = Odometry({"counts_per_rev": 1000, "wheel_diameter_m": 1 / math.pi, "track_width_m": 0.5,
                  "speed_filter": 1.0})
    o.yaw_provider = lambda: 0.0
    o.update(0, 0, 0)
    o.update(500, 600, 1000)          # enkoder "döndüm" diyor (patinaj) ama IMU 0 → düz say
    assert abs(o.yaw) < 1e-9 and o.yaw_src == "IMU" and abs(o.y) < 1e-9


def test_ros_scan_conversion_follows_rep103():
    import math
    from rover.ros_bridge import scan_to_ranges, rpy_to_quat, yaw_to_quat, twist_to_web
    # RPLIDAR: 0° = ön, 90° = SAĞ (saat yönü). ROS: +90° = SOL.
    rng, _, amin, inc = scan_to_ranges([(0.0, 2000, 40), (90.0, 1000, 40), (270.0, 3000, 40), (45.0, 50, 9)], 360)
    ang = lambda i: amin + i * inc
    hits = {round(math.degrees(ang(i))): r for i, r in enumerate(rng) if r != math.inf}
    assert hits == {0: 2.0, -90: 1.0, 90: 3.0}, hits          # sağ → −90°, sol → +90°, 5 cm (çok yakın) atlandı
    assert len(rng) == 360 and abs(amin + math.pi) < 1e-9
    # yön kuaterniyonu ve rpy tutarlı
    q = rpy_to_quat(0, 0, math.radians(90)); qz = yaw_to_quat(math.radians(90))
    assert all(abs(a - b) < 1e-9 for a, b in zip(q, qz)) and abs(qz[2] - math.sqrt(0.5)) < 1e-9
    # cmd_vel: +w (sola dönüş) → web x negatif (sola)
    x, y = twist_to_web(0.25, 0.5, 0.5, 1.0)
    assert (x, y) == (-0.5, 0.5)


def test_ros_cmd_vel_needs_supervision_and_times_out():
    c = armed(dict(CFG))
    c.supervised = True
    c.ros_cmd = (0.0, 0.8, 0.0)
    c.step(0.02)
    assert c.source == "ros" and c.pwm[0] > 0 and c.pwm[1] > 0
    c.supervised = False                                   # kimse izlemiyor → dur
    c.step(0.04)
    assert c.target == (0.0, 0.0) and "gözetim" in c.warn
    c.supervised = True
    c.step(0.70)                                           # 0,5 sn'den eski komut → yok sayılır
    assert c.source != "ros" and c.target == (0.0, 0.0)
    c.ros_cmd = (0.0, 0.8, 0.70)
    c.gp.connected, c.gp.ly, c.gp.buttons["A"] = True, -0.9, True   # kol her zaman önceliklidir
    c.step(0.72)
    assert c.source == "kol" and c.target[0] < 0


def test_slam_map_orientation_matches_screen():
    """BreezySLAM varsa: araç ileri (+x) gidince haritada SAĞA, sola dönünce yukarı gitmeli."""
    import math
    from rover.mapper import RMHC_SLAM, Mapper
    if RMHC_SLAM is None:
        print("   (BreezySLAM yok, atlandı)")
        return
    sys.path.insert(0, os.path.join(os.path.dirname(__file__)))
    room = [((-4, -3), (4, -3)), ((4, -3), (4, 3)), ((4, 3), (-4, 3)), ((-4, 3), (-4, -3)),
            ((1, .5), (2, .5)), ((2, .5), (2, 1.5)), ((2, 1.5), (1, 1.5)), ((1, 1.5), (1, .5)), ((-3, 1), (-3, 2.5))]

    def ray(px, py, dx, dy):
        best = 8000
        for (ax, ay), (bx, by) in room:
            ex, ey = bx - ax, by - ay
            den = dx * ey - dy * ex
            if abs(den) < 1e-9:
                continue
            t = ((ax - px) * ey - (ay - py) * ex) / den
            u = ((ax - px) * dy - (ay - py) * dx) / den
            if t > 0 and 0 <= u <= 1:
                best = min(best, t * 1000)
        return best

    m = Mapper({"size_px": 400, "size_m": 16}, {"max_range_m": 8})
    x, y, yaw = -2.0, -1.0, 0.0
    for k in range(40):                                    # 1,5 m ileri, sonra 90° sola
        if k < 25:
            x += 0.06
        else:
            yaw += math.radians(6)
        scan = [(i + 0.5, ray(x, y, math.cos(yaw - math.radians(i + 0.5)), math.sin(yaw - math.radians(i + 0.5))), 40)
                for i in range(360)]
        m._update(scan)
    px, py, th = m.pose_px
    assert px > 200 + 1.2 * 25 and abs(py - 200) < 6, m.pose_px   # sağa ~1,5 m, dikey değişmedi
    assert abs(th + 90) < 6, th                                    # ekran açısı −90° = yukarı bakıyor
    sx, sy, sth = m.pose
    assert abs(sth - 90) < 6 and sx > 1.2


def test_odometry_map_draws_where_encoder_says():
    import math
    from rover.mapper import Mapper
    m = Mapper({"size_px": 400, "size_m": 16, "slam": "off"}, {"max_range_m": 8})
    state = {"d": 0.0, "yaw": 0.0}
    m.odom_fn = lambda: (state["d"], state["yaw"])
    wall = [(0.0, 2000.0, 40)]                             # hep önde 2 m'de bir nokta
    m._update(wall)
    state["d"] = 1.0
    m._update(wall)                                        # 1 m ileri → araç x=1, nokta x=3
    assert abs(m.odom_pose[0] - 1.0) < 1e-6 and abs(m.odom_px[0] - (200 + 25)) < 0.6
    g = m._ogrid
    assert g[200, 200 + 75] < 127                          # nokta 3 m sağda (x = +3 m)
    state["d"], state["yaw"] = 1.0, 90.0                    # sola 90° döndü (tek adımda 45°'den büyük → atla)
    m._update(wall)
    assert abs(m.odom_pose[0] - 1.0) < 1e-6                # sıçrama konumu bozmadı


def _room_scan(x, y, yaw, reverse=False):
    import math
    room = [((-4, -3), (4, -3)), ((4, -3), (4, 3)), ((4, 3), (-4, 3)), ((-4, 3), (-4, -3)),
            ((1, .5), (2, .5)), ((2, .5), (2, 1.5)), ((2, 1.5), (1, 1.5)), ((1, 1.5), (1, .5)), ((-3, 1), (-3, 2.5))]
    out = []
    for i in range(360):
        a = i + 0.5
        w = yaw - math.radians(a)
        dx, dy, best = math.cos(w), math.sin(w), 8000.0
        for (ax, ay), (bx, by) in room:
            ex, ey = bx - ax, by - ay
            den = dx * ey - dy * ex
            if abs(den) < 1e-9:
                continue
            t = ((ax - x) * ey - (ay - y) * ex) / den
            u = ((ax - x) * dy - (ay - y) * dx) / den
            if t > 0 and 0 <= u <= 1:
                best = min(best, t * 1000)
        out.append((((360 - a) % 360) if reverse else a, best, 40))
    return out


def test_lidar_direction_is_detected_with_imu():
    import math
    from rover.scanfix import DirectionCheck
    for reverse in (False, True):
        chk, yaw = DirectionCheck(need=8), 0.0
        for k in range(40):                                # yerinde sağa sola dönüşler
            yaw += math.radians(8 if (k // 10) % 2 == 0 else -8)
            chk.feed(_room_scan(-1.0, -0.5, yaw, reverse), math.degrees(yaw))
        assert chk.result is reverse, (reverse, chk.snapshot())


def test_scanfixer_corrects_and_remembers(tmp=None):
    import math
    import tempfile
    from rover.scanfix import ScanFixer
    d = tempfile.mkdtemp()
    path = os.path.join(d, "yon.json")
    flips = []
    f = ScanFixer({"reverse": "auto", "deskew": False}, path, on_flip=flips.append)
    f.check.need = 8
    yaw = 0.0
    for k in range(40):
        yaw += math.radians(8 if (k // 10) % 2 == 0 else -8)
        out = f.process(_room_scan(-1.0, -0.5, yaw, reverse=True), math.degrees(yaw), 0.0, 0.14)
    assert f.reverse and flips == [True]
    # düzeltilmiş tarama doğru yönlü taramayla aynı olmalı
    good = {round(a) % 360: dd for a, dd, _ in _room_scan(-1.0, -0.5, yaw)}
    fixed = {round(a) % 360: dd for a, dd, _ in out}
    assert abs(fixed[90] - good[90]) < 1 and abs(fixed[200] - good[200]) < 1
    g = ScanFixer({"reverse": "auto"}, path)          # yeniden açılış: kayıttan ters başlar
    assert g.reverse and g.source == "kayıtlı ölçüm"
    h = ScanFixer({"reverse": "false"}, path)         # elle verilen ayar kaydı ezer
    assert not h.reverse and not h.auto


def test_deskew_rotates_points_to_scan_end():
    from rover.scanfix import deskew
    scan = [(float(i), 1000.0, 40) for i in range(0, 360, 10)]
    out = deskew(scan, 90.0, 0.2)                      # 90°/sn sola dönüş, tur 0,2 sn
    assert abs(out[0][0] - 18.0) < 1e-6                # ilk nokta 0,2 sn önce: +18°
    assert abs(out[-1][0] - 350.0) < 1e-6              # son nokta değişmez
    assert deskew(scan, 0.5, 0.2) == scan              # neredeyse dönmüyorsa dokunma


def test_slam_bins_never_invent_walls():
    from rover.mapper import SLAM_BINS, UNKNOWN, slam_bins
    scan = [(0.0, 2000.0, 40), (2.0, 2010.0, 40),       # aynı duvar, arada 1° boşluk
            (10.0, 1500.0, 40), (12.0, 4000.0, 40),     # farklı yüzeyler, arada boşluk
            (90.0, 0.0, 0), (91.0, 9000.0, 40)]         # dönüş yok / menzil dışı
    b = slam_bins(scan, max_mm=8000)
    idx = lambda a: int(round(180 - a)) % 360            # lidar açısı → dilim
    assert len(b) == SLAM_BINS and b[360] == b[0]
    assert b[idx(0)] == 2000 and b[idx(2)] == 2010
    assert 2000 <= b[idx(1)] <= 2010                     # aynı yüzeydeki küçük boşluk dolduruldu
    assert b[idx(11)] == UNKNOWN                         # 1,5 m ile 4 m arası DOLDURULMADI (sahte duvar yok)
    assert b[idx(90)] == UNKNOWN and b[idx(91)] == UNKNOWN   # dönüş yok → bilinmiyor
    assert slam_bins(scan, max_mm=8000, no_return="free")[idx(90)] == 0
    assert b[idx(200)] == UNKNOWN                        # hiç örnek yok → bilinmiyor


def test_encoder_calibration_wizard_finds_true_values():
    """Gerçek araç: sol 980, sağ 1000 sayım/tur, SOL enkoder ters bağlı, çap 0,20 m, açıklık 0,52 m."""
    import math
    import tempfile
    from rover.calib import EncoderCalib, load_calibration, save_calibration
    from rover.odometry import Odometry
    CL, CR, D, T = 980.0, 1000.0, 0.20, 0.52

    class FakeImu:
        ok, yaw = True, 0.0

    o, imu = Odometry({"speed_filter": 1.0}), FakeImu()
    cal = EncoderCalib(o, imu)
    raw = [0.0, 0.0]
    ms = [0]

    def roll(left_m, right_m, steps=50, yaw_deg=0.0):      # tekerleri yuvarla (sol ters bağlı → eksi sayar)
        for k in range(steps):
            raw[0] -= left_m / steps / (math.pi * D) * CL
            raw[1] += right_m / steps / (math.pi * D) * CR
            imu.yaw = ((imu.yaw + yaw_deg / steps + 180) % 360) - 180
            ms[0] += 20
            o.update(int(raw[0]), int(raw[1]), ms[0])
            cal.tick()

    o.update(0, 0, 0)
    # 1) 10 tur
    assert cal.start("turns")["ok"]
    roll(10 * math.pi * D, 10 * math.pi * D)
    r = cal.stop({"turns": 10}, {})
    v = r["values"]
    assert abs(v["counts_per_rev_left"] - CL) < 2 and abs(v["counts_per_rev_right"] - CR) < 2
    assert v["invert_left"] is True and v["invert_right"] is False
    cfg = dict(v)
    # 2) 5 m, sağ teker yük altında %2 daha büyük yarıçapla dönüyor gibi davransın (aynı yol, daha az sayım)
    assert cal.start("distance")["ok"]
    roll(5.0, 5.0 / 1.02)
    r = cal.stop({"distance_m": 5.0, "wheel_diameter_m": D}, cfg)
    cfg.update(r["values"])
    o.apply({**cfg, "speed_filter": 1.0})
    ms[0] += 20
    o.update(int(raw[0]), int(raw[1]), ms[0])              # gerçekte Mega 50 ms içinde yeni mesaj yollar
    mpl, mpr = o.mpc
    assert abs(mpl - math.pi * D / CL) / mpl < 0.01 and abs(mpr - (math.pi * D / CR) * 1.02) / mpr < 0.01
    # 3) yerinde 2 tur sola (IMU 720°)
    assert cal.start("spin")["ok"]
    arc = 2 * 2 * math.pi * T / 2                         # her teker 2 tur boyunca yarım açıklıkla yay çizer
    roll(-arc, arc / 1.02, steps=200, yaw_deg=720)
    r = cal.stop({}, cfg)
    assert r["ok"], r
    assert abs(r["values"]["track_width_m"] - T) < 0.01, r
    # kaydet / oku
    p = os.path.join(tempfile.mkdtemp(), "k.yaml")
    save_calibration({**cfg, **r["values"], "bilinmeyen": 1}, p)
    back = load_calibration(p)
    assert abs(back["track_width_m"] - T) < 0.01 and "bilinmeyen" not in back and back["invert_left"] is True
    # hatalı kullanım: sayım yokken anlaşılır hata
    cal.start("turns")
    r = cal.stop({"turns": 10}, {})
    assert not r["ok"] and "Sayım çok az" in r["error"]


def test_arduino_link_parses_encoder():
    test_arduino_link_over_pty(enc=True)


def test_arduino_link_over_pty_with_stale_buffer():
    test_arduino_link_over_pty(stale=True)


def test_arduino_link_with_battery_reading():
    test_arduino_link_over_pty(vbat=24150)


def test_arduino_link_rejects_wrong_board():
    """Eski paletli rover kodu (ROVER_MEGA) yüklü Mega'ya motor komutu GİTMEMELİ."""
    from rover.arduino import ArduinoLink
    master, slave = pty.openpty()
    tty.setraw(slave)
    tty.setraw(master)
    port = os.ttyname(slave)
    stop, log = threading.Event(), []
    th = threading.Thread(target=_fake_mega, args=(master, stop, log),
                          kwargs={"ident": "ROVER_MEGA", "boot_s": 0.3}, daemon=True)
    th.start()
    link = ArduinoLink({"port": port, "baud": 115200, "send_hz": 25}, lambda: (100, 100))
    link.start()
    time.sleep(6.5)
    try:
        assert not link.connected
        assert not any(isinstance(x, tuple) for x in log), "yanlış karta motor komutu gitti"
    finally:
        stop.set()
        link.stop()


def test_arduino_link_over_pty(stale=False, vbat=0, enc=False):
    from rover.arduino import ArduinoLink
    from rover.odometry import Odometry
    master, slave = pty.openpty()
    tty.setraw(slave)
    tty.setraw(master)
    port = os.ttyname(slave)
    stop, log = threading.Event(), []
    th = threading.Thread(target=_fake_mega, args=(master, stop, log),
                          kwargs={"stale": stale, "vbat": vbat, "enc": enc}, daemon=True)
    th.start()
    pwm = [(100, -100)]
    odom = Odometry({"speed_filter": 1.0})
    link = ArduinoLink({"port": port, "baud": 115200, "send_hz": 25}, lambda: pwm[0], odom=odom)
    link.start()
    t0 = time.time()
    while time.time() - t0 < 8 and not (link.connected and link.telemetry and link.rtt_ms is not None
                                        and (not enc or odom.msgs >= 4)):
        time.sleep(0.05)
    try:
        assert "BOOTLOADER_TAKILDI" not in log, "bootloader sırasında bayt gönderildi"
        assert link.connected, link.status
        assert link.version == "2"
        assert link.telemetry["vbat"] == (round(vbat / 1000, 2) if vbat else None)   # 0 mV → ölçüm yok
        assert (100, -100) in log
        assert link.rtt_ms is not None
        if enc:
            assert 800 < odom.cps[0] < 1200 and -600 < odom.cps[1] < -400, odom.cps
            assert link.last_c.startswith("$C,")
        else:
            assert odom.msgs == 0
    finally:
        stop.set()
        link.stop()


if __name__ == "__main__":
    for k, f in list(globals().items()):
        if k.startswith("test_"):
            f()
            print("OK", k)
