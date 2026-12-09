"""ROS 2 köprüsü (Humble / Jazzy) — AGV verisini standart ROS konularına yayınlar.

Program donanımın sahibi olmaya devam eder (Mega, LiDAR, IMU, kol, güvenlik). Bu köprü
aynı süreçte çalışır ve şunları yapar:

  Yayınlar
    /scan        sensor_msgs/LaserScan    çerçeve: laser       (her LiDAR turunda, ~5,5 Hz)
    /odom        nav_msgs/Odometry        odom → base_link     (30 Hz)
    TF           odom → base_link                              (30 Hz)
    /imu/data    sensor_msgs/Imu          çerçeve: imu_link    (50 Hz)
  Dinler
    /cmd_vel     geometry_msgs/Twist      (yalnızca ros.allow_cmd_vel: true ise; Nav2 / teleop için)

base_link → laser / imu_link sabit dönüşümleri URDF'ten gelir (ros/agv.urdf,
robot_state_publisher). Haritayı slam_toolbox çıkarır: ros2 launch ros/agv_slam.launch.py

rclpy yoksa (ROS kurulu değil ya da 'source /opt/ros/<sürüm>/setup.bash' yapılmamış) köprü
sessizce devre dışı kalır, program normal çalışır.

Açı kuralları
  RPLIDAR: 0° = ön, SAAT YÖNÜNDE artar (derece)
  ROS (REP-103): x ileri, y sol, z yukarı; açı SAAT YÖNÜNÜN TERSİNE artar (radyan)
  → ros_açı = −lidar_açı
"""
from __future__ import annotations

import logging
import math
import threading
import time

log = logging.getLogger("ros")

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from geometry_msgs.msg import Twist, TransformStamped
    from nav_msgs.msg import Odometry as OdomMsg
    from sensor_msgs.msg import Imu as ImuMsg, LaserScan
    from tf2_ros import TransformBroadcaster
    ROS_OK = True
    ROS_ERR = ""
except Exception as e:          # ROS yok
    ROS_OK = False
    ROS_ERR = str(e)

G = 9.80665


# ---------------------------------------------------------------- saf dönüşümler (test edilir)
def scan_to_ranges(scan, n_bins: int = 360, offset_deg: float = 0.0,
                   min_m: float = 0.15, max_m: float = 8.0):
    """RPLIDAR [(açı°, mm, kalite)] → ROS LaserScan.ranges (m).
    angle_min = −π, angle_increment = 2π / n_bins; bin i'nin açısı = −π + i·inc (saat yönü tersi).
    Boş bin = inf (REP-117: ölçüm yok). Aynı bine düşen noktalardan en yakını alınır."""
    inc = 2 * math.pi / n_bins
    rng = [math.inf] * n_bins
    inten = [0.0] * n_bins
    for a, d, q in scan:
        r = d / 1000.0
        if not (min_m <= r <= max_m):
            continue
        ang = -math.radians(a + offset_deg)                    # saat yönü → saat yönü tersi
        ang = (ang + math.pi) % (2 * math.pi) - math.pi         # −π .. π
        i = int(round((ang + math.pi) / inc)) % n_bins
        if r < rng[i]:
            rng[i], inten[i] = r, float(q)
    return rng, inten, -math.pi, inc


def yaw_to_quat(yaw_rad: float):
    """Yalnızca z ekseni etrafında dönüş → (x, y, z, w)."""
    return 0.0, 0.0, math.sin(yaw_rad / 2), math.cos(yaw_rad / 2)


def rpy_to_quat(roll: float, pitch: float, yaw: float):
    """Radyan, ZYX sırası (ROS ile aynı) → (x, y, z, w)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def twist_to_web(v: float, w: float, max_v: float, max_w: float):
    """cmd_vel (m/s, rad/s) → denetleyicinin −1..1 girdisi (y = gaz, x = direksiyon; + x = sağa)."""
    y = max(-1.0, min(1.0, v / max_v)) if max_v > 0 else 0.0
    x = max(-1.0, min(1.0, -w / max_w)) if max_w > 0 else 0.0   # ROS'ta +w = sola dönüş
    return x, y


# ---------------------------------------------------------------- köprü
class RosBridge:
    def __init__(self, cfg: dict, rover):
        self.cfg = cfg
        self.rover = rover
        self.enabled = bool(cfg.get("enabled", True))
        self.status = "kapalı (config)" if not self.enabled else ("başlatılıyor" if ROS_OK else
                      "ROS bulunamadı (source /opt/ros/<sürüm>/setup.bash)")
        self.node = None
        self.scans = 0
        self.cmd_vel_last = 0.0
        self._lock = threading.Lock()
        self._pending_scan = None

    @property
    def active(self) -> bool:
        return self.node is not None

    def start(self):
        if not (self.enabled and ROS_OK):
            if self.enabled and not ROS_OK:
                log.info("ROS köprüsü devre dışı: %s", ROS_ERR)
            return
        try:
            if not rclpy.ok():
                rclpy.init(args=None)
            self.node = _AgvNode(self)
            threading.Thread(target=self._spin, daemon=True, name="ros").start()
            self.status = "çalışıyor"
            log.info("ROS köprüsü başladı (ROS_DOMAIN_ID ortam değişkeni geçerli)")
        except Exception as e:
            self.status = f"hata: {e}"
            log.warning("ROS köprüsü başlatılamadı: %s", e)

    def _spin(self):
        try:
            rclpy.spin(self.node)
        except Exception as e:
            self.status = f"durdu: {e}"
            log.warning("ROS köprüsü durdu: %s", e)

    def on_scan(self, scan):
        if self.node is not None:
            try:
                self.node.publish_scan(scan)
                self.scans += 1
            except Exception as e:
                log.debug("scan yayınlanamadı: %s", e)

    def stop(self):
        try:
            if self.node is not None:
                self.node.destroy_node()
            if ROS_OK and rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass

    def snapshot(self) -> dict:
        return {"enabled": self.enabled, "active": self.active, "status": self.status,
                "scans": self.scans, "cmd_vel": time.monotonic() - self.cmd_vel_last < 0.5}


if ROS_OK:
    class _AgvNode(Node):
        def __init__(self, bridge: RosBridge):
            super().__init__(str(bridge.cfg.get("node_name", "agv")))
            self.b = bridge
            c = bridge.cfg
            self.frame_odom = c.get("odom_frame", "odom")
            self.frame_base = c.get("base_frame", "base_link")
            self.frame_laser = c.get("laser_frame", "laser")
            self.frame_imu = c.get("imu_frame", "imu_link")
            self.publish_tf = bool(c.get("publish_odom_tf", True))
            sensor_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                    history=HistoryPolicy.KEEP_LAST, depth=5)
            self.pub_scan = self.create_publisher(LaserScan, "scan", sensor_qos)
            self.pub_odom = self.create_publisher(OdomMsg, "odom", 10)
            self.pub_imu = self.create_publisher(ImuMsg, "imu/data", sensor_qos)
            self.tfb = TransformBroadcaster(self)
            self.create_timer(1.0 / float(c.get("odom_rate_hz", 30)), self._odom_tick)
            self.create_timer(1.0 / float(c.get("imu_rate_hz", 50)), self._imu_tick)
            if c.get("allow_cmd_vel", False):
                self.create_subscription(Twist, "cmd_vel", self._on_cmd_vel, 10)
            lc = bridge.rover.cfg["lidar"]
            self.max_m = float(lc.get("max_range_m", 8))
            self.offset = float(lc.get("mount_offset_deg", 0))
            self.scan_hz = float(lc.get("scan_hz", 5.5))
            self._last_scan_t = None

        def _stamp(self, msg):
            msg.header.stamp = self.get_clock().now().to_msg()

        # ---- /scan
        def publish_scan(self, scan):
            rng, inten, amin, inc = scan_to_ranges(scan, 360, self.offset, 0.15, self.max_m)
            m = LaserScan()
            self._stamp(m)
            m.header.frame_id = self.frame_laser
            m.angle_min, m.angle_increment = amin, inc
            m.angle_max = amin + inc * (len(rng) - 1)
            now = time.monotonic()
            period = (now - self._last_scan_t) if self._last_scan_t else 1.0 / self.scan_hz
            self._last_scan_t = now
            m.scan_time = float(min(max(period, 0.05), 1.0))
            m.time_increment = m.scan_time / len(rng)
            m.range_min, m.range_max = 0.15, self.max_m
            m.ranges, m.intensities = [float(r) for r in rng], inten
            self.pub_scan.publish(m)

        # ---- /odom + TF
        def _odom_tick(self):
            r = self.b.rover
            o, imu = r.odom, r.imu
            x = y = 0.0
            yaw = 0.0
            v = w = 0.0
            if o is not None and o.calibrated:
                x, y, yaw = o.x, o.y, o.yaw                 # o.yaw zaten IMU'dan (varsa)
                v = (o.speed[0] + o.speed[1]) / 2
                if o.track > 0:
                    w = (o.speed[1] - o.speed[0]) / o.track
            elif imu is not None and imu.ok:
                yaw = math.radians(imu.yaw)                 # enkoder yok: yalnızca yön
            if imu is not None and imu.ok:
                w = math.radians(imu.gz)
            qx, qy, qz, qw = yaw_to_quat(yaw)
            stamp = self.get_clock().now().to_msg()
            m = OdomMsg()
            m.header.stamp = stamp
            m.header.frame_id = self.frame_odom
            m.child_frame_id = self.frame_base
            p = m.pose.pose
            p.position.x, p.position.y = float(x), float(y)
            p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w = qx, qy, qz, qw
            m.twist.twist.linear.x = float(v)
            m.twist.twist.angular.z = float(w)
            cov = [0.0] * 36
            cov[0] = cov[7] = 0.05 if (o is not None and o.calibrated) else 1e3   # x, y
            cov[14] = cov[21] = cov[28] = 1e6                                     # z, roll, pitch (yok)
            cov[35] = 0.02 if (imu is not None and imu.ok) else 0.2               # yaw
            m.pose.covariance = cov
            m.twist.covariance = cov
            self.pub_odom.publish(m)
            if self.publish_tf:
                t = TransformStamped()
                t.header.stamp = stamp
                t.header.frame_id = self.frame_odom
                t.child_frame_id = self.frame_base
                t.transform.translation.x, t.transform.translation.y = float(x), float(y)
                t.transform.rotation.x, t.transform.rotation.y = qx, qy
                t.transform.rotation.z, t.transform.rotation.w = qz, qw
                self.tfb.sendTransform(t)

        # ---- /imu/data
        def _imu_tick(self):
            imu = self.b.rover.imu
            if imu is None or not imu.ok:
                return
            m = ImuMsg()
            self._stamp(m)
            m.header.frame_id = self.frame_imu
            q = rpy_to_quat(math.radians(imu.roll), math.radians(imu.pitch), math.radians(imu.yaw))
            m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w = q
            m.orientation_covariance = [0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.05]
            gx, gy, _ = imu.gyro
            m.angular_velocity.x = math.radians(gx)
            m.angular_velocity.y = math.radians(gy)
            m.angular_velocity.z = math.radians(imu.gz)
            ax, ay, az = imu.acc
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = ax * G, ay * G, az * G
            self.pub_imu.publish(m)

        # ---- /cmd_vel
        def _on_cmd_vel(self, msg):
            c = self.b.cfg
            x, y = twist_to_web(msg.linear.x, msg.angular.z, float(c.get("max_linear_mps", 0.5)),
                                float(c.get("max_angular_rps", 1.0)))
            ctrl = self.b.rover.ctrl
            ctrl.ros_cmd = (x, y, time.monotonic())
            self.b.cmd_vel_last = time.monotonic()
else:
    _AgvNode = None
