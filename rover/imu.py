"""Waveshare 10 DOF IMU — Raspberry Pi I2C (bus 1: SDA = pin 3, SCL = pin 5).

Çip kendiliğinden tanınır (WHO_AM_I):
  • ICM20948  → 10 DOF IMU Sensor (D)   (adres 0x68 / 0x69, WHO_AM_I 0xEA)
  • MPU6050 / MPU6500 / MPU9250 / MPU9255 → eski 10 DOF sürümleri (WHO_AM_I 0x68/0x70/0x71/0x73)

Yalnızca jiroskop ve ivmeölçer kullanılır:
  • Jiroskop Z → aracın yön açısı (yaw). Kaygan zeminde düz gitmeyi bu sağlar.
  • İvmeölçer → eğim (roll / pitch), rampa ve devrilme göstergesi.
Pusula (manyetometre) KULLANILMAZ: motorlar, akü kabloları ve çelik gövde onu bozar.
Barometre (BMP280) AGV için gereksiz.

Jiroskop sıfır kayması (bias): açılışta araç dururken 2 sn ölçülür, sonra araç her
durduğunda yavaşça güncellenir. Araç dururken yaw entegre edilmez (park halinde kaymaz).
"""
from __future__ import annotations

import logging
import math
import threading
import time

log = logging.getLogger("imu")

try:
    from smbus2 import SMBus
except Exception:
    try:
        from smbus import SMBus          # python3-smbus (eski paket)
    except Exception:
        SMBus = None


def _s16(hi: int, lo: int) -> int:
    v = (hi << 8) | lo
    return v - 65536 if v & 0x8000 else v


class _ICM20948:
    name = "ICM20948"
    GYRO_LSB = 65.5        # ±500 °/sn
    ACC_LSB = 16384.0      # ±2 g

    def __init__(self, bus, addr):
        self.bus, self.addr = bus, addr
        w = lambda r, v: bus.write_byte_data(addr, r, v)
        w(0x7F, 0x00)                  # bank 0
        w(0x06, 0x80)                  # PWR_MGMT_1: reset
        time.sleep(0.1)
        w(0x7F, 0x00)
        w(0x06, 0x01)                  # uyan, en iyi saat kaynağı
        w(0x07, 0x00)                  # PWR_MGMT_2: ivme + jiro açık
        time.sleep(0.05)
        w(0x7F, 0x20)                  # bank 2
        w(0x00, 0x04)                  # GYRO_SMPLRT_DIV: 1125/(1+4) = 225 Hz
        w(0x01, (3 << 3) | (1 << 1) | 1)   # GYRO_CONFIG_1: DLPF 3 (~51 Hz), ±500 °/sn, DLPF açık
        w(0x10, 0x00); w(0x11, 0x04)   # ACCEL_SMPLRT_DIV = 4
        w(0x14, (3 << 3) | (0 << 1) | 1)   # ACCEL_CONFIG: DLPF 3, ±2 g
        w(0x7F, 0x00)                  # bank 0'a dön
        time.sleep(0.05)

    def read(self):
        d = self.bus.read_i2c_block_data(self.addr, 0x2D, 12)   # ACCEL_XOUT_H .. GYRO_ZOUT_L
        ax, ay, az = (_s16(d[i], d[i + 1]) / self.ACC_LSB for i in (0, 2, 4))
        gx, gy, gz = (_s16(d[i], d[i + 1]) / self.GYRO_LSB for i in (6, 8, 10))
        return (ax, ay, az), (gx, gy, gz)


class _MPU6xxx:
    GYRO_LSB = 65.5
    ACC_LSB = 16384.0
    NAMES = {0x68: "MPU6050", 0x70: "MPU6500", 0x71: "MPU9250", 0x73: "MPU9255"}

    def __init__(self, bus, addr, who):
        self.bus, self.addr = bus, addr
        self.name = self.NAMES.get(who, f"MPU(0x{who:02X})")
        w = lambda r, v: bus.write_byte_data(addr, r, v)
        w(0x6B, 0x80)                  # reset
        time.sleep(0.1)
        w(0x6B, 0x01)                  # uyan, PLL saat
        w(0x19, 0x04)                  # SMPLRT_DIV → 200 Hz
        w(0x1A, 0x03)                  # CONFIG: DLPF ~44 Hz
        w(0x1B, 0x08)                  # GYRO_CONFIG: ±500 °/sn
        w(0x1C, 0x00)                  # ACCEL_CONFIG: ±2 g
        time.sleep(0.05)

    def read(self):
        d = self.bus.read_i2c_block_data(self.addr, 0x3B, 14)   # ivme(6) + sıcaklık(2) + jiro(6)
        ax, ay, az = (_s16(d[i], d[i + 1]) / self.ACC_LSB for i in (0, 2, 4))
        gx, gy, gz = (_s16(d[i], d[i + 1]) / self.GYRO_LSB for i in (8, 10, 12))
        return (ax, ay, az), (gx, gy, gz)


def detect(bus, addrs=(0x68, 0x69)):
    """Bus'taki IMU'yu bul. (sürücü, adres) ya da None."""
    for a in addrs:
        try:
            bus.write_byte_data(a, 0x7F, 0x00)            # ICM20948'de bank 0 (MPU'da zararsız boş register)
            if bus.read_byte_data(a, 0x00) == 0xEA:
                return _ICM20948(bus, a), a
        except OSError:
            continue
        try:
            who = bus.read_byte_data(a, 0x75)
            if who in _MPU6xxx.NAMES:
                return _MPU6xxx(bus, a, who), a
        except OSError:
            continue
    return None


AXES = {"x": 0, "y": 1, "z": 2}


class Imu(threading.Thread):
    def __init__(self, cfg: dict, is_stationary=lambda: True, bus_factory=None):
        super().__init__(daemon=True, name="imu")
        self.cfg = cfg
        self.is_stationary = is_stationary            # app.py: motorlar 0 mı?
        self.bus_factory = bus_factory or (lambda: SMBus(int(cfg.get("bus", 1))))
        ax = str(cfg.get("yaw_axis", "z")).lower().lstrip("+-")
        self.yaw_idx = AXES.get(ax, 2)
        self.yaw_sign = -1.0 if str(cfg.get("yaw_axis", "z")).startswith("-") else 1.0
        if cfg.get("invert_yaw"):
            self.yaw_sign = -self.yaw_sign
        self.rate_hz = float(cfg.get("rate_hz", 100))
        self.connected = False
        self.status = "smbus yok (python3-smbus2 kur)" if SMBus is None and bus_factory is None else "aranıyor"
        self.chip = ""
        self.addr = None
        self.calibrated = False
        self.bias = 0.0               # °/sn
        self.gz = 0.0                 # bias düzeltilmiş yaw hızı °/sn (+ = sola dönüş)
        self.yaw = 0.0                # derece, -180..180 (+ = sola)
        self.roll = self.pitch = 0.0
        self.acc = (0.0, 0.0, 1.0)    # g (3B pencere için ham değerler)
        self.gyro = (0.0, 0.0, 0.0)   # °/sn
        self._tilt_init = False
        self.errors = 0
        self.last_ok = 0.0
        self._halt = threading.Event()
        self._cal = []

    # ---- dışarıdan --------------------------------------------------
    @property
    def ok(self) -> bool:
        return self.connected and self.calibrated and time.monotonic() - self.last_ok < 0.3

    def reset_yaw(self, deg: float = 0.0):
        self.yaw = deg

    def stop(self):
        self._halt.set()

    # ---- iç ---------------------------------------------------------
    def step(self, acc, gyro, dt: float, still: bool):
        """Bir ölçümü işle (testler bunu doğrudan çağırır)."""
        g = gyro[self.yaw_idx] * self.yaw_sign
        if not self.calibrated:
            self._tilt(acc, (0.0, 0.0, 0.0), dt)
            if still:
                self._cal.append(g)
                if len(self._cal) >= int(self.cfg.get("calib_s", 2.0) * self.rate_hz):
                    m = sum(self._cal) / len(self._cal)
                    spread = max(self._cal) - min(self._cal)
                    if spread < 3.0:                         # gerçekten durmuş (titreşim yok)
                        self.bias, self.calibrated = m, True
                        log.info("IMU kalibre edildi: jiro sıfırı %.3f °/sn", m)
                    self._cal = []
            else:
                self._cal = []                               # araç hareket etti → baştan
            return
        gz = g - self.bias
        if still and abs(gz) < 2.0:
            self.bias += 0.002 * gz                          # dururken sıfırı yavaşça takip et
            gz = 0.0 if abs(gz) < float(self.cfg.get("still_deadband_dps", 0.5)) else gz
        self.gz = gz
        y = self.yaw + gz * dt
        self.yaw = (y + 180.0) % 360.0 - 180.0
        self._tilt(acc, gyro, dt)

    def _tilt(self, acc, gyro, dt):
        """Eğim (roll/pitch): jiroskop kısa vadede, ivmeölçer uzun vadede (tamamlayıcı filtre).
        Yalnızca ivme kullanılırsa araç hızlanıp frenlerken eğim zıplar."""
        ax, ay, az = acc
        self.acc = (round(ax, 3), round(ay, 3), round(az, 3))
        self.gyro = (round(gyro[0], 2), round(gyro[1], 2), round(gyro[2], 2))
        r_acc = math.degrees(math.atan2(ay, az))
        p_acc = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
        if not self._tilt_init or self.yaw_idx != 2:
            self.roll, self.pitch, self._tilt_init = r_acc, p_acc, True
            return
        k = float(self.cfg.get("tilt_filter", 0.98))
        self.roll = k * (self.roll + gyro[0] * dt) + (1 - k) * r_acc
        self.pitch = k * (self.pitch + gyro[1] * dt) + (1 - k) * p_acc

    def run(self):
        if self.status.startswith("smbus"):
            log.warning("smbus2 kurulu değil; IMU devre dışı")
            return
        period = 1.0 / self.rate_hz
        while not self._halt.is_set():
            try:
                bus = self.bus_factory()
            except Exception as e:
                self.status, self.connected = f"I2C açılamadı: {e} (raspi-config → I2C açık mı?)", False
                self._halt.wait(3.0)
                continue
            found = None
            try:
                found = detect(bus, tuple(self.cfg.get("addresses", (0x68, 0x69))))
            except Exception as e:
                self.status = f"hata: {e}"
            if not found:
                self.status, self.connected = "IMU bulunamadı (0x68/0x69) — kabloları kontrol et", False
                try:
                    bus.close()
                except Exception:
                    pass
                self._halt.wait(3.0)
                continue
            drv, self.addr = found
            self.chip, self.connected = drv.name, True
            self.status = "kalibre ediliyor (aracı kıpırdatma)" if not self.calibrated else "çalışıyor"
            log.info("IMU bulundu: %s @0x%02X", drv.name, self.addr)
            last = time.monotonic()
            fails = 0
            while not self._halt.is_set():
                t0 = time.monotonic()
                try:
                    acc, gyro = drv.read()
                    fails = 0
                except OSError:
                    self.errors += 1
                    fails += 1
                    if fails > 20:                           # ~0,2 sn okunamadı → yeniden bağlan
                        log.warning("IMU okunamıyor, yeniden bağlanılıyor")
                        break
                    self._halt.wait(period)
                    continue
                now = time.monotonic()
                dt, last = min(now - last, 0.1), now
                self.step(acc, gyro, dt, bool(self.is_stationary()))
                self.last_ok = now
                if self.calibrated:
                    self.status = "çalışıyor"
                self._halt.wait(max(0.0, period - (time.monotonic() - t0)))
            self.connected = False
            try:
                bus.close()
            except Exception:
                pass
            self._halt.wait(1.0)

    def snapshot(self) -> dict:
        return {"enabled": True, "connected": self.connected, "ok": self.ok, "status": self.status,
                "chip": self.chip, "addr": f"0x{self.addr:02X}" if self.addr is not None else "",
                "calibrated": self.calibrated, "yaw": round(self.yaw, 1), "gz": round(self.gz, 2),
                "bias": round(self.bias, 3), "roll": round(self.roll, 1), "pitch": round(self.pitch, 1),
                "acc": list(self.acc), "gyro": list(self.gyro),
                "errors": self.errors}


class DemoImu(Imu):
    """--demo: yaw'ı enkoder odometrisinden üretir (arayüzü denemek için)."""

    def __init__(self, cfg, odom=None, yaw_fn=None):
        super().__init__(cfg, bus_factory=lambda: None)
        self.odom = odom
        self.yaw_fn = yaw_fn          # demo aracının gerçek yönü (varsa), yoksa enkoder odometrisi

    def run(self):
        self.connected, self.calibrated, self.chip, self.status = True, True, "DEMO", "DEMO (sahte)"
        prev = 0.0
        while not self._halt.is_set():
            t = time.monotonic()
            if self.yaw_fn or self.odom:
                y = self.yaw_fn() if self.yaw_fn else math.degrees(self.odom.yaw)
                y = (y + 180.0) % 360.0 - 180.0
                self.gz = (y - prev) / 0.02
                prev = y
                self.yaw = y
            self.roll = 6 * math.sin(t * 0.7)            # sahte rampa / sallanma
            self.pitch = 4 * math.sin(t * 0.45 + 1)
            self.acc = (round(-math.sin(math.radians(self.pitch)), 3), round(math.sin(math.radians(self.roll)), 3), 0.99)
            self.gyro = (round(4.2 * math.cos(t * 0.7), 2), round(1.8 * math.cos(t * 0.45 + 1), 2), round(self.gz, 2))
            self.last_ok = time.monotonic()
            time.sleep(0.02)
