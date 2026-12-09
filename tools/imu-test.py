#!/usr/bin/env python3
"""IMU hızlı testi (servis çalışırken de olur):  python3 ~/agv-pi/tools/imu-test.py
İlk 2 sn aracı kıpırdatma (kalibrasyon). Sonra aracı / kartı elle SOLA çevir:
'yön' artmalı. Azalıyorsa config.yaml → imu.invert_yaw: true.   Çıkış: Ctrl+C
"""
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from rover.imu import Imu  # noqa: E402

imu = Imu({"bus": 1, "rate_hz": 100, "calib_s": 2.0})
imu.start()
try:
    while True:
        s = imu.snapshot()
        print(f"\r{s['chip'] or '—':9} {s['addr']:5} {s['status'][:38]:38} yön {s['yaw']:7.1f}°  "
              f"dönüş {s['gz']:7.2f}°/sn  eğim {s['roll']:6.1f}/{s['pitch']:6.1f}°  sıfır {s['bias']:6.3f}",
              end="", flush=True)
        time.sleep(0.1)
except KeyboardInterrupt:
    print()
