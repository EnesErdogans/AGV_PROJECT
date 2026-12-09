"""Enkoder kalibrasyon sihirbazı (web arayüzünden adım adım).

Adım 1 — Tur sayma  (counts_per_rev, invert)
    Tekerler havada. "Başlat" → tekerleri İLERİ yönde N tam tur döndür (yavaş sür) → "Bitir", N'yi gir.
    Her teker için: sayım/tur = |Δsayım| / N. İleri giderken sayım AZALIYORSA o taraf ters.
Adım 2 — Bilinen mesafe  (her tekerin gerçek metre/sayım değeri)
    Araç yerde. Zemine şerit metreyle bir mesafe işaretle (ör. 5 m). "Başlat" → düz ileri sür → "Bitir",
    ölçtüğün mesafeyi gir. Yük altında teker biraz ezildiği için çaptan hesaplanandan daha doğrudur.
    Teker çapı sabit tutulur, her tekerin sayım/tur değeri buna göre düzeltilir.
Adım 3 — Yerinde dönüş  (track_width_m, iki teker arası)
    "Başlat" → aracı yerinde 1–2 tur döndür → "Bitir". Dönüş açısı IMU'dan ölçülür
    (IMU yoksa kaç tur döndüğünü gir). Açıklık = (sağ yol − sol yol) / dönüş açısı.

Sonuçlar ~/.config/agv/kalibrasyon.yaml dosyasına yazılır ve hemen uygulanır.
PC'den kod gönderince config.yaml'ın üzerine yazılır ama bu dosya Pi'de kalır.
"""
from __future__ import annotations

import math
import os
import time

import yaml

CALIB_PATH = "~/.config/agv/kalibrasyon.yaml"
KEYS = ("counts_per_rev", "counts_per_rev_left", "counts_per_rev_right", "wheel_diameter_m",
        "track_width_m", "invert_left", "invert_right")


def load_calibration(path: str = CALIB_PATH) -> dict:
    try:
        with open(os.path.expanduser(path), encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
        return {k: v for k, v in (data.get("encoder") or {}).items() if k in KEYS}
    except Exception:
        return {}


def save_calibration(values: dict, path: str = CALIB_PATH) -> str:
    p = os.path.expanduser(path)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    clean = {k: values[k] for k in KEYS if k in values}
    with open(p, "w", encoding="utf-8") as f:
        f.write("# AGV enkoder kalibrasyonu — web arayüzündeki sihirbaz yazar. config.yaml'daki değerleri ezer.\n")
        f.write(f"# {time.strftime('%Y-%m-%d %H:%M')}\n")
        yaml.safe_dump({"encoder": clean}, f, allow_unicode=True, sort_keys=False)
    return p


class EncoderCalib:
    def __init__(self, odom, imu=None):
        self.odom = odom
        self.imu = imu
        self.step = None            # "turns" | "distance" | "spin"
        self.t0 = 0.0
        self.raw0 = (0, 0)
        self.yaw_acc = 0.0          # dönüş açısı toplamı (derece, sarmalanmamış)
        self._last_yaw = None
        self.result = {}            # son adımın sonucu (arayüz gösterir)

    # ---- canlı ----------------------------------------------------------
    def tick(self):
        """Kontrol döngüsünden her adımda: IMU yönünü sarmadan topla (yerinde dönüş için)."""
        if self.step != "spin" or self.imu is None or not self.imu.ok:
            return
        y = self.imu.yaw
        if self._last_yaw is not None:
            self.yaw_acc += (y - self._last_yaw + 180.0) % 360.0 - 180.0
        self._last_yaw = y

    def _delta(self):
        return self.odom.raw[0] - self.raw0[0], self.odom.raw[1] - self.raw0[1]

    def start(self, step: str) -> dict:
        if step not in ("turns", "distance", "spin"):
            return {"ok": False, "error": "bilinmeyen adım"}
        if not self.odom.msgs:
            return {"ok": False, "error": "Enkoder verisi yok — önce Mega'yı güncelle ve kabloları kontrol et"}
        self.step, self.t0 = step, time.monotonic()
        self.raw0 = tuple(self.odom.raw)
        self.yaw_acc, self._last_yaw = 0.0, (self.imu.yaw if (self.imu and self.imu.ok) else None)
        self.result = {}
        return {"ok": True, "step": step}

    def cancel(self):
        self.step = None
        return {"ok": True}

    # ---- hesap ----------------------------------------------------------
    def stop(self, params: dict, current: dict) -> dict:
        """params: adıma göre turns / distance_m / spin_turns ; current: şu anki encoder ayarları."""
        step, (dl, dr) = self.step, self._delta()
        self.step = None
        if step is None:
            return {"ok": False, "error": "başlatılmış adım yok"}
        out = {"ok": True, "step": step, "delta": [dl, dr], "sure_s": round(time.monotonic() - self.t0, 1)}
        try:
            if step == "turns":
                n = float(params.get("turns") or 0)
                if n <= 0:
                    raise ValueError("Tur sayısını gir")
                if abs(dl) < 20 or abs(dr) < 20:
                    raise ValueError(f"Sayım çok az (sol {dl}, sağ {dr}) — o tarafın enkoderi sayım vermiyor olabilir")
                cl, cr = abs(dl) / n, abs(dr) / n
                out["values"] = {"counts_per_rev_left": round(cl, 1), "counts_per_rev_right": round(cr, 1),
                                 "counts_per_rev": round((cl + cr) / 2, 1),
                                 "invert_left": dl < 0, "invert_right": dr < 0}
                if abs(cl - cr) / max(cl, cr) > 0.1:
                    out["note"] = (f"İki teker arasında %{abs(cl - cr) / max(cl, cr) * 100:.0f} fark var: "
                                   "tur sayısı iki tekerde aynı mıydı? Farklı motor/redüktör olabilir.")
            elif step == "distance":
                dist = float(params.get("distance_m") or 0)
                diam = float(params.get("wheel_diameter_m") or current.get("wheel_diameter_m") or 0)
                if dist <= 0:
                    raise ValueError("Ölçtüğün mesafeyi (m) gir")
                if diam <= 0:
                    raise ValueError("Teker çapını (m) gir")
                if abs(dl) < 50 or abs(dr) < 50:
                    raise ValueError(f"Sayım çok az (sol {dl}, sağ {dr})")
                mpl, mpr = dist / abs(dl), dist / abs(dr)          # metre / sayım (yük altında gerçek)
                out["values"] = {"wheel_diameter_m": round(diam, 4),
                                 "counts_per_rev_left": round(math.pi * diam / mpl, 1),
                                 "counts_per_rev_right": round(math.pi * diam / mpr, 1),
                                 "counts_per_rev": round(math.pi * diam / ((mpl + mpr) / 2), 1),
                                 "invert_left": dl < 0, "invert_right": dr < 0}
                diff = (abs(dl) - abs(dr)) / ((abs(dl) + abs(dr)) / 2) * 100
                out["note"] = (f"Sol {abs(dl)} / sağ {abs(dr)} sayım: %{diff:+.1f} fark. "
                               "Araç düz gittiyse bu fark teker yarıçapı / patinaj farkıdır ve artık düzeltilir.")
            else:  # spin
                mpc = _mpc(current)
                if mpc[0] <= 0 or mpc[1] <= 0:
                    raise ValueError("Önce 1. ya da 2. adımı yap (metre/sayım bilinmiyor)")
                if self.imu is not None and self.imu.ok and abs(self.yaw_acc) > 90:
                    theta = math.radians(self.yaw_acc)
                    out["imu_deg"] = round(self.yaw_acc, 1)
                else:
                    turns = float(params.get("spin_turns") or 0)
                    if turns == 0:
                        raise ValueError("IMU açısı yok: kaç tur döndüğünü gir (sola +, sağa −)")
                    theta = 2 * math.pi * turns
                sl, sr = _signed(dl, current.get("invert_left")) * mpc[0], _signed(dr, current.get("invert_right")) * mpc[1]
                track = (sr - sl) / theta
                if not (0.1 < track < 3.0):
                    raise ValueError(f"Hesaplanan açıklık {track:.3f} m mantıksız — dönüş yönü / tur sayısı / ters ayarını kontrol et")
                out["values"] = {"track_width_m": round(track, 4)}
        except ValueError as e:
            out = {"ok": False, "step": step, "error": str(e), "delta": [dl, dr]}
        self.result = out
        return out

    def snapshot(self) -> dict:
        d = self._delta() if self.step else (0, 0)
        return {"step": self.step, "delta": list(d), "yaw_acc": round(self.yaw_acc, 1),
                "elapsed": round(time.monotonic() - self.t0, 1) if self.step else 0, "result": self.result}


def _signed(v, inv):
    return -v if inv else v


def _mpc(cfg: dict):
    d = float(cfg.get("wheel_diameter_m", 0) or 0)
    cpr = float(cfg.get("counts_per_rev", 0) or 0)
    cl = float(cfg.get("counts_per_rev_left", 0) or 0) or cpr
    cr = float(cfg.get("counts_per_rev_right", 0) or 0) or cpr
    return (math.pi * d / cl if cl > 0 and d > 0 else 0.0, math.pi * d / cr if cr > 0 and d > 0 else 0.0)
