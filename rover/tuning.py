"""Sürüş ayarları penceresi: ivme rampaları, yön tutma PID'i, otonom sürüş PID'i ve hızları.

Arayüzden canlı değişir (anında etkili), "Kaydet" ile ~/.config/agv/surus_ayar.yaml'a yazılır
ve config.yaml'ı ezer (PC'den kod gönderince kaybolmaz).
"""
from __future__ import annotations

import os
import time

import yaml

TUNE_PATH = "~/.config/agv/surus_ayar.yaml"

# grup, anahtar, etiket, min, max, adım, açıklama
SPEC = [
    ("control", "accel_per_s", "Kalkış ivmesi", 0.1, 8.0, 0.1, "ileri/geri hızlanma (birim/sn). Küçük = yumuşak kalkış"),
    ("control", "decel_per_s", "Fren ivmesi", 0.2, 15.0, 0.1, "yavaşlama/durma. Büyük = çabuk durur (yük devrilmesin diye çok büyütme)"),
    ("control", "turn_accel_per_s", "Dönüşe giriş", 0.1, 8.0, 0.1, "dönüş hızının artışı. Küçük = dönüşe yumuşak girer"),
    ("control", "turn_decel_per_s", "Dönüşten çıkış", 0.2, 15.0, 0.1, "dönüşü bırakınca düzelme hızı"),
    ("control", "heading_kp", "Yön tutma Kp", 0.0, 0.2, 0.002, "elle düz sürerken 1° sapmaya düzeltme"),
    ("control", "heading_ki", "Yön tutma Ki", 0.0, 0.1, 0.001, "kalıcı küçük sapmayı sıfırlar"),
    ("control", "heading_kd", "Yön tutma Kd", 0.0, 0.05, 0.0005, "salınımı söndürür"),
    ("control", "heading_max_corr", "Yön tutma sınırı", 0.0, 0.6, 0.01, "en fazla düzeltme"),
    ("nav", "speed", "Otonom hız", 0.05, 1.0, 0.01, "düz yolda gaz (0..1)"),
    ("nav", "min_speed", "En düşük hız", 0.0, 0.5, 0.01, "yaklaşırken inilecek alt sınır (motor ölü bölgesinin biraz üstü)"),
    ("nav", "turn_max", "En fazla dönüş", 0.1, 1.0, 0.01, "otonom dönüş komutu sınırı"),
    ("nav", "kp", "Rota Kp", 0.0, 5.0, 0.05, "açı farkı (radyan) → dönüş. Büyük = rotaya sıkı, fazlası salınım"),
    ("nav", "ki", "Rota Ki", 0.0, 2.0, 0.01, "kalıcı sapma (genelde 0)"),
    ("nav", "kd", "Rota Kd", 0.0, 2.0, 0.01, "salınımı söndürür"),
    ("nav", "lookahead_m", "Bakış mesafesi", 0.2, 2.5, 0.05, "m. Büyük = yumuşak/geniş dönüş, küçük = köşeleri sıkı alır"),
    ("nav", "rotate_deg", "Yerinde dönüş açısı", 10.0, 120.0, 1.0, "açı farkı bundan büyükse önce yerinde döner"),
    ("nav", "corner_slow", "Virajda hız oranı", 0.2, 1.0, 0.05, "keskin virajda hız bu orana iner (yükle köşe dönüşü). 1 = yavaşlama yok"),
    ("nav", "slow_radius_m", "Yavaşlama mesafesi", 0.0, 3.0, 0.05, "hedefe bu kadar kala yavaşlar"),
    ("nav", "goal_tol_m", "Varış toleransı", 0.05, 1.0, 0.01, "m"),
    ("nav", "heading_tol_deg", "Varış yönü toleransı", 2.0, 30.0, 1.0, "° — noktaya yön verildiyse"),
    ("nav", "off_path_m", "Rotadan sapma", 0.3, 3.0, 0.05, "m — bundan fazla saparsa yeni yol hesaplar"),
    ("nav", "stuck_s", "Sıkışma süresi", 1.0, 20.0, 0.5, "sn — komuta rağmen ilerlemezse durur"),
    ("nav", "stop_dist_m", "Engel durma mesafesi", 0.2, 2.0, 0.05, "önde engel bu kadar yakınsa durur"),
    ("nav", "slow_dist_m", "Engel yavaşlama", 0.3, 3.0, 0.05, "önde engel varsa bu mesafeden yavaşlar"),
    ("nav", "robot_radius_m", "Araç yarıçapı", 0.1, 1.5, 0.01, "m. Planlamada duvardan uzak durma (yeni yolda etkili)"),
    ("nav", "wall_cost", "Duvardan uzak durma", 0.0, 20.0, 0.5, "büyük = koridorun ortasından gider, küçük = en kısa yoldan"),
    ("nav", "safety_margin_m", "Güvenlik payı", 0.0, 1.0, 0.01, "m. Bu kadar daha yakın geçmek pahalı"),
    ("nav", "shuttle_wait_s", "Mekik bekleme", 0.0, 120.0, 1.0, "sn. Her noktada yükleme/boşaltma beklemesi"),
]
KEYS = {(g, k): (lo, hi) for g, k, _, lo, hi, _, _ in SPEC}


def spec_json() -> list[dict]:
    return [{"group": g, "key": k, "label": lb, "min": lo, "max": hi, "step": st, "help": h}
            for g, k, lb, lo, hi, st, h in SPEC]


def clamp_value(group: str, key: str, value) -> float | None:
    if (group, key) not in KEYS:
        return None
    try:
        v = float(value)
    except (TypeError, ValueError):
        return None
    if v != v:
        return None
    lo, hi = KEYS[(group, key)]
    return min(max(v, lo), hi)


def load_tuning(path: str = TUNE_PATH) -> dict:
    try:
        with open(os.path.expanduser(path), encoding="utf-8") as f:
            data = yaml.safe_load(f) or {}
    except Exception:
        return {}
    out = {}
    for g in ("control", "nav"):
        for k, v in (data.get(g) or {}).items():
            cv = clamp_value(g, k, v)
            if cv is not None:
                out.setdefault(g, {})[k] = cv
    return out


def save_tuning(cfg: dict, path: str = TUNE_PATH) -> str:
    p = os.path.expanduser(path)
    os.makedirs(os.path.dirname(p), exist_ok=True)
    data = {g: {k: cfg.get(g, {}).get(k) for gg, k, *_ in SPEC if gg == g and cfg.get(g, {}).get(k) is not None}
            for g in ("control", "nav")}
    with open(p, "w", encoding="utf-8") as f:
        f.write("# AGV sürüş ayarları — web arayüzündeki 'Sürüş ayarları' penceresi yazar. config.yaml'ı ezer.\n")
        f.write(f"# {time.strftime('%Y-%m-%d %H:%M')}\n")
        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
    return p


def current(cfg: dict) -> dict:
    return {f"{g}.{k}": cfg.get(g, {}).get(k) for g, k, *_ in SPEC}
