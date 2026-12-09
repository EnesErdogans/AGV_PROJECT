"""USB alıcılı (dongle) oyun kolu okuyucu — evdev, otomatik yeniden bağlanma.

Desteklenen düzenler:
  xbox    : XInput modundaki kollar (xpad sürücüsü). Sağ çubuk RX/RY, tetikler Z/RZ.
  generic : DirectInput / "PC-PS3-Android" modundaki kollar. Sağ çubuk Z/RZ,
            tetikler GAS/BRAKE ya da dijital L2/R2.
Arayüzdeki "Ham eksenler" bölümü hangi eksenin ne olduğunu görmeni sağlar.
"""
from __future__ import annotations

import asyncio
import glob
import logging
import os
import time

from .control import GamepadInput

log = logging.getLogger("gamepad")

try:
    import evdev
    from evdev import ecodes as E
except Exception:  # Pi dışında / evdev yoksa
    evdev = None
    E = None

# mantıksal düğme adları
XBOX_BTNS = {
    "BTN_SOUTH": "A", "BTN_EAST": "B", "BTN_NORTH": "X", "BTN_WEST": "Y",
    "BTN_TL": "TL", "BTN_TR": "TR", "BTN_TL2": "TL2", "BTN_TR2": "TR2",
    "BTN_SELECT": "SELECT", "BTN_START": "START", "BTN_MODE": "MODE",
    "BTN_THUMBL": "LS", "BTN_THUMBR": "RS",
}
# Yaygın DirectInput kolları (DragonRise / ShanWan PC modu): 1..12 düğme → 288..299
GENERIC_BTNS = {
    "BTN_TRIGGER": "Y", "BTN_THUMB": "B", "BTN_THUMB2": "A", "BTN_TOP": "X",
    "BTN_TOP2": "TL", "BTN_PINKIE": "TR", "BTN_BASE": "TL2", "BTN_BASE2": "TR2",
    "BTN_BASE3": "SELECT", "BTN_BASE4": "START", "BTN_BASE5": "LS", "BTN_BASE6": "RS",
}


def _code_names(code_type, code) -> list[str]:
    n = E.bytype[code_type].get(code, str(code))
    return list(n) if isinstance(n, (list, tuple)) else [n]


class Gamepad:
    def __init__(self, cfg: dict, inp: GamepadInput, on_button=None, on_connect=None):
        self.on_connect = on_connect or (lambda: None)
        self.cfg = cfg
        self.inp = inp
        self.on_button = on_button or (lambda name: None)
        self.dev = None
        self.layout = "xbox"
        self._abs = {}  # code -> (min, max)
        self.status = "evdev yok" if evdev is None else "aranıyor"

    # ---- aygıt bulma -----------------------------------------------
    def _is_gamepad(self, d) -> bool:
        caps = d.capabilities()
        abs_codes = [c[0] if isinstance(c, tuple) else c for c in caps.get(E.EV_ABS, [])]
        keys = caps.get(E.EV_KEY, [])
        has_btn = any(E.BTN_JOYSTICK <= k < E.BTN_JOYSTICK + 0x40 for k in keys)
        return E.ABS_X in abs_codes and E.ABS_Y in abs_codes and has_btn

    def _find(self):
        want = self.cfg.get("device", "auto")
        if want and want != "auto":
            return evdev.InputDevice(want) if os.path.exists(want) else None
        flt = (self.cfg.get("name_filter") or "").lower()
        paths = sorted(glob.glob("/dev/input/by-id/*event-joystick")) + evdev.list_devices()
        seen = set()
        for p in paths:
            try:
                d = evdev.InputDevice(p)
            except OSError:
                continue
            if d.path in seen:
                d.close()
                continue
            seen.add(d.path)
            if self._is_gamepad(d) and (not flt or flt in d.name.lower()):
                return d
            d.close()
        return None

    def _setup(self, d):
        self._abs = {}
        for code, info in d.capabilities(absinfo=True).get(E.EV_ABS, []):
            self._abs[code] = (info.min, info.max)
        lay = self.cfg.get("layout", "auto")
        if lay == "auto":
            lay = "xbox" if E.ABS_RX in self._abs else "generic"
        self.layout = lay
        log.info("Kol bulundu: %s (%s) düzen=%s", d.name, d.path, lay)

    # ---- değer dönüşümü ----------------------------------------------
    def _norm(self, code, val) -> float:
        lo, hi = self._abs.get(code, (-32768, 32767))
        if hi == lo:
            return 0.0
        if code in (E.ABS_HAT0X, E.ABS_HAT0Y):
            return float(val)
        v = (val - lo) / (hi - lo)          # 0..1
        return v * 2.0 - 1.0                 # -1..1

    def _norm_trigger(self, code, val) -> float:
        lo, hi = self._abs.get(code, (0, 255))
        return 0.0 if hi == lo else max(0.0, min(1.0, (val - lo) / (hi - lo)))

    def _apply_abs(self, code, val):
        g = self.inp
        names = _code_names(E.EV_ABS, code)
        g.raw[names[0]] = round(self._norm(code, val), 3)
        inv = -1.0 if self.cfg.get("invert_throttle", True) else 1.0
        xbox = self.layout == "xbox"
        if code == E.ABS_X:
            g.lx = self._norm(code, val)
        elif code == E.ABS_Y:
            g.ly = inv * self._norm(code, val)
        elif code == (E.ABS_RX if xbox else E.ABS_Z):
            g.rx = self._norm(code, val)
        elif code == (E.ABS_RY if xbox else E.ABS_RZ):
            g.ry = inv * self._norm(code, val)
        elif xbox and code == E.ABS_Z or (not xbox and code == E.ABS_BRAKE):
            g.lt = self._norm_trigger(code, val)
        elif xbox and code == E.ABS_RZ or (not xbox and code == E.ABS_GAS):
            g.rt = self._norm_trigger(code, val)
        elif code == E.ABS_HAT0X:
            g.hat_x = int(val)
        elif code == E.ABS_HAT0Y:
            old = g.hat_y
            g.hat_y = int(val)
            if g.hat_y != old and g.hat_y != 0:
                self.on_button("DPAD_UP" if g.hat_y < 0 else "DPAD_DOWN")
        g.last_change = time.monotonic()

    def _apply_key(self, code, val):
        g = self.inp
        table = XBOX_BTNS if self.layout == "xbox" else GENERIC_BTNS
        logical = None
        for n in _code_names(E.EV_KEY, code):
            logical = table.get(n) or logical
        if logical is None:
            # bazı generic kollar Xbox kodlarını kullanır
            for n in _code_names(E.EV_KEY, code):
                logical = XBOX_BTNS.get(n) or logical
        name = logical or _code_names(E.EV_KEY, code)[0]
        pressed = val != 0
        was = g.buttons.get(name, False)
        g.buttons[name] = pressed
        # dijital tetik → analog gibi davran
        if name == "TL2" and "ABS_BRAKE" not in g.raw and self.layout == "generic":
            g.lt = 1.0 if pressed else 0.0
        if name == "TR2" and "ABS_GAS" not in g.raw and self.layout == "generic":
            g.rt = 1.0 if pressed else 0.0
        g.last_change = time.monotonic()
        if pressed and not was:
            self.on_button(name)

    def _reset(self, connected: bool):
        g = self.inp
        g.connected = connected
        g.lx = g.ly = g.rx = g.ry = g.lt = g.rt = 0.0
        g.hat_x = g.hat_y = 0
        g.buttons.clear()
        g.raw.clear()
        g.last_change = time.monotonic()

    # ---- ana döngü ---------------------------------------------------
    async def run(self):
        if evdev is None:
            log.warning("python3-evdev kurulu değil; kol devre dışı")
            return
        while True:
            try:
                d = self._find()
            except Exception as e:  # izin hatası vb.
                self.status = f"hata: {e}"
                d = None
            if d is None:
                if self.inp.connected:
                    log.warning("Kol bağlantısı koptu")
                self._reset(False)
                self.status = "bulunamadı"
                await asyncio.sleep(1.0)
                continue
            try:
                self.dev = d
                self._setup(d)
                self._reset(True)
                self.on_connect()              # çubuk ortaya dönmeden sürüş yok
                self.inp.name = d.name
                self.status = "bağlı"
                # başlangıç değerlerini oku (çubuk merkezde olmayabilir)
                for code, info in d.capabilities(absinfo=True).get(E.EV_ABS, []):
                    self._apply_abs(code, info.value)
                async for ev in d.async_read_loop():
                    if ev.type == E.EV_ABS:
                        self._apply_abs(ev.code, ev.value)
                    elif ev.type == E.EV_KEY:
                        self._apply_key(ev.code, ev.value)
            except asyncio.CancelledError:
                raise
            except Exception as e:
                log.warning("Kol okunamadı (%s) — yeniden aranacak", e)
            finally:
                try:
                    d.close()
                except Exception:
                    pass
                self.dev = None
                self._reset(False)
                self.status = "koptu"
            await asyncio.sleep(0.5)
