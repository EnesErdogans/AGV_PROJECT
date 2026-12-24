"""İki katlı tutucu + gerçeğe yakın bileşen modelleri (yalnız görsel / render için).

Bileşenler datasheet ölçülerine göre basitleştirilmiş: Raspberry Pi 4 B, Arduino Mega 2560, BTS7960 modülü,
Xiaomi 22.5W Power Bank 10000, Waveshare 10 DOF IMU, Raspberry Pi AI Camera. Marka logosu yok.
"""
import math

import build123d as bd
from cad import model

import agv_katli as k

SILVER = "#c9ccd1"
GOLD = "#d9b24a"
BLACK = "#16181b"
WHITE = "#eeeeea"


def bx(x0, x1, y0, y1, z0, z1):
    return bd.Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * bd.Box(x1 - x0, y1 - y0, z1 - z0)


def part(shape, name, color):
    shape.label, shape.color = name, color
    return shape


def pcb(L, W, t, color, holes, d, name="pcb", r=3.0):
    p = bd.extrude(bd.Pos(L / 2, W / 2) * bd.RectangleRounded(L, W, r), amount=t)
    for hx, hy in holes:
        p -= bd.Pos(hx, hy, t / 2) * bd.Cylinder(d / 2 + 0.3, t + 1)
    return part(p, name, color)


def pins(x0, y0, nx, ny, z0, h, pitch=2.54):
    out = None
    for i in range(nx):
        for j in range(ny):
            p = bd.Pos(x0 + i * pitch, y0 + j * pitch, z0 + h / 2) * bd.Box(0.64, 0.64, h)
            out = p if out is None else out + p
    return out


def place(children, name, at, L, W, z):
    """Kart yerel çerçevesi (köşe orijinli, z=0 kart altı) → kat koordinatı."""
    x, y, a = at
    tf = bd.Pos(x, y, z) * bd.Rot(0, 0, a) * bd.Pos(-L / 2, -W / 2, 0)
    moved = []
    for c in children:
        m = tf * c
        m.label, m.color = c.label, c.color
        moved.append(m)
    return bd.Compound(children=moved, label=name)


# ---------------------------------------------------------------- Raspberry Pi 4 B
def pi4():
    t = 1.4
    c = [pcb(85, 56, t, "#1f7a3f", k.PI["holes"], k.PI["d"])]
    top = t
    c.append(part(bx(66, 87.5, 37.7, 53.7, top, top + 13.5), "ethernet", SILVER))
    for nm, y0 in (("usb3", 20.3), ("usb2", 2.3)):
        h = bx(70, 87.5, y0, y0 + 13.4, top, top + 16)
        for z0 in (top + 1.5, top + 9.0):                       # iki port ağzı
            h -= bx(74, 88, y0 + 1.0, y0 + 12.4, z0, z0 + 5.6)
        c.append(part(h, nm, SILVER))
        tongue = bx(74.5, 87.0, y0 + 2.2, y0 + 11.2, top + 3.6, top + 5.4) + bx(74.5, 87.0, y0 + 2.2, y0 + 11.2, top + 11.1, top + 12.9)
        c.append(part(tongue, nm + "_dil", "#1f4fb8" if nm == "usb3" else BLACK))
    c.append(part(bx(6.6, 15.8, -1.3, 6.2, top, top + 3.3), "usb_c", SILVER))
    c.append(part(bx(22.5, 29.5, -1.0, 6.5, top, top + 3.0) + bx(36.0, 43.0, -1.0, 6.5, top, top + 3.0), "micro_hdmi", SILVER))
    c.append(part(bx(50, 57, -2.0, 11.0, top, top + 6.0), "ses_jak", BLACK))
    c.append(part(bx(43.6, 46.4, 1.5, 23.5, top, top + 5.0) + bx(1.5, 4.3, 16.0, 38.0, top, top + 5.0), "csi_dsi", BLACK))
    c.append(part(bx(22, 37, 24.5, 39.5, top, top + 2.4), "soc", SILVER))
    c.append(part(bx(41, 55, 27, 37, top, top + 1.2), "ram", BLACK))
    c.append(part(bx(6, 18, 35, 47, top, top + 1.3), "wifi", SILVER))
    c.append(part(bx(7.1, 58.1, 49.9, 55.0, top, top + 2.5), "gpio_baz", BLACK))
    c.append(part(pins(8.37, 51.17, 20, 2, top + 2.5, 6.0), "gpio_pin", GOLD))
    return c


# ---------------------------------------------------------------- Arduino Mega 2560
def mega():
    t = 1.6
    L, W = k.MEGA["L"], k.MEGA["W"]
    c = [pcb(L, W, t, "#0f6aa8", k.MEGA["holes"], k.MEGA["d"], r=1.0)]
    top = t
    c.append(part(bx(-6.3, 9.7, 32.0, 44.0, top, top + 11.0), "usb_b", SILVER))
    c.append(part(bx(-1.8, 11.9, 3.3, 12.3, top, top + 11.0), "dc_jak", BLACK))
    hdr = (bx(17.3, 42.7, 48.3, 50.8, top, top + 8.5) + bx(44.4, 64.7, 48.3, 50.8, top, top + 8.5)
           + bx(66.0, 86.3, 48.3, 50.8, top, top + 8.5)
           + bx(27.9, 48.2, 1.3, 3.8, top, top + 8.5) + bx(50.8, 91.4, 1.3, 3.8, top, top + 8.5)
           + bx(90.2, 95.3, 7.0, 52.0, top, top + 8.5))
    c.append(part(hdr, "basliklar", BLACK))
    chip = bd.Pos(66.0, 25.0, top + 0.7) * bd.Rot(0, 0, 45) * bd.Box(14, 14, 1.4)
    c.append(part(chip + bx(20, 25, 36, 41, top, top + 1.0), "cipler", BLACK))
    c.append(part(bx(33, 44, 6, 10, top, top + 3.5) + bx(8, 14, 20, 26, top, top + 2.5), "kristal_buton", SILVER))
    return c


# ---------------------------------------------------------------- BTS7960 modülü (klemens -Y)
def bts():
    t = 1.6
    q = k.BTS_HOLE / 2
    holes = [(25 - q, 25 - q), (25 + q, 25 - q), (25 - q, 25 + q), (25 + q, 25 + q)]
    c = [pcb(50, 50, t, "#b3262b", holes, k.BTS["d"], r=1.5)]
    top = t
    base = bx(7, 43, 11, 43, top + 2.0, top + 5.0)
    fins = None
    for i in range(9):
        x = 8.0 + i * 4.25
        f = bx(x, x + 1.6, 11, 43, top + 5.0, top + 22.0)
        fins = f if fins is None else fins + f
    c.append(part(base + fins, "sogutucu", "#2a2d31"))
    c.append(part(bx(10, 40, 13, 41, top, top + 2.0), "mosfetler", BLACK))
    term = bx(4, 23, 0.5, 8.5, top, top + 10) + bx(27, 46, 0.5, 8.5, top, top + 10)
    c.append(part(term, "klemens", "#2a6fd6"))
    screws = None
    for x in (8.75, 18.25, 31.75, 41.25):
        s = bd.Pos(x, 4.5, top + 10.4) * bd.Cylinder(1.8, 0.8)
        screws = s if screws is None else screws + s
    c.append(part(screws, "klemens_vida", SILVER))
    c.append(part(bx(14.8, 35.2, 45.5, 48.0, top, top + 2.5), "baslik_baz", BLACK))
    c.append(part(pins(16.1, 46.75, 8, 1, top + 2.5, 6.0), "baslik_pin", GOLD))
    return c


# ---------------------------------------------------------------- Xiaomi 22.5W Power Bank 10000 (portlar +X ucunda)
def powerbank():
    L, W, H = k.PB["L"], k.PB["W"], k.PB["H"]
    b = bd.Box(L, W, H)
    b = bd.fillet(b.edges().filter_by(bd.Axis.Z), 6.0)
    b = bd.fillet(b.edges().group_by(bd.Axis.Z)[-1], 2.5)
    b = bd.Pos(L / 2, W / 2, H / 2) * b
    ports = bx(L - 6, L + 1, 12, 25, 4.6, 10.6) + bx(L - 6, L + 1, 48.9, 61.9, 4.6, 10.6) + bx(L - 6, L + 1, 32.5, 41.5, 5.9, 9.3)
    b -= ports
    c = [part(b, "govde", "#2b2d30")]
    c.append(part(bx(L - 5, L - 0.6, 13, 24, 5.6, 9.6) + bx(L - 5, L - 0.6, 49.9, 60.9, 5.6, 9.6)
                  + bx(L - 5, L - 0.6, 33.5, 40.5, 6.6, 8.6), "port_ici", SILVER))
    leds = None
    for i in range(4):
        l = bd.Pos(L - 22 - i * 4.0, W / 2, H + 0.15) * bd.Cylinder(0.8, 0.3)
        leds = l if leds is None else leds + l
    c.append(part(leds, "led", "#e9f6ff"))
    return c


# ---------------------------------------------------------------- IMU ve kamera
def imu():
    c = [pcb(26, 18, 1.6, "#2350a8", [], 0, r=1.0)]
    c.append(part(bx(9, 13, 7, 11, 1.6, 2.6) + bx(15, 18, 5, 8, 1.6, 2.4) + bx(4, 7, 9, 12, 1.6, 2.4), "sensorler", BLACK))
    c.append(part(bx(0.5, 3.0, 1.5, 16.5, 1.6, 4.1), "baslik", BLACK))
    c.append(part(pins(1.75, 2.75, 1, 6, 4.1, 1.0), "pin", GOLD))
    return c


def camera():
    """Yerel çerçeve: kart arka yüzü x=0, lens +X; y kart genişliği, z yükseklik (lens merkezi z=0)."""
    ly = k.CAM["lens"][1]
    c = [part(bx(0, 1.0, -12.5, 12.5, -ly, -ly + 24), "kamera_pcb", "#1f7a3f")]
    c.append(part(bx(1.0, 7.0, -8, 8, -8, 8), "sensor_govde", BLACK))
    lens = bd.Pos(7.0 + 3.5, 0, 0) * bd.Rot(0, 90, 0) * bd.Cylinder(6.0, 7.0)
    lens += bd.Pos(14.0 + 1.0, 0, 0) * bd.Rot(0, 90, 0) * bd.Cylinder(4.5, 2.0)
    c.append(part(lens, "lens", "#1c1e22"))
    c.append(part(bd.Pos(16.05, 0, 0) * bd.Rot(0, 90, 0) * bd.Cylinder(3.2, 0.1), "cam", "#3a4f7a"))
    c.append(part(bx(1.0, 3.0, -8, 8, -ly + 1, -ly + 5), "flex_soket", WHITE))
    return c


def components():
    T, GAP, SH = k.T, k.GAP, k.STANDOFF_H
    zu = T + GAP + T
    out = []
    pbc = powerbank()
    out.append(place(pbc, "powerbank", (k.PB_C[0], k.PB_C[1], 0), k.PB["L"], k.PB["W"], T))
    for at, n in ((k.BTS_L, "bts7960_sol"), (k.BTS_R, "bts7960_sag")):
        out.append(place(bts(), n, (at[0], at[1], 0), 50, 50, T + SH))
    out.append(place(pi4(), "raspberry_pi_4", k.PI_C, 85, 56, zu + SH))
    out.append(place(mega(), "arduino_mega", k.MEGA_C, k.MEGA["L"], k.MEGA["W"], zu + SH))
    out.append(place(imu(), "imu_10dof", (k.IMU_C[0], k.IMU_C[1], 0), 26, 18, zu + 1.0))
    cam = []
    tf = bd.Pos(k.DX / 2, k.CAM_Y, zu + k.CAM_H)
    for c_ in camera():
        m = tf * c_
        m.label, m.color = c_.label, c_.color
        cam.append(m)
    out.append(bd.Compound(children=cam, label="ai_camera"))
    return out


@model
def gercekci_montaj():
    lo = k.alt_kat().shape
    up = bd.Pos(0, 0, k.upper_z()) * k.ust_kat().shape
    up.label, up.color = "ust_kat", k.PETG2
    return bd.Compound(children=[lo, up] + components())


if __name__ == "__main__":
    gercekci_montaj()
