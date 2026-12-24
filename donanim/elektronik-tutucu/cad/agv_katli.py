"""BÜYÜK AGV — iki katlı elektronik tutucu (LiDAR ve akü hariç).

ALT KAT  (şasiye M5 ile vidalanır): Xiaomi 22.5W Power Bank 10000 (PB100DPDZM, 147,8 × 73,9 × 15,3 mm)
          + 2 × BTS7960 + akü/motor kablo geçişleri + 6 kolon (kat arası 42 mm).
ÜST KAT  (kolonlara M3 × 12 ile): Raspberry Pi 4 (powerbank'ın tam üstünde) · Arduino Mega (Pi'den USB ile beslenir)
          · Waveshare 10 DOF IMU · Raspberry Pi AI Camera (ön kulak, flex kablo Pi CSI'ya).

Koordinatlar: +X = aracın ÖNÜ, +Y = sol, Z yukarı, iki katın merkezi aynı eksende.
Her kat ayrı basılır (200 × 160 mm: P1S/P1P tablasında hariç tutma köşesine rahat sığar), PETG, düz.
Vida delikleri: M2,5 (Pi) 2,2 mm · M3 (Mega, BTS, kolon) 2,6 mm · M2 (kamera) 1,7 mm  (kendinden kılavuzlu)
Check: cad model dfm "$ID" --process printing --technology fdm --material petg --build-volume 256,256,256
"""
import math

import build123d as bd
from cad import model

# ---------------------------------------------------------------- ayarlanabilir ölçüler
DX = model.param("kat_uzunluk", 200.0, min=190, max=230, unit="mm")
DY = model.param("kat_genislik", 160.0, min=150, max=200, unit="mm")
T = model.param("kat_kalinlik", 4.0, min=3, max=6, unit="mm")
GAP = model.param("kat_arasi", 42.0, min=36, max=60, unit="mm")        # alt kat üstü → üst kat altı
STANDOFF_H = model.param("ayak_yukseklik", 6.0, min=4, max=12, unit="mm")
BTS_HOLE = model.param("bts_delik_araligi", 43.0, min=38, max=46, unit="mm")
CAM_H = model.param("kamera_yukseklik", 40.0, min=25, max=70, unit="mm")  # lens merkezi, üst kat yüzeyinden

R = 8.0
PETG = "#3b4a5c"
PETG2 = "#4f6b84"
STANDOFF_OD = 6.5

# ---------------------------------------------------------------- bileşen ölçüleri (datasheet)
PB = dict(L=147.8, W=73.9, H=15.3)
PI = dict(L=85.0, W=56.0, holes=[(3.5, 3.5), (61.5, 3.5), (3.5, 52.5), (61.5, 52.5)], d=2.2)
MEGA = dict(L=101.6, W=53.3, holes=[(13.97, 2.54), (15.24, 50.8), (66.04, 7.62), (66.04, 35.56),
                                    (90.17, 50.8), (96.52, 2.54)], d=2.6)
BTS = dict(L=50.0, W=50.0, d=2.6)
IMU = dict(L=28.0, W=20.0)
CAM = dict(L=25.0, W=24.0, holes=[(2.0, 2.0), (23.0, 2.0), (2.0, 14.5), (23.0, 14.5)], lens=(12.5, 14.5), d=1.7)

# ---------------------------------------------------------------- yerleşim (merkezler, mm)
PB_C = (-5.0, 36.0)                 # alt kat: powerbank, çıkış ucu +X (öne), +Y yanından çıkarılır
BTS_L = (-52.0, -45.0)              # alt kat: vida klemensleri -Y kenarına (akü / motor yarıkları)
BTS_R = (8.0, -45.0)
PI_C = (-15.0, 42.0, 180)           # üst kat: powerbank'ın üstü; USB/Ethernet ARKAYA, USB-C önde +Y kenarda, GPIO içe
MEGA_C = (-10.0, -42.0, 0)          # üst kat: BTS'lerin üstü; USB-B ARKAYA (Pi USB'sinin yanında)
IMU_C = (58.0, -10.0)
CAM_Y = 0.0                          # kamera aracın ekseninde, ön kenar ortası
PILLARS = [(-90.0, 70.0), (90.0, 70.0), (-90.0, -70.0), (90.0, -70.0), (-90.0, 0.0), (90.0, -26.0)]
MOUNT_M5 = [(-45.0, -12.0), (15.0, -12.0), (75.0, -45.0), (-91.0, -38.0), (78.0, 50.0)]
G1 = (72.0, 40.0, 10.0, 30.0)       # güç: powerbank → Pi USB-C   (x, y, en X, boy Y)
G2 = (52.0, -46.0, 12.0, 40.0)      # sinyal: Mega ↔ BTS + enkoder
G3 = (-89.0, 35.0, 8.0, 40.0)       # dış: LiDAR USB, F710 alıcı kablosu (Pi USB arka)

UP_Z = None  # üst katın taban z'si (hesaplanır)


def upper_z():
    return T + GAP


# ---------------------------------------------------------------- yardımcılar
def deck_outline():
    return bd.RectangleRounded(DX, DY, R)


def board_points(holes, L, W, at):
    x0, y0, a = at
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    out = []
    for hx, hy in holes:
        px, py = hx - L / 2, hy - W / 2
        out.append((x0 + px * c - py * s, y0 + px * s + py * c))
    return out


def local(at, L, W, lx, ly):
    """Kart yerel noktası (köşe orijinli) → kat koordinatı."""
    return board_points([(lx, ly)], L, W, at)[0]


def standoffs(pts, d, z0):
    add, cut = [], []
    for x, y in pts:
        add.append(bd.Pos(x, y, z0 + STANDOFF_H / 2) * bd.Cylinder(STANDOFF_OD / 2, STANDOFF_H))
        add.append(bd.Pos(x, y, z0 + 1.0) * bd.Cylinder(STANDOFF_OD / 2 + 1.2, 2.0))
        cut.append(bd.Pos(x, y, z0 + STANDOFF_H / 2 + 0.6) * bd.Cylinder(d / 2, STANDOFF_H))
    return add, cut


def slot(x, y, lx, ly, z0=-1.0, h=None):
    """Kattan geçen yuvarlak uçlu yarık: lx = X boyu, ly = Y boyu."""
    h = T + 2 if h is None else h
    if lx >= ly:
        f = bd.SlotOverall(lx, ly)
    else:
        f = bd.Rot(0, 0, 90) * bd.SlotOverall(ly, lx)
    return bd.Pos(x, y, z0) * bd.extrude(f, amount=h)


def tie_pair(x, y, along_x=True, gap=8.0):
    """Kablo bağı (3,6 mm) için iki yarık + alt yüzde 1,6 mm oluk (bağın kilidi şasiye basmasın)."""
    if along_x:   # kablo X yönünde akar → yarıklar Y'de karşılıklı
        return [slot(x, y + gap / 2, 7, 3.4), slot(x, y - gap / 2, 7, 3.4), box(x - 3, x + 3, y - gap / 2, y + gap / 2, -1, 1.6)]
    return [slot(x + gap / 2, y, 3.4, 7), slot(x - gap / 2, y, 3.4, 7), box(x - gap / 2, x + gap / 2, y - 3, y + 3, -1, 1.6)]


def label(text, x, y, size=8.0, rot=0):
    t = bd.Text(text, font_size=size, font="DejaVu Sans", font_style=bd.FontStyle.BOLD,
                align=(bd.Align.CENTER, bd.Align.CENTER))
    return bd.Pos(x, y, T - 0.8) * bd.Rot(0, 0, rot) * bd.extrude(t, amount=2.0)


def box(x0, x1, y0, y1, z0, z1):
    return bd.Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * bd.Box(x1 - x0, y1 - y0, z1 - z0)


def bts_holes(at):
    q = BTS_HOLE / 2
    return board_points([(25 - q, 25 - q), (25 + q, 25 - q), (25 - q, 25 + q), (25 + q, 25 + q)], 50, 50, (*at, 0))


# ---------------------------------------------------------------- ALT KAT
def build_lower():
    d = bd.extrude(deck_outline(), amount=T)
    adds, cuts = [], []

    # kolonlar: Ø12, M3 kendinden kılavuzlu delik, kökte konik takviye
    for x, y in PILLARS:
        adds.append(bd.Pos(x, y, T + GAP / 2) * bd.Cylinder(6.0, GAP))
        adds.append(bd.Pos(x, y, T) * bd.Cone(8.5, 6.0, 6.0, align=(bd.Align.CENTER, bd.Align.CENTER, bd.Align.MIN)))
        cuts.append(bd.Pos(x, y, T + GAP - 7) * bd.Cylinder(1.3, 15))

    # powerbank yatağı: -Y'de 10 mm ray, +Y'de 3 mm dudak (yana kaydırıp çıkar), uçlarda dayanak (çıkış ucu açık)
    px, py = PB_C
    cl = 0.7
    x0, x1 = px - PB["L"] / 2 - cl, px + PB["L"] / 2 + cl
    y0, y1 = py - PB["W"] / 2 - cl, py + PB["W"] / 2 + cl
    adds.append(box(x0, x1, y0 - 3.0, y0, T, T + 10))                        # -Y ray
    adds.append(box(x0 + 10, x1 - 10, y1, y1 + 2.5, T, T + 3))               # +Y dudak
    adds.append(box(x0 - 2.5, x0, y0 - 2.5, y1 + 2.5, T, T + 10))            # arka dayanak (tam)
    for yy in (y0 - 2.5, y1 - 12):                                            # ön dayanak: iki kısa kulak, ortası port boşluğu
        adds.append(box(x1, x1 + 2.5, yy, yy + 14.5, T, T + 10))
    for sx in (px - 45, px + 45):                                             # cırt bant (20 mm) yarıkları, powerbank altından
        cuts.append(slot(sx, y0 + 6, 24, 4))
        cuts.append(slot(sx, y1 - 6, 24, 4))
        cuts.append(box(sx - 11, sx + 11, y0 + 6, y1 - 6, -1, 2.0))           # alt yüz oluğu: bant şasiye basmaz

    # BTS7960 ayakları + güç kablosu yarıkları (klemens tarafı -Y)
    for at in (BTS_L, BTS_R):
        a_, c_ = standoffs(bts_holes(at), BTS["d"], T)
        adds += a_; cuts += c_
        cuts.append(slot(at[0], -DY / 2 + 9, 36, 8))                          # akü + motor kabloları aşağı
    cuts.append(slot(60.0, -68.0, 30, 8))                                     # enkoder kabloları yukarı (motorlardan)

    # alt kat sinyal yolu (BTS başlıkları → G2 altı): bağ yarıkları
    for x in (-70.0, -20.0, 40.0):
        cuts += tie_pair(x, -12.0)
    cuts += tie_pair(60.0, -30.0, along_x=False)
    # güç kablosu yolu (powerbank çıkışı → G1 altı)

    # M5 şasi delikleri (havşa: baş gömülür)
    for x, y in MOUNT_M5:
        cuts.append(bd.Pos(x, y, T / 2) * bd.Cylinder(2.75, T + 2))

    for a in adds:
        d += a
    for c in cuts:
        d -= c
    for txt, x, y, s, r in (("POWERBANK", px - 15, py, 10, 0), ("SOL", BTS_L[0], BTS_L[1] + 4, 11, 0),
                             ("SAG", BTS_R[0], BTS_R[1] + 4, 11, 0), ("ENK", 60.0, -55.0, 10, 0)):
        d -= label(txt, x, y, s, r)
    d.label = "alt_kat"
    d.color = PETG
    return d


# ---------------------------------------------------------------- ÜST KAT
def comb_wall(x0, x1, y, h=6.0, t=1.8, seg=22.0, gap=10.0):
    """Taraklı kanal duvarı: 22 mm duvar / 10 mm boşluk — kablo her boşluktan kanala girip çıkabilir."""
    out, x = [], x0
    while x < x1 - 4:
        xe = min(x + seg, x1)
        out.append(box(x, xe, y - t / 2, y + t / 2, T, T + h))
        x = xe + gap
    return out


def build_upper():
    d = bd.extrude(deck_outline(), amount=T)
    adds, cuts = [], []

    # kolon delikleri (M3 × 12, baş havşası)
    for x, y in PILLARS:
        cuts.append(bd.Pos(x, y, T / 2) * bd.Cylinder(1.7, T + 2))

    # kart ayakları
    a_, c_ = standoffs(board_points(PI["holes"], PI["L"], PI["W"], PI_C), PI["d"], T); adds += a_; cuts += c_
    a_, c_ = standoffs(board_points(MEGA["holes"], MEGA["L"], MEGA["W"], MEGA_C), MEGA["d"], T); adds += a_; cuts += c_

    # K2: Pi GPIO ile Mega pin sırası arasındaki sinyal omurgası (taraklı duvarlar)
    adds += comb_wall(-55.0, 38.0, 9.0)
    adds += comb_wall(-55.0, 38.0, -10.0)
    for x in (-40.0, -8.0, 24.0):
        cuts += tie_pair(x, -0.5)

    # K1: arka kablo bölmesi (Pi USB ↔ Mega USB-B, LiDAR, F710) — G3 dış kablo geçişi + bağlar
    cuts.append(slot(G3[0], G3[1], G3[2], G3[3]))
    for y in (-45.0, 45.0):
        cuts += tie_pair(-75.0, y, along_x=False)

    # G1 güç (powerbank → Pi USB-C), G2 sinyal (Mega ↔ BTS + enkoder)
    cuts.append(slot(G1[0], G1[1], G1[2], G1[3]))
    cuts.append(slot(G2[0], G2[1], G2[2], G2[3]))
    cuts += tie_pair(48.0, 72.0)             # Pi USB-C kablosu ön-sol kenarda

    # IMU cebi (köpük bant), yön oku
    ix, iy = IMU_C
    w = 2.0
    frame = box(ix - IMU["L"] / 2 - w, ix + IMU["L"] / 2 + w, iy - IMU["W"] / 2 - w, iy + IMU["W"] / 2 + w, T, T + 3)
    frame -= box(ix - IMU["L"] / 2, ix + IMU["L"] / 2, iy - IMU["W"] / 2, iy + IMU["W"] / 2, T, T + 4)
    frame -= box(ix - IMU["L"] / 2 - w - 1, ix - IMU["L"] / 2 + 1, iy - 5, iy + 5, T, T + 4)   # kablo ağzı (K2'ye doğru)
    adds.append(frame)

    # kamera kulağı (ön kenar), lens +X'e bakar; arkasında iki üçgen destek
    hx = DX / 2
    tab_w, tab_t = 34.0, 3.0
    tab_h = CAM_H + 16
    adds.append(box(hx - tab_t, hx, CAM_Y - tab_w / 2, CAM_Y + tab_w / 2, T, T + tab_h))
    for gy in (CAM_Y - tab_w / 2 + 1.5, CAM_Y + tab_w / 2 - 1.5):
        g = bd.Polygon((hx - tab_t, T), (hx - tab_t - 14, T), (hx - tab_t, T + 22), align=None)
        g = bd.extrude(g, amount=3.0)
        g = bd.Pos(0, gy + 1.5, 0) * bd.Rot(90, 0, 0) * g
        adds.append(g)

    for a in adds:
        d += a
    for c in cuts:
        d -= c

    # kamera delikleri: kart kulağın ön yüzüne, lens merkezi CAM_H
    zc = T + CAM_H
    for (cx, cy) in CAM["holes"]:
        yy = CAM_Y + (cx - CAM["L"] / 2)
        zz = zc + (cy - CAM["lens"][1])
        d -= bd.Pos(hx - 1.5, yy, zz) * bd.Rot(0, 90, 0) * bd.Cylinder(CAM["d"] / 2, 6)
    lens = bd.Pos(hx - 1.5, CAM_Y, zc) * bd.Rot(0, 90, 0) * bd.Cylinder(7.0, 6)
    d -= lens
    d -= bd.Pos(hx - 1.5, CAM_Y, zc + 7.0) * bd.Rot(45, 0, 0) * bd.Box(6, 7.0, 7.0)   # damla ucu (desteksiz)
    d -= box(hx - 5, hx + 1, CAM_Y - 9, CAM_Y + 9, zc - 22, zc - 19.5)            # flex şerit yarığı (lensin altında)

    for txt, x, y, s, r in (("PI 4", PI_C[0], PI_C[1] + 5, 12, 0), ("MEGA", MEGA_C[0] - 10, MEGA_C[1], 11, 0),
                             ("G1", G1[0], G1[1] + 22, 9, 0), ("G2", G2[0] + 14, G2[1] - 12, 9, 90),
                             ("G3", -78.0, 30.0, 9, 90), ("K2", -24.0, -0.5, 9, 0),
                             ("IMU", 58.0, 8.0, 9, 0), ("ON >", 82.0, -42.0, 10, 0)):
        d -= label(txt, x, y, s, r)
    d.label = "ust_kat"
    d.color = PETG2
    return d


# ---------------------------------------------------------------- yer tutucu bileşenler (çakışma kontrolü için)
def components():
    out = []
    zu = upper_z() + T          # üst kat yüzeyi

    def col(s, name, c):
        s.label, s.color = name, c
        out.append(s)

    # powerbank
    px, py = PB_C
    col(box(px - PB["L"] / 2, px + PB["L"] / 2, py - PB["W"] / 2, py + PB["W"] / 2, T, T + PB["H"]), "powerbank", "#d8d8d8")
    # BTS7960: kart + soğutucu + klemens (-Y) + pin başlığı (+Y)
    for at, n in ((BTS_L, "bts7960_sol"), (BTS_R, "bts7960_sag")):
        x, y = at
        z = T + STANDOFF_H
        b = box(x - 25, x + 25, y - 25, y + 25, z, z + 1.6)
        b += box(x - 20, x + 20, y - 18, y + 18, z + 1.6, z + 24)
        b += box(x - 20, x + 20, y - 25, y - 16, z + 1.6, z + 11.5)
        b += box(x - 10, x + 10, y + 21, y + 25, z + 1.6, z + 10)
        col(b, n, "#c0392b")
    # Pi 4: kart + USB/Ethernet bloğu + USB-C
    z = zu + STANDOFF_H
    x, y, a = PI_C
    c1 = local(PI_C, PI["L"], PI["W"], 66, 2); c2 = local(PI_C, PI["L"], PI["W"], 88, 54)
    p = box(x - PI["L"] / 2, x + PI["L"] / 2, y - PI["W"] / 2, y + PI["W"] / 2, z, z + 1.4)
    p += box(min(c1[0], c2[0]), max(c1[0], c2[0]), min(c1[1], c2[1]), max(c1[1], c2[1]), z + 1.4, z + 17)
    u1 = local(PI_C, PI["L"], PI["W"], 7, -1.5); u2 = local(PI_C, PI["L"], PI["W"], 16, 6)
    p += box(min(u1[0], u2[0]), max(u1[0], u2[0]), min(u1[1], u2[1]), max(u1[1], u2[1]), z + 1.4, z + 4.6)
    col(p, "raspberry_pi_4", "#2e8b57")
    # Mega: kart + USB-B + DC jak
    x, y, a = MEGA_C
    m = box(x - MEGA["L"] / 2, x + MEGA["L"] / 2, y - MEGA["W"] / 2, y + MEGA["W"] / 2, z, z + 1.6)
    x0 = x - MEGA["L"] / 2; y0 = y - MEGA["W"] / 2
    m += box(x0 - 6.3, x0 + 10, y0 + 32, y0 + 44, z + 1.6, z + 12.5)
    m += box(x0 - 1.8, x0 + 12, y0 + 3.5, y0 + 12.5, z + 1.6, z + 12.5)
    col(m, "arduino_mega", "#1f6fd1")
    # IMU
    ix, iy = IMU_C
    col(box(ix - 13, ix + 13, iy - 9, iy + 9, zu + 1.0, zu + 2.6), "imu_10dof", "#8e44ad")
    # kamera kartı + lens
    hx = DX / 2
    zc = zu + CAM_H
    cam = box(hx, hx + 1.0, CAM_Y - CAM["L"] / 2, CAM_Y + CAM["L"] / 2, zc - CAM["lens"][1], zc - CAM["lens"][1] + CAM["W"])
    cam += bd.Pos(hx + 1.0 + 4, CAM_Y, zc) * bd.Rot(0, 90, 0) * bd.Cylinder(5.5, 8)
    col(cam, "ai_camera", "#16a085")
    return out


# ---------------------------------------------------------------- modeller
@model
def alt_kat():
    d = build_lower()
    bb = d.bounding_box()
    assert bb.size.X <= 250 and bb.size.Y <= 250, "tablaya sığmıyor"
    return d


@model
def ust_kat():
    d = build_upper()
    bb = d.bounding_box()
    assert bb.size.X <= 250 and bb.size.Y <= 250, "tablaya sığmıyor"
    return d


@model
def katli_montaj():
    lo = alt_kat().shape
    up = bd.Pos(0, 0, upper_z()) * ust_kat().shape
    up.label, up.color = "ust_kat", PETG2
    return bd.Compound(children=[lo, up] + components())


@model
def katli_tutucu():
    """Yalnız basılan parçalar: alt kat + üst kat (kartlar yok)."""
    lo = alt_kat().shape
    up = bd.Pos(0, 0, upper_z()) * ust_kat().shape
    up.label, up.color = "ust_kat", PETG2
    return bd.Compound(children=[lo, up])


if __name__ == "__main__":
    alt_kat()
    ust_kat()
    katli_montaj()
    katli_tutucu()
