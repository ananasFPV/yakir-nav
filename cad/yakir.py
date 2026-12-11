"""
ЯКІР — автомобільний модуль навігації при GPS-спуфінгу.
Параметрична модель (CadQuery). Усі розміри в мм.
Запуск: python yakir.py <out_dir>
Генерує STEP/STL для кожної деталі, зібрану і розібрану збірки.
"""
import sys, os, math
import cadquery as cq

OUT = sys.argv[1] if len(sys.argv) > 1 else "out"
os.makedirs(OUT, exist_ok=True)
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"

# ---------------- параметри корпусу «шайби» ----------------
L, W = 76.0, 54.0          # габарит у плані
R_CORNER = 11.0            # радіус кутів у плані
H_BASE, H_TOP = 11.0, 13.0 # висота нижньої і верхньої половин
WALL, FLOOR, ROOF = 2.0, 4.0, 1.6
LIP_H, LIP_T, CLR = 2.0, 1.0, 0.15   # замок між половинами
SCREW_X, SCREW_Y = 30.0, 19.0        # положення гвинтів M2.5
INSERT_D, INSERT_L = 3.6, 4.0        # латунна вставка M2.5
CABLE_D = 5.0                        # вихід кабелю
DOVE_W, DOVE_H, DOVE_ANG = 28.0, 2.4, 60.0  # «ластівчин хвіст» кріплення

PCB_L, PCB_W, PCB_T = 66.0, 44.0, 1.6
PCB_Z = FLOOR + 3.0                  # висота стійок під плату
LED_X, LED_Y = 22.0, (2.0, 8.0, 14.0)   # світлодіоди стану
BTN = (30.0, -9.0)                       # кнопка
BUZ = (-20.0, -17.0)                     # зумер

def rrect(l, w, r, h):
    return cq.Workplane("XY").sketch().rect(l, w).vertices().fillet(r).finalize().extrude(h)

def dovetail_profile(w_top, h, ang, length, clearance=0.0):
    """Трапецієвидний профіль, витягнутий уздовж Y."""
    off = h / math.tan(math.radians(ang))
    wt = w_top + 2 * clearance
    wb = wt - 2 * off
    pts = [(-wb / 2, 0), (wb / 2, 0), (wt / 2, h + clearance), (-wt / 2, h + clearance)]
    return (cq.Workplane("XZ").polyline(pts).close().extrude(length / 2, both=True))

# ---------------- 1. Нижня половина корпусу ----------------
def make_base():
    outer = rrect(L, W, R_CORNER, H_BASE)
    outer = outer.edges("<Z").fillet(2.0)
    inner = rrect(L - 2 * WALL, W - 2 * WALL, R_CORNER - WALL, H_BASE).translate((0, 0, FLOOR))
    b = outer.cut(inner)
    # бортик-замок по внутрішній половині стінки (входить у паз кришки)
    lip = (rrect(L - 2 * WALL + 2 * LIP_T - 2 * CLR, W - 2 * WALL + 2 * LIP_T - 2 * CLR, R_CORNER - WALL + LIP_T, LIP_H)
           .cut(rrect(L - 2 * WALL, W - 2 * WALL, R_CORNER - WALL, LIP_H)).translate((0, 0, H_BASE)))
    b = b.union(lip)
    # стійки під гвинти
    for sx in (-1, 1):
        for sy in (-1, 1):
            b = b.union(cq.Workplane("XY").center(sx * SCREW_X, sy * SCREW_Y).circle(3.4).extrude(H_BASE))
    # стійки під плату
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = (sx * (PCB_L / 2 - 3.5), sy * (PCB_W / 2 - 3.5))
            st = cq.Workplane("XY").center(*p).circle(2.6).extrude(PCB_Z).faces(">Z").workplane().hole(1.8, 2.8)
            b = b.union(st)
    # наскрізні отвори під гвинти + зенковка знизу
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = (sx * SCREW_X, sy * SCREW_Y)
            b = b.cut(cq.Workplane("XY").center(*p).circle(1.4).extrude(H_BASE + 1).translate((0, 0, -0.5)))
            b = b.cut(cq.Workplane("XY").center(*p).circle(2.6).extrude(2.2).translate((0, 0, -0.01)))
    # паз «ластівчин хвіст» у дні: вузький на поверхні, широкий у глибині; відкритий ззаду (Y-)
    slot = dovetail_profile(DOVE_W, DOVE_H, DOVE_ANG, W + 2, clearance=0.2).translate((0, -3.0, -0.01))
    b = b.cut(slot)
    # кабельний вихід (нижня половина отвору) у стінці X+
    b = b.cut(cq.Workplane("YZ").circle(CABLE_D / 2 + 0.2).extrude(10).translate((L / 2 - 6, 0, H_BASE)))
    # фіксатор: отвір під штифт d2 крізь дно і рейку
    b = b.cut(cq.Workplane("XY").center(0, 16).circle(1.05).extrude(FLOOR + 1).translate((0, 0, -0.5)))
    return b

# ---------------- 2. Верхня кришка ----------------
def make_cover():
    outer = rrect(L, W, R_CORNER, H_TOP)
    outer = outer.edges(">Z").fillet(5.0)
    inner = rrect(L - 2 * WALL, W - 2 * WALL, R_CORNER - WALL, H_TOP - ROOF)
    c = outer.cut(inner)
    # паз під бортик основи
    c = c.cut(rrect(L - 2 * WALL + 2 * LIP_T, W - 2 * WALL + 2 * LIP_T, R_CORNER - WALL + LIP_T, LIP_H + 0.2).translate((0, 0, -0.01)))
    # бобишки під латунні вставки
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = (sx * SCREW_X, sy * SCREW_Y)
            boss = cq.Workplane("XY").center(*p).circle(3.4).extrude(H_TOP - ROOF)
            boss = boss.cut(cq.Workplane("XY").center(*p).circle(INSERT_D / 2).extrude(INSERT_L + 2))
            c = c.union(boss.intersect(rrect(L - 0.2, W - 0.2, R_CORNER, H_TOP)))
    # кишеня з ребрами під GNSS-модуль 25x25 (ближче до лобового скла, X-)
    gx, gy = -14.0, 0.0
    pocket = rrect(29.5, 29.5, 1.5, 4.0).cut(rrect(25.6, 25.6, 0.8, 4.0)).translate((gx, gy, H_TOP - ROOF - 4.0))
    c = c.union(pocket)
    # потоншення даху над антеною (радіопрозоре вікно 1.0 мм)
    c = c.cut(rrect(26, 26, 2, ROOF - 1.0).translate((gx, gy, H_TOP - ROOF - 0.001)))
    # вікна світловодів (3 LED) і кнопка — з боку X+
    for yy in LED_Y:
        c = c.cut(cq.Workplane("XY").center(LED_X, yy).circle(1.6).extrude(H_TOP + 2))
    c = c.cut(cq.Workplane("XY").center(*BTN).circle(4.2).extrude(H_TOP + 2))  # кнопка
    # вентиляційні отвори в боковій стінці (Y+)
    for k in (-3, 0, 3):
        c = c.cut(cq.Workplane("XZ").center(2 + k, 4.5).circle(0.6).extrude(-10).translate((0, W / 2 - 4, 0)))
    # отвори зумера
    for a in range(6):
        ang = math.radians(a * 60)
        c = c.cut(cq.Workplane("XY").center(BUZ[0] + 2.4 * math.cos(ang), BUZ[1] + 2.4 * math.sin(ang)).circle(0.7).extrude(H_TOP + 2))
    c = c.cut(cq.Workplane("XY").center(*BUZ).circle(0.7).extrude(H_TOP + 2))
    # кабельний вихід (друга половина)
    c = c.cut(cq.Workplane("YZ").circle(CABLE_D / 2 + 0.2).extrude(10).translate((L / 2 - 6, 0, 0)))
    # рельєфний логотип
    logo = (cq.Workplane("XY").workplane(offset=H_TOP - 0.4)
            .center(-14, 0).text("ЯКІР", 7.5, 0.8, fontPath=FONT, halign="center", valign="center"))
    c = c.cut(logo)
    return c

# ---------------- 3. Основна плата (спрощено) ----------------
def make_pcb():
    board = rrect(PCB_L, PCB_W, 3.0, PCB_T)
    for sx in (-1, 1):
        for sy in (-1, 1):
            board = board.cut(cq.Workplane("XY").center(sx * (PCB_L / 2 - 3.5), sy * (PCB_W / 2 - 3.5)).circle(1.1).extrude(PCB_T))
    # вирізи під стійки гвинтів корпусу
    for sx in (-1, 1):
        for sy in (-1, 1):
            board = board.cut(cq.Workplane("XY").center(sx * SCREW_X, sy * SCREW_Y).circle(3.8).extrude(PCB_T))
    return board

def make_components():
    """Повертає список (назва, тіло, колір) компонентів на платі, z=0 = верх плати."""
    T = PCB_T
    comps = []
    def box(name, x, y, l, w, h, color, z=T):
        comps.append((name, cq.Workplane("XY").box(l, w, h, centered=(True, True, False)).translate((x, y, z)), color))
    box("esp32s3_module", 9, -6, 18.0, 25.5, 3.1, "metal")          # ESP32-S3-WROOM-1, антена до краю Y-
    box("esp32s3_pcb", 9, -16.5, 18.0, 4.5, 0.8, "pcbdark")            # зона антени модуля
    box("imu_icm42688", -3, 2, 3.0, 2.5, 0.9, "chip")                  # IMU ближче до центру
    box("can_sn65hvd230", 12, 14, 5.0, 6.2, 1.7, "chip")
    box("ldo_3v3", -8, -12, 3.0, 3.0, 1.1, "chip")
    box("jst_gh_4p", 29.5, 6, 5.0, 8.0, 4.2, "white")
    for yy in LED_Y:
        box("led_ws2812", LED_X, yy, 5.0, 5.0, 1.6, "white")
    box("tact_switch", BTN[0], BTN[1], 6.0, 6.0, 3.5, "chip")
    comps.append(("tact_cap", cq.Workplane("XY").circle(1.75).extrude(1.5).translate((BTN[0], BTN[1], T + 3.5)), "chip"))
    comps.append(("buzzer", cq.Workplane("XY").circle(4.5).extrude(5.0).translate((BUZ[0], BUZ[1], T)), "chip"))
    box("cap1", -3, -4, 2.0, 1.25, 1.2, "tan")
    box("cap2", 6, 12, 2.0, 1.25, 1.2, "tan")
    box("cap3", -12, -12, 2.0, 1.25, 1.2, "tan")
    box("crystal", -8, 4, 3.2, 2.5, 0.8, "metal")
    return comps

# ---------------- 4. GNSS-модуль u-blox M10 ----------------
def make_gnss():
    pcb = rrect(25.0, 25.0, 1.0, 1.0)
    patch = cq.Workplane("XY").box(25.0 - 0.5, 25.0 - 0.5, 4.0, centered=(True, True, False)).translate((0, 0, 1.0)).edges("|Z").fillet(0.8)
    patch = patch.cut(cq.Workplane("XY").box(19, 19, 0.2, centered=(True, True, False)).translate((0, 0, 4.85)))
    silver = cq.Workplane("XY").box(19, 19, 0.15, centered=(True, True, False)).translate((0, 0, 4.85))
    feed = cq.Workplane("XY").center(2.5, 0).circle(0.6).extrude(0.4).translate((0, 0, 5.0))
    shield = cq.Workplane("XY").box(12, 12, 2.0, centered=(True, True, False)).translate((0, 0, -2.0))
    return pcb, patch, silver.union(feed), shield

# ---------------- 5. Кнопка (TPU) і світловоди (прозорий PETG) ----------------
def make_button():
    b = cq.Workplane("XY").circle(3.9).extrude(2.2).faces(">Z").edges().fillet(0.8)
    flange = cq.Workplane("XY").circle(5.2).extrude(0.8)
    stem = cq.Workplane("XY").circle(1.6).extrude(1.6).translate((0, 0, -1.6))
    return b.union(flange).union(stem)

def make_lightpipe():
    lp = cq.Workplane("XY")
    s = None
    for yy in LED_Y:
        p = cq.Workplane("XY").center(0, yy).circle(1.45).extrude(H_TOP - ROOF - 2.6 + ROOF)
        s = p if s is None else s.union(p)
    bar = cq.Workplane("XY").box(3.4, 16, 1.0, centered=(True, True, False)).translate((0, 8, 0))
    return s.union(bar)

# ---------------- 6. Кронштейн на торпедо (ластівчин хвіст) ----------------
def make_mount():
    plate = rrect(46, 50, 6, 3.0).edges("<Z").fillet(1.0)
    plate = plate.cut(rrect(40, 44, 4, 0.6).translate((0, 0, -0.001)))   # заглиблення під VHB
    rail = dovetail_profile(DOVE_W, DOVE_H, DOVE_ANG, W - 6).translate((0, -3.0, 3.0))
    m = plate.union(rail)
    m = m.cut(cq.Workplane("XY").center(0, 16).circle(1.05).extrude(10))     # отвір під фіксуючий штифт
    m = m.cut(cq.Workplane("XY").rect(30, 1.0).extrude(3.0 + DOVE_H + 1).translate((0, -26, 0)))  # гнучка кромка
    return m

def make_pin():
    p = cq.Workplane("XY").circle(1.0).extrude(9.0)
    return p.union(cq.Workplane("XY").circle(2.4).extrude(1.2).translate((0, 0, -1.2)))

# ---------------- 7. Гвинти M2.5x12 ----------------
def make_screw(length=12.0):
    head = cq.Workplane("XY").circle(2.25).extrude(1.6).faces("<Z").edges().fillet(0.3)
    head = head.cut(cq.Workplane("XY").polygon(6, 2.3).extrude(1.0).translate((0, 0, -0.01)))
    shaft = cq.Workplane("XY").circle(1.25).extrude(length).translate((0, 0, 1.6))
    return head.union(shaft)

def make_insert():
    ins = cq.Workplane("XY").circle(1.8).extrude(4.0)
    for k in range(3):
        ins = ins.union(cq.Workplane("XY").circle(1.95).extrude(0.6).translate((0, 0, 0.5 + k * 1.3)))
    return ins.cut(cq.Workplane("XY").circle(1.25).extrude(4.0))

# ---------------- 8. OBD2-штекер (J1962) з перетворювачем ----------------
OBD_L, OBD_W, OBD_H = 44.0, 48.0, 22.0   # X — довжина вздовж осі вставки
def obd_shell_half(top=True):
    body = rrect(OBD_L, OBD_W, 6.0, OBD_H / 2)
    body = body.edges("<Z").fillet(3.0)
    inner = rrect(OBD_L - 4, OBD_W - 4, 4.0, OBD_H / 2).translate((0, 0, 1.8))
    s = body.cut(inner)
    # рифлення для пальців
    for i in range(6):
        s = s.cut(cq.Workplane("XY").box(1.2, OBD_W + 2, 0.8, centered=(True, True, False)).translate((-8 + i * 3.2, 0, -0.01)))
    # вихід кабелю + втулка
    s = s.cut(cq.Workplane("YZ").circle(CABLE_D / 2 + 0.2).extrude(6).translate((OBD_L / 2 - 3, 0, OBD_H / 2)))
    # отвори під гвинт (по центру)
    s = s.union(cq.Workplane("XY").circle(3.0).extrude(OBD_H / 2).translate((4, 0, 0)))
    if top:
        s = s.cut(cq.Workplane("XY").circle(1.4).extrude(OBD_H).translate((4, 0, -1)))
        s = s.cut(cq.Workplane("XY").circle(2.6).extrude(2.0).translate((4, 0, -0.01)))
    else:
        s = s.cut(cq.Workplane("XY").circle(1.8).extrude(OBD_H).translate((4, 0, 3)))
    # проріз під колодку J1962 (X-)
    s = s.cut(cq.Workplane("XY").box(8, 40, 7.8, centered=(True, True, False)).translate((-OBD_L / 2 + 1, 0, OBD_H / 2 - 7.8 + 0.01)))
    return s

def make_j1962():
    """Колодка J1962 male: трапецієвидний D-профіль, 16 контактів."""
    top_w, bot_w, h, depth = 38.0, 30.0, 15.0, 12.0
    pts = [(-bot_w / 2, -h / 2), (bot_w / 2, -h / 2), (top_w / 2, h / 2), (-top_w / 2, h / 2)]
    prof = cq.Workplane("YZ").polyline(pts).close().extrude(depth)
    prof = prof.edges("|X").fillet(2.0)
    cav = cq.Workplane("YZ").polyline([(-bot_w / 2 + 1.6, -h / 2 + 1.6), (bot_w / 2 - 1.6, -h / 2 + 1.6),
                                       (top_w / 2 - 1.6, h / 2 - 1.6), (-top_w / 2 + 1.6, h / 2 - 1.6)]).close().extrude(depth - 3)
    cav = cav.edges("|X").fillet(1.0)
    shroud = prof.cut(cav)
    # ключ-виступ по центру
    shroud = shroud.union(cq.Workplane("YZ").rect(4, 2).extrude(depth - 3).translate((0, 0, h / 2 - 2.6)))
    # 16 контактів 2 ряди по 8
    pins = None
    for row, zz in ((0, 2.5), (1, -2.5)):
        for i in range(8):
            yy = -12.25 + i * 3.5
            p = cq.Workplane("YZ").center(yy, zz).rect(1.2, 2.2).extrude(depth - 3.5)
            pins = p if pins is None else pins.union(p)
    flange = cq.Workplane("YZ").rect(top_w + 2, 7.6).extrude(4).translate((depth, 0, 0))
    shroud = shroud.union(flange)
    return shroud.translate((-depth, 0, 0)), pins.translate((-depth + 0.5 - 0.5, 0, 0))

def make_obd_pcb():
    b = rrect(30, 36, 2, 1.2)
    comps = [cq.Workplane("XY").box(10, 6, 4.5, centered=(True, True, False)).translate((-4, 6, 1.2)),   # дросель
             cq.Workplane("XY").box(5, 4, 1.5, centered=(True, True, False)).translate((6, 6, 1.2)),     # MP2459
             cq.Workplane("XY").circle(3.2).extrude(7).translate((-4, -8, 1.2)),                         # конденсатор
             cq.Workplane("XY").box(5, 3, 2.3, centered=(True, True, False)).translate((7, -8, 1.2)),    # TVS SMBJ24A
             cq.Workplane("XY").box(4, 2, 1.0, centered=(True, True, False)).translate((7, -2, 1.2))]    # запобіжник PTC
    return b, comps

def make_cable_path(p0, p1, sag=-25):
    mid = ((p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2 + 10, min(p0[2], p1[2]) + sag)
    path = cq.Workplane("XY").spline([p0, mid, p1], tangents=[(1, 0, 0), (1, 0, 0)], includeCurrent=False)
    prof = cq.Workplane(cq.Plane(origin=p0, xDir=(0, 1, 0), normal=(1, 0, 0))).circle(CABLE_D / 2 - 0.3)
    return prof.sweep(path)

def make_strain_relief():
    sr = cq.Workplane("YZ").circle(CABLE_D / 2 + 1.2).workplane(offset=10).circle(CABLE_D / 2 + 0.3).loft()
    ring = cq.Workplane("YZ").circle(CABLE_D / 2 + 2.0).extrude(2.0)
    return sr.union(ring)

# ================= збірка =================
def build():
    parts = {}  # name -> (shape, color, assembled_loc, exploded_offset)
    def add(name, shape, color, loc=(0, 0, 0), exp=(0, 0, 0)):
        parts[name] = (shape, color, loc, exp)

    base = make_base(); cover = make_cover(); pcb = make_pcb()
    add("01_base", base, "shell", (0, 0, 0), (0, 0, 0))
    add("02_cover", cover.translate((0, 0, H_BASE)), "shell", (0, 0, 0), (0, 0, 92))
    add("03_pcb", pcb.translate((0, 0, PCB_Z)), "pcb", (0, 0, 0), (0, 0, 30))
    for n, s, col in make_components():
        add("03c_" + n, s.translate((0, 0, PCB_Z)), col, (0, 0, 0), (0, 0, 30))
    gp, gpatch, gsilver, gshield = make_gnss()
    gz = H_BASE + H_TOP - ROOF - 1.0 - 4.0 - 0.15
    for n, s, col in (("04_gnss_pcb", gp, "pcbblue"), ("04_gnss_patch", gpatch, "ceramic"),
                      ("04_gnss_silver", gsilver, "silver"), ("04_gnss_shield", gshield, "metal")):
        add(n, s.translate((-14, 0, gz)), col, (0, 0, 0), (0, 0, 62))
    add("05_button", make_button().translate((BTN[0], BTN[1], H_BASE + H_TOP - 2.2 - 0.6)), "tpu", (0, 0, 0), (0, 0, 120))
    add("06_lightpipe", make_lightpipe().translate((LED_X, 0, PCB_Z + PCB_T + 1.7)), "clear", (0, 0, 0), (0, 0, 48))
    add("07_mount", make_mount().translate((0, 0, -3.0 - 0.0)).translate((0, 0, -0.0)), "mount", (0, 0, -3.0 + 0.0), (0, 0, -40))
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = (sx * SCREW_X, sy * SCREW_Y)
            add(f"08_screw_{sx}_{sy}", make_screw().translate((p[0], p[1], 0.6)), "steel", (0, 0, 0), (0, 0, -22 if False else -18))
            add(f"09_insert_{sx}_{sy}", make_insert().translate((p[0], p[1], H_BASE)), "brass", (0, 0, 0), (0, 0, 76))
    # ---- OBD-штекер: будуємо в локальних координатах (контакти до X-), розвертаємо на 180°
    OX = 150.0
    obd = {}
    def oadd(name, shape, color, exp):
        obd[name] = (shape, color, exp)
    oadd("10_obd_shell_bottom", obd_shell_half(top=False), "shell", (0, 0, -25))
    oadd("11_obd_shell_top", obd_shell_half(top=True).mirror("XY").translate((0, 0, OBD_H)), "shell", (0, 0, 55))
    sh, pins = make_j1962()
    oadd("12_j1962_shroud", sh.translate((-OBD_L / 2 + 4, 0, OBD_H / 2)), "black", (-35, 0, 0))
    oadd("12_j1962_pins", pins.translate((-OBD_L / 2 + 4, 0, OBD_H / 2)), "brass", (-35, 0, 0))
    ob, oc = make_obd_pcb()
    oadd("13_obd_pcb", ob.translate((3, 0, 2.5)), "pcb", (0, 0, 22))
    for i, c in enumerate(oc):
        oadd(f"13c_obd_comp{i}", c.translate((3, 0, 2.5)), "chip", (0, 0, 22))
    oadd("14_obd_screw", make_screw().translate((4, 0, OBD_H)).mirror("XY", (0, 0, OBD_H)).translate((0, 0, 0.6)), "steel", (0, 0, 80))
    oadd("15_strain_relief_obd", make_strain_relief().translate((OBD_L / 2 - 1, 0, OBD_H / 2)), "tpu", (40, 0, 0))
    for n, (shp, col, e) in obd.items():
        add(n, shp.rotate((0, 0, 0), (0, 0, 1), 180).translate((OX, 0, 0)), col, (0, 0, 0), (-e[0], -e[1], e[2]))
    sr1 = make_strain_relief().translate((L / 2 - 1, 0, H_BASE))
    add("15_strain_relief_puck", sr1, "tpu", (0, 0, 0), (14, 0, 0))
    cable = make_cable_path((L / 2 + 9, 0, H_BASE), (OX - OBD_L / 2 - 9, 0, OBD_H / 2), sag=-6)
    add("16_cable", cable, "cable", (0, 0, 0), (0, 0, 0))
    add("17_lock_pin", make_pin().translate((0, 16, -3.0 - 0.0)).translate((0, 0, 0)), "steel", (0, 0, 0), (0, 0, -70))
    return parts

if __name__ == "__main__":
    import json
    parts = build()
    assy_a = cq.Assembly(name="yakir_assembled")
    assy_e = cq.Assembly(name="yakir_exploded")
    meta = {}
    for name, (shape, color, loc, exp) in parts.items():
        s = shape.translate(loc)
        val = s.val() if hasattr(s, "val") else s
        if not val.isValid():
            print("INVALID", name)
        assy_a.add(s, name=name)
        assy_e.add(s.translate(exp), name=name)
        os.makedirs(f"{OUT}/stl_parts", exist_ok=True)
        cq.exporters.export(s, f"{OUT}/stl_parts/{name}.stl", tolerance=0.03, angularTolerance=0.15)
        cq.exporters.export(s.translate(exp), f"{OUT}/stl_parts/{name}__exp.stl", tolerance=0.03, angularTolerance=0.15)
        meta[name] = {"color": color}
    assy_a.save(f"{OUT}/yakir_assembled.step")
    assy_e.save(f"{OUT}/yakir_exploded.step")
    json.dump(meta, open(f"{OUT}/parts.json", "w"), ensure_ascii=False, indent=1)
    # окремі файли для 3D-друку (у положенні для друку)
    pr = f"{OUT}/print"; os.makedirs(pr, exist_ok=True)
    cq.exporters.export(make_base(), f"{pr}/01_base_PETG.stl")
    cq.exporters.export(make_cover().rotate((0,0,0),(1,0,0),180), f"{pr}/02_cover_PETG.stl")
    cq.exporters.export(make_button(), f"{pr}/05_button_TPU.stl")
    cq.exporters.export(make_lightpipe(), f"{pr}/06_lightpipe_clearPETG.stl")
    cq.exporters.export(make_mount(), f"{pr}/07_dash_mount_PETG.stl")
    cq.exporters.export(make_pin(), f"{pr}/17_lock_pin_PETG.stl")
    cq.exporters.export(obd_shell_half(False), f"{pr}/10_obd_shell_bottom_PETG.stl")
    cq.exporters.export(obd_shell_half(True), f"{pr}/11_obd_shell_top_PETG.stl")
    cq.exporters.export(make_strain_relief(), f"{pr}/15_strain_relief_TPU.stl")
    for n,s in (("01_base",make_base()),("02_cover",make_cover()),("07_dash_mount",make_mount())):
        cq.exporters.export(s, f"{OUT}/{n}.step")
    print("done", len(parts))
