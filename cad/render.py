"""Рендер моделі ЯКІР (VTK offscreen + PIL для підписів).
python render.py OUT_DIR MODE(asm|exp) PNG --az -30 --el 25 --filter 0 --zoom 1 --labels puck|obd --clip y"""
import vtk, json, argparse, numpy as np
from PIL import Image, ImageDraw, ImageFont
ap = argparse.ArgumentParser()
ap.add_argument("out"); ap.add_argument("mode"); ap.add_argument("png")
ap.add_argument("--az", type=float, default=-30); ap.add_argument("--el", type=float, default=25)
ap.add_argument("--filter", default=""); ap.add_argument("--exclude", default=""); ap.add_argument("--zoom", type=float, default=1.0)
ap.add_argument("--labels", default=""); ap.add_argument("--clip", type=float, default=None)
ap.add_argument("--size", default="2000x1300"); ap.add_argument("--pan", default="0,0")
a = ap.parse_args()
Wd, Ht = map(int, a.size.split("x"))
meta = json.load(open(f"{a.out}/parts.json"))
COL = {"shell": ((0.17,0.19,0.23),0.35), "pcb": ((0.04,0.36,0.20),0.3), "pcbdark": ((0.12,0.12,0.12),0.3), "pcbblue": ((0.08,0.2,0.5),0.3),
 "metal": ((0.80,0.81,0.82),0.8), "chip": ((0.09,0.09,0.10),0.4), "white": ((0.93,0.93,0.9),0.2), "tan": ((0.72,0.55,0.35),0.3),
 "ceramic": ((0.84,0.80,0.70),0.2), "silver": ((0.88,0.88,0.9),0.9), "tpu": ((0.98,0.52,0.06),0.2), "clear": ((0.70,0.88,1.0),0.6),
 "mount": ((0.50,0.54,0.60),0.3), "steel": ((0.62,0.64,0.67),0.8), "brass": ((0.86,0.66,0.25),0.8), "black": ((0.08,0.08,0.09),0.3),
 "cable": ((0.06,0.06,0.07),0.3)}
LABELS = {
 "puck": [("02","Кришка з радіопрозорим вікном над антеною"),("05","Кнопка (TPU): калібрування / позначка"),
          ("09","Латунні вставки M2.5 (впаюються паяльником)"),("04","GNSS u-blox M10: детектор спуфінгу/глушіння"),
          ("06","Світловоди 3×LED: GPS ок / спуфінг / навігація без GPS"),
          ("03","Плата: ESP32-S3, IMU, CAN, флеш 16 МБ"),
          ("01","Основа з пазом «ластівчин хвіст»"),("08","Гвинти M2.5×12"),("17","Штифт-фіксатор (захист від крадіжки)"),
          ("07","Кронштейн на торпедо, клеїться на 3M VHB")],
 "obd": [("14","Гвинт M2.5"),("11","Верхня половина корпусу (PETG)"),("13","Плата живлення 12→5 В, TVS-захист, запобіжник"),
         ("12","Колодка OBD2 J1962, 16 контактів (CAN: 6, 14)"),("10","Нижня половина корпусу"),("15","Втулка кабелю (TPU)")]}
r = vtk.vtkRenderer(); r.SetBackground(1,1,1); r.GradientBackgroundOff()
w = vtk.vtkRenderWindow(); w.SetOffScreenRendering(1); w.AddRenderer(r); w.SetSize(Wd, Ht); w.SetMultiSamples(8)
bounds = {}
plane = None
if a.clip is not None:
    plane = vtk.vtkPlane(); plane.SetOrigin(0, a.clip, 0); plane.SetNormal(0, 1, 0)
for name, m in meta.items():
    if a.filter and not any(name.startswith(f) for f in a.filter.split(",")): continue
    if a.exclude and any(name.startswith(f) for f in a.exclude.split(",")): continue
    if a.mode == "exp" and name.startswith("16_cable"): continue
    rd = vtk.vtkSTLReader(); rd.SetFileName(f"{a.out}/stl_parts/{name}{'__exp' if a.mode=='exp' else ''}.stl"); rd.Update()
    src = rd
    if plane is not None:
        cl = vtk.vtkClipPolyData(); cl.SetInputConnection(rd.GetOutputPort()); cl.SetClipFunction(plane); src = cl
    nm = vtk.vtkPolyDataNormals(); nm.SetInputConnection(src.GetOutputPort()); nm.SetFeatureAngle(35); nm.SplittingOn(); nm.ConsistencyOn()
    mp = vtk.vtkPolyDataMapper(); mp.SetInputConnection(nm.GetOutputPort())
    act = vtk.vtkActor(); act.SetMapper(mp)
    c, spec = COL[m["color"]]
    p = act.GetProperty(); p.SetColor(*c); p.SetSpecular(spec*0.6); p.SetSpecularPower(40); p.SetDiffuse(0.85); p.SetAmbient(0.2)
    if m["color"] == "clear": p.SetOpacity(0.6)
    if plane is not None:
        bp = vtk.vtkProperty(); bp.SetColor(0.85, 0.25, 0.15); bp.SetAmbient(0.6); act.SetBackfaceProperty(bp)
    r.AddActor(act)
    b = rd.GetOutput().GetBounds(); key = name[:2]
    if key in bounds:
        ob = bounds[key]; bounds[key] = [min(ob[0],b[0]),max(ob[1],b[1]),min(ob[2],b[2]),max(ob[3],b[3]),min(ob[4],b[4]),max(ob[5],b[5])]
    else: bounds[key] = list(b)
    if m["color"] in ("shell","mount","tpu","black"):
        fe = vtk.vtkFeatureEdges(); fe.SetInputConnection(nm.GetOutputPort()); fe.BoundaryEdgesOff(); fe.ManifoldEdgesOff(); fe.NonManifoldEdgesOff(); fe.SetFeatureAngle(60)
        em = vtk.vtkPolyDataMapper(); em.SetInputConnection(fe.GetOutputPort()); em.ScalarVisibilityOff()
        ea = vtk.vtkActor(); ea.SetMapper(em); ea.GetProperty().SetColor(0.55,0.6,0.68) if m["color"]!="mount" else ea.GetProperty().SetColor(0.2,0.22,0.25)
        ea.GetProperty().SetLineWidth(1.4); ea.GetProperty().SetOpacity(0.55); r.AddActor(ea)
r.RemoveAllLights()
for pos, inten in (((1,-1,2),0.75),((-2,1,1),0.35),((0,2,-1),0.18),((2,2,3),0.3),((-1,-2,0.5),0.2)):
    l = vtk.vtkLight(); l.SetLightTypeToSceneLight(); l.SetPosition(*[x*1000 for x in pos]); l.SetFocalPoint(0,0,0); l.SetIntensity(inten); r.AddLight(l)
cam = r.GetActiveCamera(); cam.SetViewUp(0,0,1); cam.SetPosition(0,-1,0); cam.SetFocalPoint(0,0,0)
r.ResetCamera(); cam.Azimuth(a.az); cam.Elevation(a.el); cam.OrthogonalizeViewUp(); r.ResetCamera(); cam.Zoom(a.zoom)
px, py = map(float, a.pan.split(","))
if px or py:
    # зсув зображення (у частках висоти кадру)
    fp = np.array(cam.GetFocalPoint()); pos = np.array(cam.GetPosition())
    d = np.linalg.norm(pos - fp); h = 2*d*np.tan(np.radians(cam.GetViewAngle()/2))
    up = np.array(cam.GetViewUp()); right = np.cross(fp - pos, up); right /= np.linalg.norm(right)
    sh = -px*h*right - py*h*up
    cam.SetFocalPoint(*(fp+sh)); cam.SetPosition(*(pos+sh))
r.ResetCameraClippingRange()
r.UseSSAOOn(); r.SetSSAORadius(4.0); r.SetSSAOBias(0.05); r.SetSSAOKernelSize(128); r.SSAOBlurOn()
w.Render()
wf = vtk.vtkWindowToImageFilter(); wf.SetInput(w); wf.Update()
pw = vtk.vtkPNGWriter(); pw.SetFileName(a.png); pw.SetInputConnection(wf.GetOutputPort()); pw.Write()
if a.labels:
    img = Image.open(a.png).convert("RGB"); d = ImageDraw.Draw(img)
    f = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf", 30)
    fb = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 26)
    items = []
    for key, text in LABELS[a.labels]:
        if key not in bounds: continue
        b = bounds[key]; pt = [(b[0]+b[1])/2, (b[2]+b[3])/2, (b[4]+b[5])/2]
        co = vtk.vtkCoordinate(); co.SetCoordinateSystemToWorld(); co.SetValue(*pt)
        x, y = co.GetComputedDoubleDisplayValue(r); items.append((Ht - y, x, key, text))
    items.sort()
    n = len(items); top, bot = 90, Ht - 90
    colx = int(Wd * 0.53)
    for i, (y, x, key, text) in enumerate(items):
        ly = top + (bot - top) * (i / max(n - 1, 1))
        d.line([(x, y), (colx - 30, ly), (colx - 6, ly)], fill=(40, 46, 56), width=3)
        d.ellipse([x-7, y-7, x+7, y+7], fill=(230, 120, 20), outline=(255,255,255), width=2)
        d.ellipse([colx-6, ly-22, colx+38, ly+22], fill=(230, 120, 20))
        d.text((colx+16, ly), str(int(key)), font=fb, fill="white", anchor="mm")
        d.text((colx+52, ly), text, font=f, fill=(25, 28, 34), anchor="lm")
    img.save(a.png)
print("ok", a.png)
