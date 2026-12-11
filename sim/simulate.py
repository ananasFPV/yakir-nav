"""Симуляція: міська поїздка 12 хв, з 2-ї хвилини GPS підмінено.
Порівнюємо похибку: (1) підмінений GPS, (2) ЯКІР без карти (колеса OBD2 + гіроскоп),
(3) ЯКІР + прив'язка до доріг. Параметри шумів — типові для датчиків, НЕ виміряні.
"""
import numpy as np, json, sys
rng = np.random.default_rng(7)
dt = 0.1; BLOCK = 200.0
# маршрут: (довжина в кварталах, поворот після: +1 ліво, -1 право, 0 кінець)
legs = [(3, 1), (2, -1), (4, -1), (1, 1), (5, 1), (3, -1), (2, -1), (6, 1), (2, 1), (4, -1), (3, 0)]
pos = np.array([0.0, 0.0]); hdg = 0.0
T, P, H, V = [], [], [], []
t = 0.0
R_T = 3.5 * 4.0 / (np.pi / 2)
prev_turn = 0
for nblk, turn in legs:
    L = nblk * BLOCK - (R_T if prev_turn else 0) - (R_T if turn else 0); s = 0.0; prev_turn = turn
    vmax = rng.uniform(11, 15)  # 40-54 км/год
    stops = sorted(rng.choice(np.arange(1, nblk + 1), size=min(nblk, rng.integers(0, 2) + 1), replace=False) * BLOCK - 15)
    v = 0.0
    while s < L:
        nxt = [x for x in stops if x > s]
        dist_to_stop = (nxt[0] - s) if nxt else (L - s if turn else 1e9)
        target = min(vmax, np.sqrt(max(2 * 1.5 * max(dist_to_stop, 0), 0)) + (3.5 if (not nxt and turn) else 0))
        a = np.clip((target - v) / 1.0, -2.5, 1.8)
        v = max(0.0, v + a * dt)
        if nxt and nxt[0] - s < 0.6 and v < 0.4:
            for _ in range(int(rng.uniform(15, 35) / dt)):  # стоїмо на світлофорі
                T.append(t); P.append(pos.copy()); H.append(hdg); V.append(0.0); t += dt
            stops.remove(nxt[0]); v = 0.5
        ds = v * dt; s += ds
        pos = pos + ds * np.array([np.cos(hdg), np.sin(hdg)])
        T.append(t); P.append(pos.copy()); H.append(hdg); V.append(v); t += dt
    if turn:
        # плавний поворот 90° за ~4 с на швидкості 3.5 м/с
        n = int(4.0 / dt)
        for _ in range(n):
            hdg += turn * (np.pi / 2) / n
            pos = pos + 3.5 * dt * np.array([np.cos(hdg), np.sin(hdg)])
            T.append(t); P.append(pos.copy()); H.append(hdg); V.append(3.5); t += dt
        # вирівнюємо на сітку (геометрія маршруту)
        pos = np.round(pos / BLOCK) * BLOCK if False else pos
T = np.array(T); P = np.array(P); H = np.array(H); V = np.array(V)
N = len(T); SPOOF = 120.0
# --- сенсори ---
yaw_rate = np.gradient(np.unwrap(H), dt)
gyro_bias = np.deg2rad(0.25)                           # °/с, зсув гіроскопа до калібрування
gyro = yaw_rate + gyro_bias + np.deg2rad(0.02) * rng.standard_normal(N) / np.sqrt(dt) * np.sqrt(dt)
scale = 1.0 + 0.012                                     # 1.2 % похибка розміру шин
obd = np.floor(V * 3.6 * scale) / 3.6                   # PID 0x0D: цілі км/год
obd_idx = (np.arange(N) % 1 == 0)
# --- підмінений GPS: точка «стрибає» в аеропорт за 24 км ---
spoof_xy = np.array([17000.0, -17000.0])
gps_err = np.where(T < SPOOF, rng.normal(3, 1, N).clip(0.5), np.hypot(*(spoof_xy - P[0])) + 0 * T)
gps_err = np.where(T < SPOOF, gps_err, np.hypot(spoof_xy[0] - P[:, 0], spoof_xy[1] - P[:, 1]))
# --- ЯКІР: dead reckoning ---
def run(map_match):
    k0 = np.searchsorted(T, SPOOF)
    x = P[k0].copy(); h = H[k0]
    b = gyro_bias - np.deg2rad(0.03); still = 0; est_scale = 1.0 / scale * (1 + 0.003)   # масштаб відкалібровано по GPS до тривоги (залишок 0.3 %)
    out = np.zeros(N); turning = 0.0; last_turn_h = h
    for k in range(k0, N):
        v = obd[k] * est_scale
        if obd[k] == 0:  # стоїмо: калібруємо нуль гіроскопа
            still += 1
            if still > 20: b = 0.98 * b + 0.02 * gyro[k]
        else: still = 0
        w = gyro[k] - b
        h += w * dt
        x = x + v * dt * np.array([np.cos(h), np.sin(h)])
        if map_match:
            # 1) курс прив'язуємо до напрямку вулиці, коли їдемо прямо
            if abs(w) < np.deg2rad(2):
                street_h = np.round(h / (np.pi / 2)) * (np.pi / 2)
                h = h + 0.02 * (street_h - h)
                # 2) поперечна координата — на вісь найближчої вулиці
                if abs(np.cos(street_h)) > 0.5: x[1] += 0.05 * (np.round(x[1] / BLOCK) * BLOCK - x[1])
                else: x[0] += 0.05 * (np.round(x[0] / BLOCK) * BLOCK - x[0])
            # 3) після повороту на 90° — поздовжня координата на перехрестя
            turning = turning + w * dt if abs(w) > np.deg2rad(5) else turning
            if abs(turning) > np.deg2rad(70) and abs(w) < np.deg2rad(3):
                x = np.round(x / BLOCK) * BLOCK + (x - np.round(x / BLOCK) * BLOCK) * 0.0
                turning = 0.0
        out[k] = np.hypot(*(x - P[k]))
    out[:k0] = gps_err[:k0]
    return out
dr = run(False); dm = run(True)
step = int(5 / dt)
res = {"t": (T[::step] / 60).round(2).tolist(), "gps": gps_err[::step].round(1).tolist(),
       "dr": dr[::step].round(1).tolist(), "dm": dm[::step].round(1).tolist(),
       "spoof_min": SPOOF / 60, "dur_min": round(T[-1] / 60, 1), "dist_km": round(float(np.sum(V) * dt / 1000), 2)}
# траєкторії для карти
def track(map_match):
    k0 = np.searchsorted(T, SPOOF); x = P[k0].copy(); h = H[k0]; b = gyro_bias - np.deg2rad(0.03); still = 0; est = 1.0 / scale * 1.003; tr = []; turning = 0
    for k in range(k0, N):
        v = obd[k] * est
        if obd[k] == 0:
            still += 1
            if still > 20: b = 0.98 * b + 0.02 * gyro[k]
        else: still = 0
        w = gyro[k] - b; h += w * dt; x = x + v * dt * np.array([np.cos(h), np.sin(h)])
        if map_match:
            if abs(w) < np.deg2rad(2):
                sh = np.round(h / (np.pi / 2)) * (np.pi / 2); h = h + 0.02 * (sh - h)
                if abs(np.cos(sh)) > 0.5: x[1] += 0.05 * (np.round(x[1] / BLOCK) * BLOCK - x[1])
                else: x[0] += 0.05 * (np.round(x[0] / BLOCK) * BLOCK - x[0])
            turning = turning + w * dt if abs(w) > np.deg2rad(5) else turning
            if abs(turning) > np.deg2rad(70) and abs(w) < np.deg2rad(3):
                x = np.round(x / BLOCK) * BLOCK; turning = 0
        if k % step == 0: tr.append(x.round(1).tolist())
    return tr
res["true"] = P[::step].round(1).tolist(); res["k0"] = int(np.searchsorted(T, SPOOF) // step)
res["tr_dr"] = track(False); res["tr_dm"] = track(True)
print("dur", res["dur_min"], "km", res["dist_km"], "final dr", dr[-1].round(1), "dm", dm[-1].round(1), "max dm", dm[int(SPOOF/dt):].max().round(1), "gps", gps_err[-1].round(0))
json.dump(res, open(sys.argv[1], "w"))
