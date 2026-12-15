import WebGUI
import HAL
import Frequency

import math
import numpy as np
import time

IDEAL_RATE = 50 #20
MAP_URL = '/resources/exercises/montecarlo_laser_loc/images/mapgrannyannie.png'
FREE_THRESHOLD = 0.5 
#píxel > umbral -> celda libre; el resto, obstáculo/desconocido

# Partículas
N_INIT = 2000 #para depurar prueba con 50-100
N_MIN = 800
N_MAX = 1500 #4000

# Láser
N_BEAMS = 18 #rayos que usamos de los 180 //36
MAX_RANGE = 6.0 #se recorta tanto el láser real como el teórico //8.0
SIGMA_LASER = 0.3 #desviación de la gaussiana del modelo de observación
P_RANDOM = 0.05 #robustez ante lecturas raras/obstáculos no mapeados
N_RANDOM_FRAC = 0.03   # partículas aleatorias inyectadas por iteración
TEMPER = 0.15 #suaviza los pesos
RAY_STEP_PX = 2.0 #paso del raycasting en píxeles //1.0
#log-verosimilitud que se resta a las partículas dentro de una pared
WALL_PENALTY = 200.0

A1, A2, A3, A4 = 0.05, 0.02, 0.05, 0.02
MIN_TRANS = 0.05 #sólo actualizamos el filtro si el robot se ha movido
MIN_ROT = 0.05 #rad
JITTER_XY = 0.05 #ruido tras la ruleta para no tener partículas idénticas
JITTER_YAW = 0.02

#población adaptativa (según dispersión de las partículas)
SPREAD_LOW = 0.3 #por debajo -> bien localizado -> N_MIN
SPREAD_HIGH = 2.0 #por encima -> perdido -> N_MAX

#si ni la mejor partícula explica el láser durante varias iteraciones
LOST_AVG_LOGLIK = -1.5 #log-verosimilitud media por rayo de la MEJOR partícula
LOST_ITERS = 5

V_FWD = 0.3 #0.5
W_TURN = 0.8
FRONT_STOP = 1.0
FRONT_CLEAR = 1.5

rng = np.random.default_rng()

# MAPA Y CONVERSIÓN MUNDO a PÍXEL
map_img = np.array(WebGUI.getMap(MAP_URL))
gray = map_img[:, :, 0] if map_img.ndim == 3 else map_img
free_mask = gray > FREE_THRESHOLD
occ_mask = ~free_mask
H, W = occ_mask.shape

free_cells = np.argwhere(free_mask) #(fila, col)

def _pose_to_px(x, y):
    r = WebGUI.poseToMap(x, y, 0)
    return np.array([float(r[0]), float(r[1])])

# Calibramos la transformación afín mundo->píxel una sola vez (así evitamos
# llamar a poseToMap miles de veces por iteración):  px = A @ [x, y] + p0
pts_w = np.array([[x, y] for x in (-10, 0, 10) for y in (-10, 0, 10)], dtype=float)
pts_p = np.array([_pose_to_px(x, y) for x, y in pts_w])
M = np.column_stack([pts_w, np.ones(len(pts_w))])
sol, *_ = np.linalg.lstsq(M, pts_p, rcond=None)   # (3, 2)
A = sol[:2].T
p0 = sol[2]
SWAP_RC = True
if SWAP_RC:
    A = A[::-1].copy() #intercambia filas: ahora [col, fila]
    p0 = p0[::-1].copy()
A_inv = np.linalg.inv(A)
PX_PER_M = float(np.sqrt(abs(np.linalg.det(A))))
print(PX_PER_M)

RAY_STEP_M = RAY_STEP_PX / PX_PER_M
#distancias a muestrear
RAY_DS = np.arange(RAY_STEP_M, MAX_RANGE + RAY_STEP_M, RAY_STEP_M)

#ángulo de cada rayo respecto al frente del robot 
#índice 0 = derecha, 90 = frente
BEAM_IDX = np.linspace(0, 179, N_BEAMS).astype(int)
BEAM_REL = np.radians(BEAM_IDX) - math.pi / 2

"""pix: (N,2) [x_px, y_px] -> (N,2) [x, y] mundo"""
def pix_to_world(pix):
    return (pix - p0) @ A_inv.T

def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi

# PARTÍCULAS
"""n partículas [x, y, yaw] en celdas libres del mapa, orientación aleatoria."""
def random_particles(n):
    idx = rng.integers(len(free_cells), size=n)
    cells = free_cells[idx]
    #(col,row) + subpíxel -> (x_px, y_px)
    pix = cells[:, ::-1] + rng.random((n, 2))
    xy = pix_to_world(pix)
    yaw = rng.uniform(-math.pi, math.pi, n)
    return np.column_stack([xy, yaw])

def in_wall(P):
    px = (A[0, 0] * P[:, 0] + A[0, 1] * P[:, 1] + p0[0]).astype(np.int32)
    py = (A[1, 0] * P[:, 0] + A[1, 1] * P[:, 1] + p0[1]).astype(np.int32)
    out = (px < 0) | (px >= W) | (py < 0) | (py >= H)
    return out | occ_mask[np.clip(py, 0, H - 1), np.clip(px, 0, W - 1)]

def converged_mass(P, w, est):
    #masa a menos de 1 m de la estimación
    return w[np.hypot(P[:, 0] - est[0], P[:, 1] - est[1]) < 1.0].sum()

def show(P, w):
    #showParticles usa el peso para dibujar: con 1/N salen invisibles.
    #escalamos para que la mejor valga 1.0.
    wv = w / w.max()
    WebGUI.showParticles(np.column_stack([P, wv]).tolist())

#MODELO DE MOVIMIENTO 
#odometría incremental + ruido por partícula
def motion_update(P, prev, cur):
    dx, dy = cur[0] - prev[0], cur[1] - prev[1]
    trans = math.hypot(dx, dy)
    rot1 = wrap(math.atan2(dy, dx) - prev[2]) if trans > 1e-3 else 0.0
    rot2 = wrap(cur[2] - prev[2] - rot1)

    n = len(P)
    r1 = rot1 - rng.normal(0, A1 * abs(rot1) + A2 * trans, n)
    t = trans - rng.normal(0, A3 * trans + A4 * (abs(rot1) + abs(rot2)), n)
    r2 = rot2 - rng.normal(0, A1 * abs(rot2) + A2 * trans, n)

    P[:, 0] += t * np.cos(P[:, 2] + r1)
    P[:, 1] += t * np.sin(P[:, 2] + r1)
    P[:, 2] = wrap(P[:, 2] + r1 + r2)
    return P

# LÁSER TEÓRICO 
#casteando los rayos vectorizados sobre el mapa
"""Devuelve (N, N_BEAMS) con la distancia teórica de cada rayo desde cada partícula."""
def expected_laser(P):
    chunk = 100
    out = np.empty((len(P), N_BEAMS), dtype=np.float32)
    for s in range(0, len(P), chunk):
        Q = P[s:s + chunk]
        ang = Q[:, 2][:, None] + BEAM_REL[None, :] #(n, R)
        xs = Q[:, 0][:, None, None] + RAY_DS * np.cos(ang)[..., None] #(n, R, S)
        ys = Q[:, 1][:, None, None] + RAY_DS * np.sin(ang)[..., None]
        pxs = (A[0, 0] * xs + A[0, 1] * ys + p0[0]).astype(np.int32)
        pys = (A[1, 0] * xs + A[1, 1] * ys + p0[1]).astype(np.int32)
        outside = (pxs < 0) | (pxs >= W) | (pys < 0) | (pys >= H)
        hit = occ_mask[np.clip(pys, 0, H - 1), np.clip(pxs, 0, W - 1)] | outside
        first = hit.argmax(axis=2) #primer obstáculo
        has_hit = hit.any(axis=2)
        out[s:s + chunk] = np.where(has_hit, RAY_DS[first], MAX_RANGE)
    return out

def real_laser():
    vals = np.array(HAL.getLaserData().values, dtype=np.float64)
    vals = np.nan_to_num(vals, nan=MAX_RANGE, posinf=MAX_RANGE, neginf=0.0)
    return np.clip(vals, 0.0, MAX_RANGE)

# MODELO DE OBSERVACIÓN
#gaussiana por rayo + suelo uniforme, en logaritmos
def log_likelihood(P, obs):
    exp = expected_laser(P)
    err = (exp - obs[BEAM_IDX][None, :]) / SIGMA_LASER
    ll = np.log(np.exp(-0.5 * err ** 2) + P_RANDOM).sum(axis=1)
    ll[in_wall(P)] -= WALL_PENALTY
    return ll

# RULETA
def roulette(P, w, n):
    c = np.cumsum(w)
    c[-1] = 1.0
    new = P[np.searchsorted(c, rng.random(n))].copy()
    new[:, 0] += rng.normal(0, JITTER_XY, n)
    new[:, 1] += rng.normal(0, JITTER_XY, n)
    new[:, 2] = wrap(new[:, 2] + rng.normal(0, JITTER_YAW, n))
    return new

# ESTIMACIÓN: 
#media ponderada de las partículas cercanas a la mejor, evita promediar entre
#varios grupos si la población es multimodal
def estimate_pose(P, w):
    best = P[np.argmax(w)]
    near = np.hypot(P[:, 0] - best[0], P[:, 1] - best[1]) < 1.0
    ww = w[near] / w[near].sum()
    x = float((P[near, 0] * ww).sum())
    y = float((P[near, 1] * ww).sum())
    yaw = math.atan2(float((np.sin(P[near, 2]) * ww).sum()),
                     float((np.cos(P[near, 2]) * ww).sum()))
    return x, y, yaw

def weighted_spread(P, w):
    mx, my = (P[:, 0] * w).sum(), (P[:, 1] * w).sum()
    var = (w * ((P[:, 0] - mx) ** 2 + (P[:, 1] - my) ** 2)).sum()
    return math.sqrt(var)

# CONDUCCIÓN SIMPLE 
#avanzar y esquivar con el láser para que el robot se mueva
turn_dir = 0.0

def drive(scan):
    global turn_dir
    front = scan[70:111].min()
    if turn_dir == 0.0 and front < FRONT_STOP:
        if scan[110:171].mean() > scan[10:71].mean():
            turn_dir = 1.0
        else:
            turn_dir = -1.0 #hacia el lado más libre
    if turn_dir != 0.0:
        if front > FRONT_CLEAR:
            turn_dir = 0.0
        else:
            HAL.setV(0.0)
            HAL.setW(W_TURN * turn_dir)
            return
    HAL.setV(V_FWD)
    HAL.setW(0.0)


particles = random_particles(N_INIT)
w = np.full(N_INIT, 1.0 / N_INIT)
show(particles, w)
prev_odom = None
lost_count = 0
conv_count = 0
est = (0.0, 0.0, 0.0)
it = 0

while True:
    Frequency.tick(IDEAL_RATE)
    scan = real_laser()

    o = HAL.getOdom()
    cur_odom = (o.x, o.y, o.yaw)
    drive(scan)

    if prev_odom is None:
        prev_odom = cur_odom
        continue

    trans = math.hypot(cur_odom[0] - prev_odom[0], cur_odom[1] - prev_odom[1])
    rot = abs(wrap(cur_odom[2] - prev_odom[2]))
    if trans < MIN_TRANS and rot < MIN_ROT:
        WebGUI.showPosition(*est) #sin moverse no tiene sentido actualizar
        continue

    #movimiento
    particles = motion_update(particles, prev_odom, cur_odom)
    prev_odom = cur_odom

    #observación láser
    t0 = time.time()
    loglik = log_likelihood(particles, scan)
    best_avg = loglik.max() / N_BEAMS
    
    lw = TEMPER * loglik
    w = np.exp(lw - lw.max())
    w /= w.sum()

    #estimación
    est = estimate_pose(particles, w)
    mass = converged_mass(particles, w, est)

    #degenerada?
    conv_count = conv_count + 1 if (mass > 0.9 and best_avg > LOST_AVG_LOGLIK) else 0
    lost_count = lost_count + 1 if best_avg < LOST_AVG_LOGLIK else 0
    if lost_count >= LOST_ITERS:
        particles = random_particles(N_MAX)
        w = np.full(N_MAX, 1.0 / N_MAX)
        lost_count = 0
    else:
        if conv_count > 15: #sólo encoge tras confirmarlo varias iteraciones
            n_new = max(N_MIN, int(0.9 * len(particles)))
        else:
            n_new = N_MAX
        particles = roulette(particles, w, n_new)
        k = int(N_RANDOM_FRAC * n_new)
        if k > 0 and conv_count <= 15: #inyección de partículas aleatorias
            particles[:k] = random_particles(k)
        w = np.full(len(particles), 1.0 / len(particles))

    show(particles, w)
    WebGUI.showPosition(*est)
