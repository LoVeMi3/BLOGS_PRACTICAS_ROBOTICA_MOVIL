import WebGUI
import HAL
import Frequency

import math
import numpy as np
import time
from collections import deque
import heapq

IDEAL_RATE = 50

V_STRAIGHT = 5.0 # velocidad lineal máxima
V_TURN = 3.0
W_MAX = 3.0

#y es row, x es col
#y es HEIGHT, x es WIDTH
HEIGHT = 970
WIDTH = 1500
#el (0,0) del mundo cae en el centro de la matriz
grid = np.zeros((HEIGHT, WIDTH)) #0 = log-odds, de p = 0.5

D_INFLUENCE = 0.85
D_MIN = 0.05
KONST_REACH = 4.0;
CLEAR_RANGE = 3 #alcance de borrado para rayos sin punch

SEED_W = 0.8 #rad/s, giro inicial de 360º
REPLAN_PERIOD = 5.0 #s, cada cuánto replanificas aunque no haga falta
WP_TOL = 0.3 #m, distancia a la que das un waypoint por alcanzado
STUCK_TIME = 4.0 #s, ventana para detectar atasco
STUCK_DIST = 0.15 #m, si en STUCK_TIME te moviste menos, estás atascado
FRONT_STOP = 0.35 #m, distancia frontal de parada
ANG_BIG = 0.8 #rad, si el error de rumbo es mayor, giras en el sitio

KP_W = 0.5 #ir ajustando
K_LAT = 0.5 #ir ajustando

L_MAX = 5.0
BLANK = 0.4
L_BLANK = math.log(BLANK/ (1.0 - BLANK)) #log(p / (1.0 - p)
TAKEN = 0.7
L_TAKEN = math.log(TAKEN/ (1.0 - TAKEN))
#SUS = 0.5 #prior

#1 obs. libre (-0.405) no basta; 2 (-0.81) sí, con margen
T_FREE = 0.6
#1 impacto (0.847) no basta; 2 (1.69) sí
T_OCC = 1.5 #1.2
FREE, UNKNOWN, OCCUPIED = -1, 0, 1

NUM_LASER_VALUES = 360

#logaritmo de ratio de probabilidad - regla de bayes
#exploración - llevar a cuenta por los puntos que ya he pasado:
# estén ocupados o libres, la exploración busca zonas por las que no ha pasado

def world_to_cell(x, y):
    mx, my, non_yaw = WebGUI.poseToMap(x, y, 0)
    return int(round(my)), int(round(mx)) #fila, columna

def cell_to_world(row, col):
    mx, my = WebGUI.mapToPose(col, row, 0)
    return my, mx

# --- FUNCIONES AUXILIARES PARA CALCULAR LA PLANIFICACIÓN ---

ROBOT_RADIUS = 0.3 #m, radio del robot + algo de margen
r0, c0 = world_to_cell(0.0, 0.0)
r1, c1 = world_to_cell(1.0, 0.0)
CELLS_PER_M = math.hypot(r1 - r0, c1 - c0)
R_ROBOT = max(1, math.ceil(ROBOT_RADIUS * CELLS_PER_M))
BLACKLIST_RADIUS = 0.5 #m

MIN_FRONTIER = max(3, int(0.3 * CELLS_PER_M)) #frontera mínima ≈ 0.3 m
R_SAFE = max(1, math.ceil(0.4 * CELLS_PER_M)) #zona "incómoda" junto a paredes
SAFE_COST = 3.0
MARGIN = R_ROBOT + R_SAFE + 3
MOVES = [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]
MAX_SKIP = 40.0

def norm_angle(a):
    return math.atan2(math.sin(a), math.cos(a))

def sector_min(laser, i0, i1):
    #mínimo de las lecturas válidas entre los índices i0..i1
    vals = [d for d in laser.values[i0:i1 + 1] if d is not None and math.isfinite(d) and d > 0]
    return min(vals) if vals else KONST_REACH

# FUNCIONES PARA CALCULAR LAS FRONTERAS 
bb = [HEIGHT, -1, WIDTH, -1]# rmin, rmax, cmin, cmax
#caja de celdas observadas, se actualiza en update_map
def bb_update(r, c):
    r = min(max(r, 0), HEIGHT - 1)
    c = min(max(c, 0), WIDTH - 1)
    if r < bb[0]: bb[0] = r
    if r > bb[1]: bb[1] = r
    if c < bb[2]: bb[2] = c
    if c > bb[3]: bb[3] = c

def frontier_mask(mat):
    free = (mat == FREE)
    unk = (mat == UNKNOWN)
    nb = np.zeros_like(unk)
    nb[1:, :]  |= unk[:-1, :]
    nb[:-1, :] |= unk[1:, :]
    nb[:, 1:]  |= unk[:, :-1]
    nb[:, :-1] |= unk[:, 1:]
    return free & nb

def frontier_cluster(seed, fmask):
    cluster, seen, stack = [seed], {seed}, [seed]
    while stack:
        r, c = stack.pop()
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                n = (r + dr, c + dc)
                if (n not in seen and 0 <= n[0] < HEIGHT and 0 <= n[1] < WIDTH
                        and fmask[n]):
                    seen.add(n); cluster.append(n); stack.append(n)
    return cluster

def blacklist_mask(blacklist):
    mat = np.zeros((HEIGHT, WIDTH), dtype=bool)
    rad = int(math.ceil(BLACKLIST_RADIUS * CELLS_PER_M))
    for bx, by in blacklist:
        r, c = world_to_cell(bx, by)
        mat[max(0, r - rad):r + rad + 1, max(0, c - rad):c + rad + 1] = True
    return mat

# FUNCIONES PARA CALCULAR EL VALOR DE CADA CELDA
#marcar como no transitable toda celda a menos que el radio del robot 
# de una celda OCCUPIED
#engordamos la velda ocupada
def inflate(mask, r):
    out = mask.copy()
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy <= r * r: #disco de radio r
                out |= np.roll(np.roll(mask, dy, axis=0), dx, axis=1)
    return out

def nearest_free(transitable, start, max_r=15):
    r0, c0 = start
    best, best_d = None, 1e9
    for r in range(max(0, r0 - max_r), min(HEIGHT, r0 + max_r + 1)):
        for c in range(max(0, c0 - max_r), min(WIDTH, c0 + max_r + 1)):
            if transitable[r, c]:
                d = (r - r0) ** 2 + (c - c0) ** 2
                if d < best_d:
                    best, best_d = (r, c), d
    return best

def classify(grid):
    matrix = np.full(grid.shape, UNKNOWN, dtype=np.int8)
    matrix[grid < -T_FREE] = FREE
    matrix[grid > T_OCC] = OCCUPIED
    return matrix

def repulsion(laser):
    rx = 0
    ry = 0
    #Distancia válida del láser (inf si es 0, NaN o inf).
    for i, d in enumerate(laser.values[:NUM_LASER_VALUES]):
        if d is None or math.isnan(d) or math.isinf(d) or d <= 0.0 or d >= D_INFLUENCE:
            continue
        d = max(d, D_MIN)
        ang = math.radians(i)
        ox = d * math.sin(ang)
        oy = -d * math.cos(ang)
        
        mag = D_INFLUENCE * (((1.0 / d) - (1.0 / D_INFLUENCE)) / (d * d))
        rx += mag * (-ox / d)
        ry += mag * (-oy / d)
    
    return rx / NUM_LASER_VALUES, ry / NUM_LASER_VALUES

#teorema de bresenham para calcular las celdas libres que hay entre
# el punto que estamos y al que nos dirigimos
def get_line_dir(origin, end):
    x0, y0 = origin #col, fila
    x1, y1 = end

    steep = abs(y1 - y0) > abs(x1 - x0)
    if steep:
        x0, y0 = y0, x0
        x1, y1 = y1, x1

    swapped = x0 > x1
    if swapped:
        x0, x1 = x1, x0
        y0, y1 = y1, y0

    dx = x1 - x0
    dy = abs(y1 - y0)
    error = dx // 2
    ystep = 1 if y0 < y1 else -1

    y = y0
    points = []
    for x in range(x0, x1 + 1):
        points.append((y, x) if steep else (x, y))
        error -= dy
        if error < 0:
            y += ystep
            error += dx

    if swapped:
        points.reverse()
    return points

def line_free(a, b, transitable):
    for c, r in get_line_dir((a[1], a[0]), (b[1], b[0])): #devuelve (col, row)
        if not transitable[r, c]:
            return False
    return True

#waypoints para cada esquina porque me atraviesa las paredes si no
def make_cells_wp(path, step):
    waypoints = [path[0]]
    i = 0
    while i < len(path) - 1:
        j = min(len(path) - 1, i + MAX_SKIP)
        while j > i + 1 and not line_free(path[i], path[j], transitable):
            j = -i
        waypoints.append(path[j])
        i = j
    return waypoints

# FUNCIONES PARA EL MAPEO Y LA PLANIFICACIÓN

def add_log(r, c, v):
    if 0 <= r < HEIGHT and 0 <= c < WIDTH:
        grid[r, c] = max(-L_MAX, min(L_MAX, grid[r, c] + v))

def update_map(pose, laser):
    row, col = world_to_cell(pose.x, pose.y)
    if not (0 <= row < HEIGHT and 0 <= col < WIDTH):
        return False
    
    bb_update(row, col)

    for i in range(NUM_LASER_VALUES):
        r = laser.values[i]
        if r is not None and r <= 0:
            continue
        punch = r is not None and math.isfinite(r) and r < KONST_REACH
        if not punch:
            r = CLEAR_RANGE
        
        ang = pose.yaw + math.radians(i) - math.pi/2
        target_x = pose.x + r * math.cos(ang)
        target_y = pose.y + r * math.sin(ang)
        target_row, target_col = world_to_cell(target_x, target_y)
    
        bb_update(target_row, target_col)

        points = get_line_dir((col, row), (target_col, target_row))
        free_pts = points[:-1] if hit else points
        for px, py in free_pts:
            add_log(py. px, L_BLANK)
        if hit:
            px, py = points[-1]
            add_log(py, px, L_TAKEN)
    
    return True

def plan(pose, blacklist):
    if bb[1] < 0:
        return "no_path", None
    r0, r1 = max(0, bb[0] - MARGIN), min(HEIGHT, bb[1] + MARGIN + 1)
    c0, c1 = max(0, bb[2] - MARGIN), min(WIDTH, bb[3] + MARGIN + 1)
    sub = (slice(r0, r1), slice(c0, c1))

    matrix = np.full((HEIGHT, WIDTH), UNKNOWN, dtype=np.int8)
    matrix[sub] = classify(grid[sub])
    occ = (matrix[sub] == OCCUPIED)

    inflated = np.zeros((HEIGHT, WIDTH), dtype=bool)
    near = np.zeros((HEIGHT, WIDTH), dtype=bool)
    inflated[sub] = inflate(occ, R_ROBOT)
    near[sub] = inflate(occ, R_ROBOT + R_SAFE)
    transitable = (matrix == FREE) & ~inflated

    fmask = np.zeros((HEIGHT, WIDTH), dtype=bool)
    fmask[sub] = frontier_mask(matrix[sub])
    fmask &= ~blacklist_mask(blacklist)

    start = world_to_cell(pose.x, pose.y)
    if not (0 <= start[0] < HEIGHT and 0 <= start[1] < WIDTH):
        return "no_path", None
    start_moved = False
    if not transitable[start]:
        start = nearest_free(transitable, start)
        if start is None:
            return "no_path", None
        start_moved = True
    
    dist = {start: 0.0}
    parent = {start: None}
    heap = [(0.0, start)]
    closed, small = set(), set()
    target = None

    while heap:
        d, cell = heapq.heappop(heap)
        if cell in closed:
            continue
        closed.add(cell)

        if fmask[cell] and cell not in small:
            cluster = frontier_cluster(cell, fmask)
            if len(cluster) >= MIN_FRONTIER:
                cr = sum(p[0] for p in cluster) / len(cluster)
                cc = sum(p[1] for p in cluster) / len(cluster)
                cands = [p for p in cluster if p in parent] #alcanzables
                target = min(cands, key=lambda p: (p[0]-cr)**2 + (p[1]-cc)**2)
                break
            small.update(cluster)
        r, c = cell
        for dr, dc in MOVES:
            n = (r + dr, c + dc)
            if (0 <= n[0] < HEIGHT and 0 <= n[1] < WIDTH
                and transitable[n]):
                step = 1.414 if (dr and dc) else 1.0
                nd = d + step * (1.0 + SAFE_COST * near[n])
                if nd < dist.get(n, 1e18):
                    dist[n] = nd
                    parent[n] = cell
                    heapq.heappush(heap, (nd, n))
    
    if target is None:
        return ("done" if int(fmask.sum()) < MIN_FRONTIER else "no_path"), None

    path = []
    node = target
    while node is not None:
        path.append(node)
        node = parent[node]
    path.reverse()

    waypoints = [cell_to_world(r, c) for (r, c) in make_cells_wp(path, transitable)]
    if start_moved:
        # primer tramo parte de la posición real
        waypoints.insert(0, (pose.x, pose.y))
    return "ok", (waypoints, cell_to_world(*target))

def show_map():
    m = classify(grid)
    img = np.full(grid.shape, 127, dtype=np.uint8)
    img[m == FREE] = 255
    img[m == OCCUPIED] = 0

    if wps:
        for wx, wy in wps:
            r, c = world_to_cell(wx, wy)
            img[max(0, r - 1):r + 2, max(0, c - 1):c + 2] = 90
    if tgt:
        r, c = world_to_cell(*tgt)
        img[max(0, r - 4):r + 5, max(0, c - 4):c + 5] = 200
    if pose:
        r, c = world_to_cell(pose.x, pose.y)
        img[max(0, r - 3):r + 4, max(0, c - 3):c + 4] = 40
    
    WebGUI.setUserMap(img)

# ---------- estado ----------
SEED, EXPLORING, FIN = 0, 1, 2
state = SEED
seed_rot = 0.0
last_yaw = None

waypoints = []
wp_idx = 0
target = None
blacklist = []
need_replan = True
last_plan_t = 0.0
no_target = 0

stuck_ref = None
stuck_t = 0.0
tick = 0

while True:
    Frequency.tick(IDEAL_RATE)

    pose = HAL.getPose3d()
    laser = HAL.getLaserData()
    if laser is None or len(laser.values) < NUM_LASER_VALUES:
        continue
    now = time.time()
    
    if tick % 5 == 0 and not update_map(pose, laser): #~10 Hz
        print("Robot fuera del mapa")
        HAL.setV(0.0); HAL.setW(0.0)
        state = FIN
    if tick % IDEAL_RATE == 0: #1 segundo
        show_map()
    tick += 1

    #girar 360 grados para limpiar la zona de origen
    if state == SEED:
        if last_yaw is None:
            last_yaw = pose.yaw
        seed_rot += abs(norm_angle(pose.yaw - last_yaw))
        last_yaw = pose.yaw
        HAL.setV(0.0)
        HAL.setW(SEED_W)
        if seed_rot >= 2 * math.pi:
            state = EXPLORING
            need_replan = True
            stuck_ref = None
            stuck_t = 0.0
        continue
    if state == FIN:
        HAL.setV(0.0)
        HAL.setW(0.0)
        continue
    #state == EXPLORING
    if not need_replan and now - last_plan_t > REPLAN_PERIOD:
        need_replan = True
        stuck_ref = None
        stuck_t = 0.0
    
    if need_replan:
        HAL.setV(0.0)
        HAL.setW(0.0)
        update_map(pose, laser)
        result = plan(pose, blacklist)
        last_plan_t = time.time()
        need_replan = False

        if result is None:
            no_target += 1
            waypoints = []
            target = None
            if no_target >= 3:
                state = FIN
                show_map()
                continue
            last_plan_t = last_plan_t - REPLAN_PERIOD + 1.5 #reintento en 1.5 s
        else:
            wps, tgt = result #waypoints, target
            if len(wps) < 2: #ya estamos en la frontera
                blacklist.append(tgt)
                need_replan = True
                stuck_ref = None
                stuck_t = 0.0
                continue
            no_target = 0
            waypoints = wps
            target = tgt
            wp_idx = 1
            stuck_ref = (pose.x, pose.y)
            stuck_t = last_plan_t
    
    #sin ruta: girar despacio mientras se reintenta
    if not waypoints:
        HAL.setV(0.0)
        HAL.setW(0.5)
        continue
    
    #waypoint alcanzado
    wx, wy = waypoints[wp_idx]
    dist = math.hypot(wx - pose.x, wy - pose.y)
    if dist < WP_TOL:
        wp_idx += 1
        if wp_idx >= len(waypoints): #objetivo alcanzado
            blacklist.append(target)
            waypoints = []
            need_replan = True
            stuck_ref = None
            stuck_t = 0.0
            HAL.setV(0.0)
            HAL.setW(0.0)
            continue
        wx, wy = waypoints[wp_idx]
    
    # atasco
    if now - stuck_t > STUCK_TIME:
        moved = math.hypot(pose.x - stuck_ref[0], pose.y - stuck_ref[1])
        if moved < STUCK_DIST:
            blacklist.append(target)
            waypoints = []
            need_replan = True
            stuck_ref = None
            stuck_t = 0.0
            continue
        stuck_ref = (pose.x, pose.y)
        stuck_t = now

    # controlador
    err = norm_angle(math.atan2(wy - pose.y, wx - pose.x) - pose.yaw)
    front = sector_min(laser, 70, 110)
    rx, ry = repulsion(laser)

    if front < FRONT_STOP: #seguridad local
        left = sector_min(laser, 120, 170)
        right = sector_min(laser, 10, 60)
        v = 0.0
        w = 0.8 if left >= right else -0.8
        if now - last_plan_t > 1.5:
            need_replan = True
            stuck_ref = None
            stuck_t = 0.0
    elif abs(err) > ANG_BIG: #girar en el sitio
        v = 0.0
        w = KP_W * err
    else: #avanzar corrigiendo rumbo
        v = V_STRAIGHT if abs(err) < 0.15 else V_TURN
        v *= max(0.0, 1.0 - abs(err) / ANG_BIG)
        if front < 0.8:
            v *= front / 0.8
        v = max(v, 0.2 * V_TURN)
        w = KP_W * err + K_LAT * ry

    w = max(-W_MAX, min(W_MAX, w))
    HAL.setV(v)
    HAL.setW(w)

