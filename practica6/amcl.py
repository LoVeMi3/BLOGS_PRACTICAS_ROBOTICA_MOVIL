"""
AMCL (Montecarlo adaptativo) con laser y odometria - Robotics Academy
Ejercicio: montecarlo_laser_loc  (API HAL + WebGUI, Python)

Componentes:
  1. Modelo de movimiento probabilistico (odometria incremental, rot1-trans-rot2).
  2. Modelo de observacion laser: ray casting sobre el mapa desde cada particula
     (laser teorico) comparado con el laser real (gaussiana + ruido uniforme).
  3. Remuestreo por el algoritmo de la RULETA.
  4. Numero de particulas ADAPTATIVO (KLD-sampling): pocas si esta localizado,
     muchas si esta perdido.
  5. Deteccion de degeneracion -> reinicio con particulas aleatorias en espacio libre.
  6. Estimacion de pose (x, y, yaw) en cada iteracion, dibujada en azul (WebGUI).

Todo el calculo es vectorizado con numpy (N particulas x K rayos).
La pose real (HAL.getPose3d) solo se usa para IMPRIMIR el error, y una vez al
inicio para comprobar la convencion de ejes del mapa; el filtro NO la utiliza.
"""
import math
import time
import traceback
import numpy as np
import functools
print = functools.partial(print, flush=True)
import HAL
import WebGUI
import Frequency

# ----------------------------------------------------------------------------
# PARAMETROS
# ----------------------------------------------------------------------------
MAP_URL = '/resources/exercises/montecarlo_laser_loc/images/mapgrannyannie.png'
FREE_THRESHOLD = 200        # gris > umbral => libre; el resto bloquea el rayo

N_MAX = 2000                # particulas cuando esta perdido
N_MIN = 100                 # particulas cuando esta bien localizado
N_INIT = N_MAX              # localizacion global: empieza con todas

N_BEAMS = 15                # rayos del laser usados (submuestreo de 180)
RAY_STEP = 0.05             # paso del ray casting (m)
DEFAULT_MAX_RANGE = 10.0

# Modelo de observacion
SIGMA_HIT = 0.40            # desviacion tipica del acierto (m)
Z_HIT, Z_RAND = 0.85, 0.15  # mezcla gaussiana + uniforme
TEMPER = 0.12               # "suaviza" el producto de rayos (evita sobreconfianza)

# Modelo de movimiento (Thrun, sample_motion_model_odometry)
A1, A2, A3, A4 = 0.05, 0.05, 0.03, 0.03
MIN_MOVE, MIN_TURN = 0.02, 0.02   # solo actualiza/remuestrea si el robot se movio

# KLD-sampling
KLD_EPS, KLD_Z = 0.05, 2.326          # error 0.05, confianza 99 %
BIN_XY, BIN_TH = 0.5, math.radians(10)

# Degeneracion
LOST_LOGP = math.log(0.12)  # log-prob media por rayo de la mejor particula
LOST_ITERS = 4              # iteraciones seguidas para declarar degeneracion
GOOD_LOGP = math.log(0.35) # ajuste 'bueno' del laser: solo entonces se permite reducir N
SHRINK = 0.7                # N puede bajar como mucho un 30 % por iteracion
RANDOM_FRACTION = 0.02      # particulas aleatorias inyectadas en cada remuestreo

MAX_SHOWN = 400             # maximo de particulas dibujadas por iteracion
WANDER = True               # el robot se mueve solo para poder localizarse
RATE_HZ = 10


# ----------------------------------------------------------------------------
# UTILIDADES
# ----------------------------------------------------------------------------
def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def circ_mean(angles, w=None):
    return math.atan2(np.average(np.sin(angles), weights=w),
                      np.average(np.cos(angles), weights=w))


class MapModel:
    """Mapa de ocupacion + transformacion afin mundo(Gazebo) <-> pixel."""

    def __init__(self):
        img = None
        for _ in range(50):
            try:
                img = WebGUI.getMap(MAP_URL)
            except Exception as e:
                print("[AMCL] getMap fallo:", e)
            if img is not None and np.asarray(img).ndim == 3:
                break
            time.sleep(0.2)
        if img is None:
            raise RuntimeError("No se pudo cargar el mapa: " + MAP_URL)
        print("[AMCL] mapa cargado, shape =", np.asarray(img).shape)
        arr = np.asarray(img).astype(float)
        gray = arr[:, :, :3].mean(axis=2)
        if gray.max() <= 1.5:                      # imagen en rango 0..1
            gray = gray * 255.0
        print("[AMCL] gris: min=%.1f max=%.1f media=%.1f"
              % (gray.min(), gray.max(), gray.mean()))
        thr = FREE_THRESHOLD
        if (gray > thr).mean() < 0.02:             # umbral fijo no sirve: Otsu
            hist, edges = np.histogram(gray, bins=256, range=(0, 256))
            p = hist / hist.sum()
            omega = np.cumsum(p)
            mu = np.cumsum(p * np.arange(256))
            sb = (mu[-1] * omega - mu) ** 2 / (omega * (1 - omega) + 1e-12)
            thr = float(np.argmax(sb))
            print("[AMCL] umbral automatico (Otsu) = %.0f" % thr)
        self.free = gray > thr                     # free[fila, columna]
        if arr.shape[2] == 4:                      # pixeles transparentes != libres
            self.free &= arr[:, :, 3] > 0
        print("[AMCL] celdas libres: %.1f %%" % (100.0 * self.free.mean()))
        if self.free.sum() == 0:
            raise RuntimeError("El mapa no tiene celdas libres; revisa umbral/formato")
        self.h, self.w = self.free.shape
        self._calibrate()

    @staticmethod
    def _xy(p):
        # poseToMap puede devolver lista/tupla/array/dict/objeto
        if isinstance(p, dict):
            return float(p['x']), float(p['y'])
        if hasattr(p, 'x') and hasattr(p, 'y'):
            return float(p.x), float(p.y)
        return float(p[0]), float(p[1])

    def _calibrate(self):
        # Se obtiene la afin  [col,fila] = M @ [x,y] + b  con 3 llamadas a poseToMap
        # (mucho mas barato que llamar a poseToMap por cada particula)
        o = self._xy(WebGUI.poseToMap(0.0, 0.0, 0.0))
        ex = self._xy(WebGUI.poseToMap(1.0, 0.0, 0.0))
        ey = self._xy(WebGUI.poseToMap(0.0, 1.0, 0.0))
        self.b = np.array(o)
        self.M = np.array([[ex[0] - o[0], ey[0] - o[0]],
                           [ex[1] - o[1], ey[1] - o[1]]])
        self.Minv = np.linalg.inv(self.M)
        self.res = 1.0 / math.sqrt(abs(np.linalg.det(self.M)))   # m / pixel

        # Comprobacion de convencion (col,fila) vs (fila,col) con la pose real
        t = HAL.getPose3d()
        c, r = self.world_to_pix(np.array([t.x]), np.array([t.y]))
        if not self.is_free(c, r)[0]:
            self.b = self.b[::-1].copy()
            self.M = self.M[::-1, :].copy()
            self.Minv = np.linalg.inv(self.M)
            print("[AMCL] poseToMap devuelve (fila,col): ejes intercambiados")
        free_px = np.argwhere(self.free)        # (fila, col)
        self.free_px = free_px
        print("[AMCL] mapa %dx%d, %.4f m/pixel" % (self.w, self.h, self.res))

    def world_to_pix(self, x, y):
        c = self.b[0] + self.M[0, 0] * x + self.M[0, 1] * y
        r = self.b[1] + self.M[1, 0] * x + self.M[1, 1] * y
        return c, r

    def pix_to_world(self, c, r):
        dc, dr = c - self.b[0], r - self.b[1]
        return (self.Minv[0, 0] * dc + self.Minv[0, 1] * dr,
                self.Minv[1, 0] * dc + self.Minv[1, 1] * dr)

    def is_free(self, c, r):
        ci, ri = np.floor(c).astype(int), np.floor(r).astype(int)
        ok = (ci >= 0) & (ci < self.w) & (ri >= 0) & (ri < self.h)
        out = np.zeros(ci.shape, dtype=bool)
        out[ok] = self.free[ri[ok], ci[ok]]
        return out

    def random_poses(self, n):
        idx = np.random.randint(0, len(self.free_px), n)
        r = self.free_px[idx, 0] + np.random.rand(n)
        c = self.free_px[idx, 1] + np.random.rand(n)
        x, y = self.pix_to_world(c, r)
        return np.column_stack([x, y, np.random.uniform(-np.pi, np.pi, n)])

    def raycast(self, poses, rel_angles, max_range):
        """Laser teorico: distancia a la primera celda no libre, para cada
        particula (N) y cada rayo (K). Devuelve matriz (N, K)."""
        N, K = len(poses), len(rel_angles)
        ang = poses[:, 2:3] + rel_angles[None, :]                  # (N,K)
        dx, dy = np.cos(ang) * RAY_STEP, np.sin(ang) * RAY_STEP
        dc = self.M[0, 0] * dx + self.M[0, 1] * dy                 # incr. pixel
        dr = self.M[1, 0] * dx + self.M[1, 1] * dy
        c0, r0 = self.world_to_pix(poses[:, 0], poses[:, 1])
        c = np.repeat(c0[:, None], K, axis=1)
        r = np.repeat(r0[:, None], K, axis=1)
        rng = np.full((N, K), max_range)
        active = np.ones((N, K), dtype=bool)
        for s in range(1, int(max_range / RAY_STEP) + 1):
            c += dc
            r += dr
            hit = active & ~self.is_free(c, r)
            rng[hit] = s * RAY_STEP
            active &= ~hit
            if not active.any():
                break
        return rng


# ----------------------------------------------------------------------------
# MODELOS PROBABILISTAS
# ----------------------------------------------------------------------------
def motion_update(parts, odom_prev, odom_now):
    """Modelo de movimiento: movimiento incremental de la odometria
    (rot1, trans, rot2) + ruido proporcional, aplicado a cada particula."""
    dx, dy = odom_now[0] - odom_prev[0], odom_now[1] - odom_prev[1]
    trans = math.hypot(dx, dy)
    rot1 = wrap(math.atan2(dy, dx) - odom_prev[2]) if trans > 0.01 else 0.0
    rot2 = wrap(odom_now[2] - odom_prev[2] - rot1)
    n = len(parts)
    r1 = rot1 - np.random.normal(0, math.sqrt(A1 * rot1**2 + A2 * trans**2) + 1e-3, n)
    t = trans - np.random.normal(0, math.sqrt(A3 * trans**2 + A4 * (rot1**2 + rot2**2)) + 1e-3, n)
    r2 = rot2 - np.random.normal(0, math.sqrt(A1 * rot2**2 + A2 * trans**2) + 1e-3, n)
    parts[:, 0] += t * np.cos(parts[:, 2] + r1)
    parts[:, 1] += t * np.sin(parts[:, 2] + r1)
    parts[:, 2] = wrap(parts[:, 2] + r1 + r2)
    return parts


def sensor_update(parts, mp, rel_angles, z, max_range):
    """Modelo de observacion laser: compara el laser real z (K) con el laser
    teorico de cada particula. Devuelve pesos normalizados y la mejor log-prob
    media por rayo (indicador de 'estoy perdido')."""
    z_exp = mp.raycast(parts, rel_angles, max_range)
    d = z_exp - z[None, :]
    p = (Z_HIT * np.exp(-0.5 * (d / SIGMA_HIT) ** 2) / (SIGMA_HIT * math.sqrt(2 * math.pi))
         + Z_RAND / max_range)
    logp = np.log(p).sum(axis=1)                              # (N,)
    c, r = mp.world_to_pix(parts[:, 0], parts[:, 1])
    logp[~mp.is_free(c, r)] = -1e9                            # dentro de pared
    best = logp.max() / len(z)
    w = np.exp(TEMPER * (logp - logp.max()))
    s = w.sum()
    return (w / s if s > 0 and np.isfinite(s) else None), best


def roulette(weights, n):
    """Algoritmo de la ruleta: sector acumulado + bola aleatoria."""
    wheel = np.cumsum(weights)
    wheel /= wheel[-1]
    idx = np.searchsorted(wheel, np.random.rand(n))
    return np.minimum(idx, len(weights) - 1)


def kld_size(parts):
    """Tamano de poblacion KLD (Fox): crece con el numero de bins (x,y,theta)
    ocupados => poblacion dispersa/perdida = muchas particulas."""
    bins = np.floor(np.column_stack([parts[:, 0] / BIN_XY, parts[:, 1] / BIN_XY,
                                     parts[:, 2] / BIN_TH])).astype(int)
    k = len(np.unique(bins, axis=0))
    if k <= 1:
        return N_MIN
    a = 2.0 / (9.0 * (k - 1))
    n = (k - 1) / (2 * KLD_EPS) * (1 - a + math.sqrt(a) * KLD_Z) ** 3
    return int(np.clip(n, N_MIN, N_MAX))


def estimate_pose(parts, ref):
    """Media de las particulas cercanas (1 m) a la de mayor peso; evita
    promediar modos distintos cuando la poblacion es multimodal."""
    near = np.hypot(parts[:, 0] - ref[0], parts[:, 1] - ref[1]) < 1.0
    sel = parts[near] if near.sum() >= 3 else parts
    return sel[:, 0].mean(), sel[:, 1].mean(), circ_mean(sel[:, 2])


# ----------------------------------------------------------------------------
# CODIGO SECUENCIAL
# ----------------------------------------------------------------------------
freq = Frequency
print("[AMCL] arrancando...")
HAL.setV(0.3)                 # el robot empieza a moverse ya, aunque la carga tarde
HAL.setW(0.0)
mp = MapModel()
print("[AMCL] mapa y calibracion listos")

# Geometria del laser: indice 0 = derecha del robot, 90 = frente
ld = HAL.getLaserData()
t0, last = time.time(), 0.0
while len(ld.values) == 0:
    if time.time() - last > 2.0:
        print("[AMCL] esperando datos del laser (%.0f s)... "
              "Comprueba que la simulacion NO esta en pausa (Gazebo debe marcar RTF > 0 %%)"
              % (time.time() - t0))
        last = time.time()
    time.sleep(0.1)
    ld = HAL.getLaserData()
print("[AMCL] laser: %d valores" % len(ld.values))
MAX_RANGE = float(getattr(ld, 'maxRange', DEFAULT_MAX_RANGE) or DEFAULT_MAX_RANGE)
beam_idx = np.linspace(0, 179, N_BEAMS).astype(int)
rel_angles = np.radians(beam_idx - 90)

# Localizacion global: poblacion inicial uniforme en el espacio libre
particles = mp.random_poses(N_INIT)
odom0 = HAL.getOdom()
odom_prev = (odom0.x, odom0.y, odom0.yaw)
est = (0.0, 0.0, 0.0)
lost_count = 0
first = True
it = 0
_s0 = particles[:MAX_SHOWN]
WebGUI.showParticles(np.column_stack([_s0, np.full(len(_s0), 1.0 / len(particles))]).tolist())
WebGUI.showPosition(0.0, 0.0, 0.0)
print("[AMCL] entrando en el bucle")


_w = {'state': 'forward', 't_state': time.time(), 'dir': 1.0,
      'ref_t': time.time(), 'ref_xy': None}


def _set_state(st, d=None):
    _w['state'] = st
    _w['t_state'] = time.time()
    if d is not None:
        _w['dir'] = d


def wander():
    """Exploracion reactiva con memoria: avanzar -> girar comprometido ->
    escapar (marcha atras + giro) si detecta que no progresa."""
    raw = np.array(HAL.getLaserData().values, dtype=float)
    if len(raw) < 180:
        return
    a = np.nan_to_num(raw, nan=MAX_RANGE, posinf=MAX_RANGE)
    a[a < 0.05] = MAX_RANGE                      # lecturas invalidas/0
    a = np.clip(a, 0, MAX_RANGE)
    front = a[70:111].min()
    left = a[110:165].min()                      # indice alto = izquierda
    right = a[15:70].min()
    now = time.time()
    odom = HAL.getOdom()
    xy = (odom.x, odom.y)

    # Deteccion de atasco: cada 3 s comprueba que ha avanzado algo
    if _w['ref_xy'] is None:
        _w['ref_xy'], _w['ref_t'] = xy, now
    elif now - _w['ref_t'] > 3.0:
        moved = math.hypot(xy[0] - _w['ref_xy'][0], xy[1] - _w['ref_xy'][1])
        if moved < 0.08 and _w['state'] != 'escape':
            _set_state('escape', 1.0 if np.random.rand() < 0.5 else -1.0)
        _w['ref_xy'], _w['ref_t'] = xy, now

    st, dt = _w['state'], now - _w['t_state']
    if st == 'escape':
        if dt < 1.2:
            HAL.setV(-0.2); HAL.setW(0.0)       # marcha atras
        elif dt < 2.8:
            HAL.setV(0.0); HAL.setW(1.0 * _w['dir'])
        else:
            _set_state('forward')
    elif st == 'turn':
        HAL.setV(0.0); HAL.setW(0.9 * _w['dir'])
        if front > 1.2:                          # histeresis: gira hasta ver hueco
            _set_state('forward')
        elif dt > 6.0:
            _set_state('escape', -_w['dir'])
    else:  # forward
        if front < 0.6:
            d = 1.0 if a[110:180].mean() > a[0:70].mean() else -1.0
            _set_state('turn', d)
            HAL.setV(0.0); HAL.setW(0.9 * d)
        else:
            # velocidad proporcional al hueco y repulsion de paredes laterales
            HAL.setV(float(np.clip(0.15 + 0.2 * (front - 0.6), 0.15, 0.35)))
            w = 0.6 * (min(left, 1.5) - min(right, 1.5))
            HAL.setW(float(np.clip(w, -0.6, 0.6)))


# ----------------------------------------------------------------------------
# CODIGO ITERATIVO
# ----------------------------------------------------------------------------
while True:
    try:
        if WANDER:
            wander()

        odom = HAL.getOdom()
        odom_now = (odom.x, odom.y, odom.yaw)
        moved = (math.hypot(odom_now[0] - odom_prev[0], odom_now[1] - odom_prev[1]) > MIN_MOVE
                 or abs(wrap(odom_now[2] - odom_prev[2])) > MIN_TURN)

        laser = HAL.getLaserData()
        if len(laser.values) > 0 and (moved or first or lost_count > 0):
            raw = np.array(laser.values, dtype=float)
            z = np.clip(np.nan_to_num(raw, nan=MAX_RANGE, posinf=MAX_RANGE), 0.0, MAX_RANGE)[beam_idx]

            # 1) Movimiento
            if moved:
                particles = motion_update(particles, odom_prev, odom_now)
                odom_prev = odom_now

            # 2) Observacion
            weights, best_logp = sensor_update(particles, mp, rel_angles, z, MAX_RANGE)

            # 3) Degeneracion -> reinicio aleatorio con poblacion maxima
            lost_count = lost_count + 1 if (weights is None or best_logp < LOST_LOGP) else 0
            if weights is None or lost_count >= LOST_ITERS:
                particles = mp.random_poses(N_MAX)
                weights = np.full(N_MAX, 1.0 / N_MAX)
                lost_count = 0
                print("[AMCL] poblacion degenerada: reinicio aleatorio (%d particulas)" % N_MAX)
                est = estimate_pose(particles, particles[0])
            else:
                ref = particles[np.argmax(weights)]

                # 4) Remuestreo (ruleta) con tamano adaptativo (KLD)
                n_cur = len(particles)
                new = particles[roulette(weights, n_cur)]
                n_target = kld_size(new)
            if best_logp < GOOD_LOGP:                  # ajuste pobre: no reducir
                n_target = max(n_target, n_cur)
            else:                                      # reducir gradualmente
                n_target = max(n_target, int(SHRINK * n_cur))
                if n_target < n_cur:
                    new = new[:n_target]
                elif n_target > n_cur:
                    extra = particles[roulette(weights, n_target - n_cur)]
                    new = np.vstack([new, extra])
                # Inyeccion de un pequeno porcentaje de particulas aleatorias
                n_rand = int(RANDOM_FRACTION * len(new))
                if n_rand > 0:
                    new[:n_rand] = mp.random_poses(n_rand)
                particles = new
                est = estimate_pose(particles, ref)

            first = False

        # 5) Visualizacion: particulas y pose estimada (azul; la real sale en rojo)
        n = len(particles)
        # (se envian como mucho MAX_SHOWN particulas para no saturar la interfaz)
        sel = particles if n <= MAX_SHOWN else particles[np.random.choice(n, MAX_SHOWN, replace=False)]
        WebGUI.showParticles(np.column_stack([sel, np.full(len(sel), 1.0 / n)]).tolist())
        WebGUI.showPosition(est[0], est[1], est[2])

        it += 1
        if it % 10 == 0:
            t = HAL.getPose3d()   # SOLO para mostrar el error, no se usa en el filtro
            print("it %4d | N=%4d | est=(%.2f, %.2f, %.1f deg) | err=%.2f m"
                  % (it, n, est[0], est[1], math.degrees(est[2]),
                     math.hypot(est[0] - t.x, est[1] - t.y)))

        freq.tick(RATE_HZ)
    except Exception:
        traceback.print_exc()
        time.sleep(0.5)

