#!/usr/bin/env python3
"""
pool_sim.py - тест позиціонування катера камерою з маркерами ArUco.

Режими:
  * Симуляція (за замовчуванням): ліве вікно "POOL" - віртуальний басейн на екрані
    з 4 кутовими маркерами і маркером-катером, який програма рухає сама (ground truth).
    Камера (телефон) дивиться на це вікно, програма знаходить катер і порівнює
    з тим, де вона його намалювала. Праве вікно "RESULTS" - траєкторії та похибка.
  * --real: справжній басейн. Вікна POOL немає, маркери 0-3 лежать у кутах басейну,
    маркер 10 - на катері. Програма лише відстежує катер і (за бажанням) шле координати по UDP.

Камера:
  --cam 0                               USB/вбудована камера або /dev/video0
  --cam /dev/video2                     віртуальна камера (scrcpy / DroidCam)
  --cam http://192.168.42.129:8080/video  телефон з IP Webcam (Wi-Fi або USB-модем)
  --cam fake                            без телефона: програма сама "знімає" екран під кутом

Клавіші: q/Esc - вихід, m - режим (step/smooth), t - траєкторія,
         space - пауза, r - скинути статистику, [ ] - компенсація затримки.

Координати: метри басейну, (0,0) - лівий нижній кут, X вправо, Y вгору.
Курс: градуси проти годинникової стрілки від осі X (90 = "вгору" по басейну).
"""
import argparse
import csv
import math
import os
import socket
import threading
import time
from collections import deque

import cv2
import numpy as np

ARUCO_DICT = cv2.aruco.DICT_4X4_50
CORNER_IDS = [0, 1, 2, 3]  # 0=(0,0) лівий нижній, 1=(W,0), 2=(W,H), 3=(0,H) лівий верхній
BOAT_ID = 10

GREEN = (60, 170, 60)
ORANGE = (0, 140, 255)
GRAY = (150, 150, 150)
BLACK = (20, 20, 20)


# --------------------------------------------------------------------------- utils
def parse_wh(text, cast=int):
    a, b = text.lower().split("x")
    return cast(a), cast(b)


def wrap_deg(a):
    return (a + 180.0) % 360.0 - 180.0


def diag_center(c):
    """Центр маркера як перетин діагоналей (точно навіть під перспективою)."""
    p0, p1, p2, p3 = [np.asarray(p, dtype=np.float64) for p in c]
    d1, d2 = p2 - p0, p3 - p1
    den = d1[0] * d2[1] - d1[1] * d2[0]
    if abs(den) < 1e-9:
        return c.mean(axis=0)
    t = ((p1[0] - p0[0]) * d2[1] - (p1[1] - p0[1]) * d2[0]) / den
    return p0 + t * d1


def make_marker(dictionary, marker_id, px):
    img = cv2.aruco.generateImageMarker(dictionary, marker_id, px)
    q = max(px // 6, 4)  # біла рамка (quiet zone) шириною в одну клітинку
    return cv2.copyMakeBorder(img, q, q, q, q, cv2.BORDER_CONSTANT, value=255)


# --------------------------------------------------------------------------- pool on screen
class PoolGeometry:
    def __init__(self, pool_w, pool_h, win_h, marker_px):
        self.W, self.H = pool_w, pool_h
        self.off = int(marker_px * 0.5 + marker_px / 6 + 8)
        self.scale = (win_h - 2 * self.off) / pool_h  # пікселів екрана на метр басейну
        self.win_h = win_h
        self.win_w = int(round(2 * self.off + pool_w * self.scale))

    def to_px(self, x, y):
        return self.off + x * self.scale, self.off + (self.H - y) * self.scale

    def to_m(self, px, py):
        return (px - self.off) / self.scale, self.H - (py - self.off) / self.scale


class PoolRenderer:
    def __init__(self, geom, dictionary, marker_px, boat_px):
        self.g = geom
        self.base = np.full((geom.win_h, geom.win_w), 255, np.uint8)
        # сітка через 1 м (світла, щоб не заважала детектору)
        for xm in range(0, int(geom.W) + 1):
            x, _ = geom.to_px(xm, 0)
            cv2.line(self.base, (int(x), geom.off), (int(x), geom.win_h - geom.off), 232, 1)
        for ym in range(0, int(geom.H) + 1):
            _, y = geom.to_px(0, ym)
            cv2.line(self.base, (geom.off, int(y)), (geom.win_w - geom.off, int(y)), 232, 1)
        x0, y0 = geom.to_px(0, geom.H)
        x1, y1 = geom.to_px(geom.W, 0)
        cv2.rectangle(self.base, (int(x0), int(y0)), (int(x1), int(y1)), 200, 1)

        # кутові маркери: світові координати беремо з фактично намальованих центрів
        self.corner_world = {}
        ideal = {0: (0, 0), 1: (geom.W, 0), 2: (geom.W, geom.H), 3: (0, geom.H)}
        for cid in CORNER_IDS:
            m = make_marker(dictionary, cid, marker_px)
            cx, cy = geom.to_px(*ideal[cid])
            ax, ay = self._paste(self.base, m, cx, cy, 0.0)
            self.corner_world[cid] = geom.to_m(ax, ay)

        self.boat = make_marker(dictionary, BOAT_ID, boat_px)
        half_diag = self.boat.shape[0] / math.sqrt(2)
        corner_half = (marker_px + 2 * max(marker_px // 6, 4)) / 2
        inset = (corner_half + half_diag + 6) / geom.scale
        self.area = (inset, inset, geom.W - inset, geom.H - inset)  # де може плавати катер

    @staticmethod
    def _paste(canvas, patch, cx, cy, angle_deg):
        """Вставляє повернутий маркер. Повертає фактичний центр (px)."""
        h, w = patch.shape
        d = int(math.ceil(math.hypot(w, h))) + 2
        M = cv2.getRotationMatrix2D(((w - 1) / 2, (h - 1) / 2), angle_deg, 1.0)
        M[0, 2] += (d - 1) / 2 - (w - 1) / 2
        M[1, 2] += (d - 1) / 2 - (h - 1) / 2
        rot = cv2.warpAffine(patch, M, (d, d), flags=cv2.INTER_LINEAR, borderValue=255)
        mask = cv2.warpAffine(np.full_like(patch, 255), M, (d, d), flags=cv2.INTER_NEAREST, borderValue=0)
        x0 = int(round(cx - (d - 1) / 2))
        y0 = int(round(cy - (d - 1) / 2))
        H, W = canvas.shape
        sx0, sy0 = max(0, -x0), max(0, -y0)
        sx1, sy1 = min(d, W - x0), min(d, H - y0)
        roi = canvas[y0 + sy0:y0 + sy1, x0 + sx0:x0 + sx1]
        m = mask[sy0:sy1, sx0:sx1] > 0
        roi[m] = rot[sy0:sy1, sx0:sx1][m]
        return x0 + (d - 1) / 2, y0 + (d - 1) / 2

    def render(self, x, y, heading):
        img = self.base.copy()
        cx, cy = self.g.to_px(x, y)
        # маркер "вгору" = курс 90 град; OpenCV: додатний кут = проти год. стрілки
        ax, ay = self._paste(img, self.boat, cx, cy, heading - 90.0)
        gx, gy = self.g.to_m(ax, ay)  # точна позиція після округлення до пікселя
        return img, gx, gy


# --------------------------------------------------------------------------- motion (ground truth)
class Motion:
    TRAJS = ["circle", "eight", "square"]

    def __init__(self, area, mode, traj, speed, hold, settle, grid):
        self.x0, self.y0, self.x1, self.y1 = area
        self.mode, self.traj = mode, traj
        self.speed, self.hold, self.settle, self.grid = speed, hold, settle, grid
        self.reset()

    def reset(self):
        self.t0 = time.time()
        self.paused_at = None
        self.pause_total = 0.0
        self._build_path()
        self._build_points()

    def toggle_pause(self):
        if self.paused_at is None:
            self.paused_at = time.time()
        else:
            self.pause_total += time.time() - self.paused_at
            self.paused_at = None

    def _elapsed(self, now):
        ref = self.paused_at if self.paused_at is not None else now
        return ref - self.t0 - self.pause_total

    def _shape(self, u):
        cx, cy = (self.x0 + self.x1) / 2, (self.y0 + self.y1) / 2
        rx, ry = (self.x1 - self.x0) / 2 * 0.9, (self.y1 - self.y0) / 2 * 0.9
        a = 2 * math.pi * u
        if self.traj == "circle":
            r = min(rx, ry)
            return cx + r * math.cos(a), cy + r * math.sin(a)
        if self.traj == "eight":
            return cx + rx * math.sin(a), cy + ry * math.sin(2 * a)
        # square
        s = (u * 4) % 4
        k, f = int(s), s - int(s)
        pts = [(-1, -1), (1, -1), (1, 1), (-1, 1), (-1, -1)]
        (ax, ay), (bx, by) = pts[k], pts[k + 1]
        return cx + rx * (ax + (bx - ax) * f), cy + ry * (ay + (by - ay) * f)

    def _build_path(self):
        us = np.linspace(0, 1, 4001)
        pts = np.array([self._shape(u) for u in us])
        seg = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
        self.path = pts
        self.cum = np.concatenate([[0], np.cumsum(seg)])
        self.length = self.cum[-1]

    def _build_points(self):
        n = max(2, self.grid)
        xs = np.linspace(self.x0, self.x1, n)
        ys = np.linspace(self.y0, self.y1, n)
        pts = []
        for j, y in enumerate(ys):  # "змійкою"
            row = xs if j % 2 == 0 else xs[::-1]
            pts += [(float(x), float(y)) for x in row]
        headings = [0, 45, 90, 135, 180, -135, -90, -45]
        self.points = [(x, y, headings[i % len(headings)]) for i, (x, y) in enumerate(pts)]

    def state(self, now):
        """(x, y, heading, settled, label)"""
        t = self._elapsed(now)
        if self.mode == "step":
            i = int(t // self.hold)
            x, y, hd = self.points[i % len(self.points)]
            settled = (t - i * self.hold) >= self.settle
            return x, y, hd, settled, f"point {i % len(self.points) + 1}/{len(self.points)}"
        s = (self.speed * t) % self.length
        k = int(np.searchsorted(self.cum, s, side="right") - 1)
        k = min(max(k, 0), len(self.path) - 2)
        f = (s - self.cum[k]) / max(self.cum[k + 1] - self.cum[k], 1e-12)
        p = self.path[k] + f * (self.path[k + 1] - self.path[k])
        d = self.path[k + 1] - self.path[k]
        hd = math.degrees(math.atan2(d[1], d[0]))
        return float(p[0]), float(p[1]), hd, True, f"{self.traj} {self.speed:.2f} m/s"


# --------------------------------------------------------------------------- cameras
class Camera:
    """Читає кадри в окремому потоці і тримає лише найсвіжіший (без накопичення затримки)."""

    def __init__(self, src, res):
        src = int(src) if str(src).isdigit() else src
        self.cap = cv2.VideoCapture(src)
        if not self.cap.isOpened():
            raise SystemExit(f"Не вдалося відкрити камеру: {src}")
        if res:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, res[0])
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, res[1])
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.lock = threading.Lock()
        self.frame, self.t, self.fid = None, 0.0, 0
        self.running = True
        threading.Thread(target=self._loop, daemon=True).start()

    def _loop(self):
        while self.running:
            ok, f = self.cap.read()
            if not ok:
                time.sleep(0.01)
                continue
            with self.lock:
                self.frame, self.t, self.fid = f, time.time(), self.fid + 1

    def latest(self):
        with self.lock:
            return self.frame, self.t, self.fid

    def stop(self):
        self.running = False
        self.cap.release()


class SnapshotCamera:
    """Телефон з IP Webcam через http://IP:8080/shot.jpg: щоразу просимо один свіжий знімок.
    На відміну від потоку /video, кадри ніде не накопичуються, тож затримка не наростає."""

    def __init__(self, url):
        from urllib.parse import urlsplit
        u = urlsplit(url)
        self.host, self.port = u.hostname, u.port or 80
        self.path = u.path + (f"?{u.query}" if u.query else "")
        self.conn = None
        self.lock = threading.Lock()
        self.frame, self.t, self.fid = None, 0.0, 0
        self.running = True
        img = self._get()  # перевіряємо одразу, щоб помилка була зрозумілою
        if img is None:
            raise SystemExit(f"Не вдалося отримати знімок: {url}")
        threading.Thread(target=self._loop, daemon=True).start()

    def _get(self):
        import http.client
        try:
            if self.conn is None:
                self.conn = http.client.HTTPConnection(self.host, self.port, timeout=3)
            self.conn.request("GET", self.path)  # з'єднання перевикористовується (keep-alive)
            resp = self.conn.getresponse()
            data = resp.read()
            if resp.status != 200:
                return None
            return cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        except (OSError, http.client.HTTPException):
            if self.conn is not None:
                self.conn.close()
            self.conn = None
            return None

    def _loop(self):
        while self.running:
            t_req = time.time()  # знімок зроблено не раніше за мить запиту
            img = self._get()
            if img is None:
                time.sleep(0.05)
                continue
            with self.lock:
                self.frame, self.t, self.fid = img, t_req, self.fid + 1

    def latest(self):
        with self.lock:
            return self.frame, self.t, self.fid

    def stop(self):
        self.running = False


class FakeCamera:
    """Імітація телефона: бере вікно POOL, "знімає" його під кутом із затримкою і шумом."""

    def __init__(self, lag, res=(1280, 720)):
        self.lag, self.res = lag, res
        self.buf = deque(maxlen=240)
        self.fid, self.last_src = 0, None
        self.Hm = None
        self.rng = np.random.default_rng(1)

    def feed(self, img, t):
        self.buf.append((t, img))
        if self.Hm is None:
            h, w = img.shape
            W, H = self.res
            src = np.float32([[0, 0], [w, 0], [w, h], [0, h]])
            dst = np.float32([[0.22 * W, 0.08 * H], [0.80 * W, 0.12 * H],
                              [0.77 * W, 0.94 * H], [0.25 * W, 0.90 * H]])
            self.Hm = cv2.getPerspectiveTransform(src, dst)

    def latest(self):
        now = time.time()
        pick = None
        for t, img in self.buf:
            if t <= now - self.lag:
                pick = (t, img)
        if pick is None:
            return None, 0.0, self.fid
        if pick[0] != self.last_src:
            self.last_src = pick[0]
            self.fid += 1
            g = cv2.warpPerspective(pick[1], self.Hm, self.res, borderValue=90)
            g = cv2.GaussianBlur(g, (3, 3), 0)
            noise = self.rng.normal(0, 4, g.shape)
            g = np.clip(g.astype(np.float32) * 0.85 + 20 + noise, 0, 255).astype(np.uint8)
            self.frame = cv2.cvtColor(g, cv2.COLOR_GRAY2BGR)
            self.t = now
        return self.frame, self.t, self.fid

    def stop(self):
        pass


# --------------------------------------------------------------------------- tracking
class Tracker:
    JUMP_PX = 15.0  # зсув кутового маркера, який вважаємо рухом камери (а не шумом)

    def __init__(self, corner_world, ema=0.3, max_age=0.3):
        dictionary = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.det = cv2.aruco.ArucoDetector(dictionary, params)
        self.world = corner_world
        self.cam_pts = {}     # id -> згладжене положення центру кута в кадрі (px)
        self.cam_t = {}       # id -> час кадру, коли кут востаннє був видимий
        self.ema = ema
        self.max_age = max_age  # старші за це кути не використовуються для гомографії
        self.H = None
        self.H_ok = False     # чи H порахована з актуальних кутів (інакше вимір пропускається)
        self.max_corner_age = float("inf")
        self.px_per_m = 0.0

    def process(self, frame, t=None):
        if t is None:
            t = time.time()
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        corners, ids, _ = self.det.detectMarkers(gray)
        found = {}
        if ids is not None:
            for c, i in zip(corners, ids.flatten()):
                c = c.reshape(4, 2).astype(np.float64)
                # якщо той самий маркер видно двічі (напр., камера бачить мініатюру у вікні RESULTS),
                # беремо найбільший - справжній
                if int(i) in found and cv2.contourArea(found[int(i)].astype(np.float32)) >= \
                        cv2.contourArea(c.astype(np.float32)):
                    continue
                found[int(i)] = c
        seen = 0
        camera_moved = False
        for cid in CORNER_IDS:
            if cid in found:
                seen += 1
                p = diag_center(found[cid])
                old = self.cam_pts.get(cid)
                # згладжування нерухомих кутів; при різкому зсуві камери - одразу нове значення
                if old is None or np.hypot(*(p - old)) > self.JUMP_PX:
                    camera_moved = camera_moved or old is not None
                    self.cam_pts[cid] = p
                else:
                    self.cam_pts[cid] = old + self.ema * (p - old)
                self.cam_t[cid] = t
        if camera_moved:
            # камера зрушила: старі положення кутів, яких зараз не видно, вже неправильні
            for cid in CORNER_IDS:
                if cid not in found:
                    self.cam_t.pop(cid, None)
        ages = [t - self.cam_t[c] if c in self.cam_t else float("inf") for c in CORNER_IDS]
        self.max_corner_age = max(ages)
        # гомографію рахуємо лише з кутів, побачених у цьому кадрі або щойно (<= max_age);
        # інакше вимір пропускаємо, а не беремо перекошену H зі старих кутів
        self.H_ok = self.max_corner_age <= self.max_age
        if self.H_ok:
            src = np.float32([self.cam_pts[c] for c in CORNER_IDS])
            dst = np.float32([self.world[c] for c in CORNER_IDS])
            self.H = cv2.getPerspectiveTransform(src, dst)
            w_cam = np.hypot(*(self.cam_pts[1] - self.cam_pts[0]))
            w_m = np.hypot(*(np.subtract(self.world[1], self.world[0])))
            self.px_per_m = w_cam / max(w_m, 1e-9)
        boat = None
        if self.H_ok and BOAT_ID in found:
            pts = cv2.perspectiveTransform(found[BOAT_ID].reshape(-1, 1, 2), self.H.astype(np.float64)).reshape(4, 2)
            c = pts.mean(axis=0)  # у площині басейну маркер - справжній квадрат
            fwd = (pts[0] + pts[1]) / 2 - (pts[3] + pts[2]) / 2
            boat = (float(c[0]), float(c[1]), math.degrees(math.atan2(fwd[1], fwd[0])))
        return boat, found, seen


# --------------------------------------------------------------------------- stats & ground-truth history
class Stats:
    def __init__(self):
        self.reset()

    def reset(self):
        self.err, self.herr = [], []

    def add(self, e_cm, h_deg):
        self.err.append(e_cm)
        self.herr.append(abs(h_deg))

    def summary(self):
        if not self.err:
            return None
        e = np.array(self.err)
        h = np.array(self.herr)
        return dict(n=len(e), mean=e.mean(), rmse=math.sqrt((e ** 2).mean()), p95=np.percentile(e, 95),
                    max=e.max(), h_rmse=math.sqrt((h ** 2).mean()), h_max=h.max())


def gt_at(hist, t, mode):
    """Положення ground truth у момент t (лінійна інтерполяція для smooth, сходинка для step)."""
    if not hist or t < hist[0][0]:
        return None
    lo, hi = 0, len(hist) - 1
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if hist[mid][0] <= t:
            lo = mid
        else:
            hi = mid - 1
    a = hist[lo]
    if mode == "step" or lo == len(hist) - 1:
        return a[1], a[2], a[3], a[4]
    b = hist[lo + 1]
    f = (t - a[0]) / max(b[0] - a[0], 1e-9)
    hd = a[3] + f * wrap_deg(b[3] - a[3])
    return a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), hd, a[4]


def best_lag(hist, meas, mode):
    """Підбирає затримку камери, при якій похибка мінімальна (для режиму smooth)."""
    if len(meas) < 20:
        return None
    best = None
    for lag in np.arange(0.0, 0.81, 0.01):
        errs = []
        for t, x, y, _ in meas:
            g = gt_at(hist, t - lag, mode)
            if g is not None:
                errs.append(math.hypot(x - g[0], y - g[1]))
        if len(errs) >= 20:
            r = math.sqrt(np.mean(np.square(errs)))
            if best is None or r < best[1]:
                best = (lag, r)
    return best


# --------------------------------------------------------------------------- results window
class ResultsView:
    def __init__(self, w, h, pool_w, pool_h):
        self.w, self.h = w, h
        self.W, self.H = pool_w, pool_h
        side = min(w - 40, int(h * 0.55))
        self.ps = side / max(pool_w, pool_h)
        self.ox = (w - pool_w * self.ps) / 2
        self.oy = 20
        self.round = False  # круглий басейн (--round): малювати коло і точки маркерів
        self.marks = {}

    def p(self, x, y):
        return int(self.ox + x * self.ps), int(self.oy + (self.H - y) * self.ps)

    def arrow(self, img, x, y, hd, color):
        L = 0.25 * max(self.W, self.H) / 4
        x2, y2 = x + L * math.cos(math.radians(hd)), y + L * math.sin(math.radians(hd))
        cv2.circle(img, self.p(x, y), 6, color, -1, cv2.LINE_AA)
        cv2.arrowedLine(img, self.p(x, y), self.p(x2, y2), color, 2, cv2.LINE_AA, tipLength=0.3)

    def draw(self, gt_trail, est_trail, gt, est, lines, cam_frame):
        img = np.full((self.h, self.w, 3), 250, np.uint8)
        cv2.rectangle(img, self.p(0, self.H), self.p(self.W, 0), GRAY, 1)
        if self.round:
            cv2.circle(img, self.p(self.W / 2, self.H / 2), int(self.W / 2 * self.ps), (200, 120, 0), 2, cv2.LINE_AA)
        for cid, (mx, my) in self.marks.items():
            cv2.drawMarker(img, self.p(mx, my), (0, 0, 200), cv2.MARKER_CROSS, 14, 2)
            cv2.putText(img, str(cid), (self.p(mx, my)[0] + 6, self.p(mx, my)[1] - 6),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 200), 2)
        for xm in range(1, int(self.W)):
            cv2.line(img, self.p(xm, 0), self.p(xm, self.H), (230, 230, 230), 1)
        for ym in range(1, int(self.H)):
            cv2.line(img, self.p(0, ym), self.p(self.W, ym), (230, 230, 230), 1)
        for trail, color in ((gt_trail, GREEN), (est_trail, ORANGE)):
            if len(trail) > 1:
                pts = np.array([self.p(x, y) for x, y in trail], np.int32)
                cv2.polylines(img, [pts], False, color, 2, cv2.LINE_AA)
        if gt:
            self.arrow(img, gt[0], gt[1], gt[2], GREEN)
        if est:
            self.arrow(img, est[0], est[1], est[2], ORANGE)
        y = int(self.oy + self.H * self.ps) + 30
        cv2.putText(img, "green = ground truth (screen)   orange = camera", (20, y),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, BLACK, 1, cv2.LINE_AA)
        for ln in lines:
            y += 26
            cv2.putText(img, ln, (20, y), cv2.FONT_HERSHEY_SIMPLEX, 0.55, BLACK, 1, cv2.LINE_AA)
        if cam_frame is not None:
            room = self.h - y - 20
            if room > 60:
                fh, fw = cam_frame.shape[:2]
                s = min((self.w - 40) / fw, room / fh)
                small = cv2.resize(cam_frame, (int(fw * s), int(fh * s)))
                if small.ndim == 2:
                    small = cv2.cvtColor(small, cv2.COLOR_GRAY2BGR)
                img[y + 15:y + 15 + small.shape[0], 20:20 + small.shape[1]] = small
        return img


# --------------------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser(description="ArUco pool positioning test")
    ap.add_argument("--cam", default="0",
                    help="0, /dev/video2, http://IP:8080/shot.jpg (рекомендовано), http://IP:8080/video або fake")
    ap.add_argument("--cam-res", default="1280x720", help="бажана роздільна здатність камери")
    ap.add_argument("--pool", default="4x4", help="розмір басейну в метрах, напр. 4x4 або 5x4")
    ap.add_argument("--round", type=float, default=None, metavar="D",
                    help="круглий басейн (з --real): маркери на краю через 90 градусів, D - відстань у метрах "
                         "між центрами протилежних маркерів (0-2 і 1-3). 0 - нижній, далі проти год. стрілки")
    ap.add_argument("--screen", default="1920x1080", help="роздільна здатність монітора")
    ap.add_argument("--mode", default="step", choices=["step", "smooth"])
    ap.add_argument("--traj", default="circle", choices=Motion.TRAJS)
    ap.add_argument("--speed", type=float, default=0.4, help="швидкість катера, м/с (smooth)")
    ap.add_argument("--hold", type=float, default=2.0, help="скільки стояти в точці, с (step)")
    ap.add_argument("--settle", type=float, default=1.0, help="ігнорувати перші N с у точці (step)")
    ap.add_argument("--grid", type=int, default=4, help="сітка точок N x N (step)")
    ap.add_argument("--lag", type=float, default=0.0, help="компенсація затримки камери, с")
    ap.add_argument("--fake-lag", type=float, default=0.15, help="затримка для --cam fake, с")
    ap.add_argument("--udp", default=None, help="IP:PORT - слати x,y,курс на ESP32")
    ap.add_argument("--real", action="store_true", help="справжній басейн (без вікна POOL)")
    ap.add_argument("--headless", action="store_true", help="без вікон (для перевірки)")
    ap.add_argument("--save-frames", default=None, metavar="DIR",
                    help="зберігати кадри без катера (не частіше 1/с) і з катером (раз на 5 с) - для діагностики")
    ap.add_argument("--no-camera", action="store_true",
                    help="у --real не відкривати окреме вікно CAMERA (великий кадр з камери)")
    ap.add_argument("--no-results", action="store_true",
                    help="не відкривати вікно RESULTS (щоб не закривало POOL); стан друкується в терміналі")
    ap.add_argument("--duration", type=float, default=0, help="автовихід через N с (0 = ні)")
    ap.add_argument("--log-dir", default=".")
    ap.add_argument("--save-markers", default=None, metavar="DIR",
                    help="зберегти маркери 0-3 і 10 як PNG для друку й вийти")
    a = ap.parse_args()

    dictionary = cv2.aruco.getPredefinedDictionary(ARUCO_DICT)
    if a.save_markers:
        os.makedirs(a.save_markers, exist_ok=True)
        for mid in CORNER_IDS + [BOAT_ID]:
            m = make_marker(dictionary, mid, 600)
            m = cv2.copyMakeBorder(m, 0, 60, 0, 0, cv2.BORDER_CONSTANT, value=255)
            name = f"corner {mid}" if mid in CORNER_IDS else "boat"
            cv2.putText(m, f"ArUco 4x4 id={mid} ({name}) - top", (20, m.shape[0] - 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, 0, 2, cv2.LINE_AA)
            cv2.imwrite(os.path.join(a.save_markers, f"aruco_{mid}.png"), m)
        print(f"Маркери збережено в {a.save_markers}")
        return

    pool_w, pool_h = parse_wh(a.pool, float)
    scr_w, scr_h = parse_wh(a.screen)
    sim = not a.real

    renderer = motion = None
    if sim:
        win_h = scr_h - 90  # місце під заголовок вікна і панель
        marker_px = max(60, int(win_h * 0.10))
        geom = PoolGeometry(pool_w, pool_h, win_h, marker_px)
        renderer = PoolRenderer(geom, dictionary, marker_px, marker_px)
        motion = Motion(renderer.area, a.mode, a.traj, a.speed, a.hold, a.settle, a.grid)
        corner_world = renderer.corner_world
        res_w = max(520, scr_w - geom.win_w - 20)
    else:
        if a.round:
            # маркери на колі через 90 град.; координати в квадраті [0, D] x [0, D], центр басейну (D/2, D/2)
            R = a.round / 2
            pool_w = pool_h = a.round
            corner_world = {0: (R, 0), 1: (2 * R, R), 2: (R, 2 * R), 3: (0, R)}
        else:
            corner_world = {0: (0, 0), 1: (pool_w, 0), 2: (pool_w, pool_h), 3: (0, pool_h)}
        res_w = min(900, scr_w)
    res_h = scr_h - 90

    if a.cam == "fake":
        if not sim:
            raise SystemExit("--cam fake працює лише в режимі симуляції")
        cam = FakeCamera(a.fake_lag)
    else:
        if a.cam.startswith("http") and a.cam.split("?")[0].endswith(".jpg"):
            cam = SnapshotCamera(a.cam)
        else:
            cam = Camera(a.cam, parse_wh(a.cam_res))
            if a.cam.startswith("http"):
                print("Порада: потік /video по Wi-Fi може відставати на секунди; "
                      "спробуйте --cam http://IP:8080/shot.jpg")

    tracker = Tracker(corner_world)
    view = ResultsView(res_w, res_h, pool_w, pool_h)
    if not sim:
        view.round = bool(a.round)
        view.marks = corner_world
    stats = Stats()
    udp = None
    if a.udp:
        ip, port = a.udp.rsplit(":", 1)
        udp = (socket.socket(socket.AF_INET, socket.SOCK_DGRAM), (ip, int(port)))

    if a.no_results and not sim:
        print("--no-results працює лише в режимі симуляції (у --real інших вікон немає) - ігнорую")
        a.no_results = False
    show_results = not a.headless and not a.no_results
    if not a.headless:
        if sim:
            cv2.namedWindow("POOL", cv2.WINDOW_AUTOSIZE)
            cv2.moveWindow("POOL", 0, 0)
        if show_results:
            cv2.namedWindow("RESULTS", cv2.WINDOW_AUTOSIZE)
            cv2.moveWindow("RESULTS", (renderer.g.win_w + 10) if sim else 0, 0)
        else:
            print("Вікно RESULTS вимкнено. Клавіші (q, m, t, пробіл, r, [ ]) натискайте у вікні POOL.")
    show_camera = not a.headless and not sim and not a.no_camera
    if show_camera:
        # окреме велике вікно з кадром камери; розмір можна міняти мишкою
        cam_win_w = max(640, scr_w - res_w - 20)
        cv2.namedWindow("CAMERA", cv2.WINDOW_NORMAL)
        cv2.resizeWindow("CAMERA", cam_win_w, int(cam_win_w * 9 / 16))
        cv2.moveWindow("CAMERA", res_w + 10, 0)

    hist = []             # ground truth: (t_показу, x, y, курс, settled)
    meas = []             # виміри: (t_кадру, x, y, курс)
    log = []
    gt_trail, est_trail = deque(maxlen=400), deque(maxlen=400)
    last_fid, cur_est, cur_gt, err_now, herr_now = -1, None, None, None, None
    fps_t, fps_n, fps = time.time(), 0, 0.0
    seen = 0
    found = {}
    last_save = {True: 0.0, False: 0.0}
    if a.save_frames:
        os.makedirs(a.save_frames, exist_ok=True)
    skipped = 0           # кадри з катером, де вимір пропущено через неактуальні кути
    lag = a.lag
    t_start = time.time()

    try:
        while True:
            now = time.time()
            if sim:
                x, y, hd, settled, label = motion.state(now)
                img, gx, gy = renderer.render(x, y, hd)
                if not a.headless:
                    cv2.imshow("POOL", img)
                t_disp = time.time()
                hist.append((t_disp, gx, gy, hd, settled))
                if isinstance(cam, FakeCamera):
                    cam.feed(img, t_disp)
                cur_gt = (gx, gy, hd)
                gt_trail.append((gx, gy))
            else:
                label = "real pool"

            frame, t_cap, fid = cam.latest()
            if frame is not None and fid != last_fid:
                last_fid = fid
                fps_n += 1
                boat, found, seen = tracker.process(frame, t_cap)
                if a.save_frames:
                    has = BOAT_ID in found
                    if now - last_save[has] >= (5.0 if has else 1.0):
                        last_save[has] = now
                        name = f"{time.strftime('%H%M%S')}_{int(now * 10) % 10}_{'boat' if has else 'NOboat'}_c{seen}.jpg"
                        cv2.imwrite(os.path.join(a.save_frames, name), frame)
                if BOAT_ID in found and not tracker.H_ok:
                    skipped += 1
                if boat:
                    cur_est = boat
                    est_trail.append(boat[:2])
                    meas.append((t_cap, *boat))
                    if udp:
                        udp[0].sendto(f"{boat[0]:.3f},{boat[1]:.3f},{boat[2]:.1f}\n".encode(), udp[1])
                    if sim:
                        g = gt_at(hist, t_cap - lag, motion.mode)
                        if g:
                            err_now = math.hypot(boat[0] - g[0], boat[1] - g[1]) * 100
                            herr_now = wrap_deg(boat[2] - g[2])
                            if g[3]:
                                stats.add(err_now, herr_now)
                            log.append([f"{t_cap:.4f}", motion.mode, motion.traj, f"{g[0]:.4f}", f"{g[1]:.4f}",
                                        f"{g[2]:.2f}", f"{boat[0]:.4f}", f"{boat[1]:.4f}", f"{boat[2]:.2f}",
                                        f"{err_now:.3f}", f"{herr_now:.3f}", int(g[3]), seen,
                                        f"{tracker.max_corner_age:.3f}"])
                    else:
                        log.append([f"{t_cap:.4f}", "real", "", "", "", "", f"{boat[0]:.4f}",
                                    f"{boat[1]:.4f}", f"{boat[2]:.2f}", "", "", "", seen,
                                    f"{tracker.max_corner_age:.3f}"])
                if not a.headless:
                    for i, c in found.items():
                        cv2.polylines(frame, [c.astype(np.int32)], True, (0, 200, 0), 2)
                        cv2.putText(frame, str(i), tuple(c[0].astype(int)), cv2.FONT_HERSHEY_SIMPLEX,
                                    0.8, (0, 0, 255), 2)
            if now - fps_t >= 1.0:
                fps, fps_n, fps_t = fps_n / (now - fps_t), 0, now
                if not show_results and not a.headless:
                    s = stats.summary()
                    msg = f"{label} | {fps:4.1f} fps | corners {seen}/4"
                    if not tracker.H_ok:
                        msg += f" | WARNING: corners missing, skipped {skipped}"
                    if err_now is not None:
                        msg += f" | now {err_now:5.1f} cm"
                    if s:
                        msg += f" | mean {s['mean']:.1f} RMSE {s['rmse']:.1f} cm (n={s['n']})"
                    print(msg, flush=True)

            if not a.headless:
                s = stats.summary()
                lines = [
                    f"Mode: {motion.mode if sim else 'real'} ({label})" if sim else "Mode: real pool",
                    f"Camera: {fps:4.1f} fps | corners seen: {seen}/4 | boat: {'yes' if cur_est else 'no'}"
                    f" | res: {tracker.px_per_m:4.0f} cam-px per pool-m",
                ]
                if not tracker.H_ok:
                    lines.append(f"WARNING: corners not all visible now - measurement skipped ({skipped})")
                if sim:
                    if err_now is not None:
                        lines.append(f"Error now: {err_now:5.1f} cm | heading: {herr_now:+5.1f} deg")
                    if s:
                        lines.append(f"Mean {s['mean']:.1f} | RMSE {s['rmse']:.1f} | 95% {s['p95']:.1f} | "
                                     f"max {s['max']:.1f} cm  (n={s['n']})")
                        lines.append(f"Heading RMSE {s['h_rmse']:.1f} deg | max {s['h_max']:.1f} deg")
                    lines.append(f"Lag compensation: {lag:.2f} s   ([ and ] to change)")
                    lines.append("Keys: m mode | t trajectory | space pause | r reset | q quit")
                else:
                    if cur_est:
                        lines.append(f"Boat: x={cur_est[0]:.2f} m  y={cur_est[1]:.2f} m  "
                                     f"heading={cur_est[2]:.0f} deg")
                    lines.append("Keys: r clear trail | q quit")
                if show_results:
                    cv2.imshow("RESULTS", view.draw(gt_trail, est_trail, cur_gt, cur_est, lines, frame))
                if show_camera and frame is not None:
                    big = frame.copy()
                    missing = [str(c) for c in CORNER_IDS if c not in found]
                    txt = f"corners {seen}/4" + (f" (missing: {', '.join(missing)})" if missing else "") + \
                          f" | boat: {'yes' if BOAT_ID in found else 'no'}"
                    col = (0, 160, 0) if not missing and BOAT_ID in found else (0, 0, 220)
                    sc = max(0.6, big.shape[1] / 1400)
                    cv2.rectangle(big, (0, 0), (big.shape[1], int(45 * sc)), (255, 255, 255), -1)
                    cv2.putText(big, txt, (10, int(32 * sc)), cv2.FONT_HERSHEY_SIMPLEX, sc, col, 2, cv2.LINE_AA)
                    cv2.imshow("CAMERA", big)
                k = cv2.waitKey(1) & 0xFF
                if k in (ord("q"), 27):
                    break
                if k == ord("r"):
                    stats.reset(); gt_trail.clear(); est_trail.clear()
                if sim and k == ord("m"):
                    motion.mode = "smooth" if motion.mode == "step" else "step"
                    motion.reset(); stats.reset(); gt_trail.clear(); est_trail.clear()
                if sim and k == ord("t"):
                    i = Motion.TRAJS.index(motion.traj)
                    motion.traj = Motion.TRAJS[(i + 1) % len(Motion.TRAJS)]
                    motion.reset(); stats.reset(); gt_trail.clear(); est_trail.clear()
                if sim and k == ord(" "):
                    motion.toggle_pause()
                if k == ord("["):
                    lag = max(0.0, lag - 0.01); stats.reset()
                if k == ord("]"):
                    lag += 0.01; stats.reset()
            else:
                time.sleep(1 / 60)
            if a.duration and now - t_start > a.duration:
                break
    finally:
        cam.stop()
        stamp = time.strftime("%Y%m%d_%H%M%S")
        os.makedirs(a.log_dir, exist_ok=True)
        path = os.path.join(a.log_dir, f"log_{stamp}.csv")
        with open(path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "mode", "traj", "gt_x", "gt_y", "gt_heading", "est_x", "est_y",
                        "est_heading", "err_cm", "heading_err_deg", "settled", "corners_seen",
                        "max_corner_age_s"])
            w.writerows(log)
        print(f"\nЛог збережено: {path}")
        if skipped:
            print(f"Пропущено вимірів через невидимі/застарілі кути: {skipped}")
        if sim:
            s = stats.summary()
            if s:
                print(f"Позиція: середня {s['mean']:.2f} см, RMSE {s['rmse']:.2f} см, "
                      f"95% {s['p95']:.2f} см, макс {s['max']:.2f} см (n={s['n']})")
                print(f"Курс: RMSE {s['h_rmse']:.2f} град, макс {s['h_max']:.2f} град")
            if motion.mode == "smooth":
                b = best_lag(hist, meas, "smooth")
                if b:
                    print(f"Оцінка затримки камери: {b[0]:.2f} с (RMSE при ній {b[1] * 100:.2f} см)")
            print(f"Роздільність: ~{tracker.px_per_m:.0f} пікселів камери на метр басейну")
        if not a.headless:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
