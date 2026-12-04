#!/usr/bin/env python3
"""Make the decals and covers of the real robot, as photos of the stream show them.
    python3 rust/assets/robot/make.py
Needs numpy and opencv-python.  Writes link1.ply, link2.ply, link3.ply and balancer.ply next to this file: extra triangles for those
parts, in the parts' own frames (mm).  Faces that share a corner are shaded as one smooth surface.  stencil.png holds the letters R, 0 and 8, traced from a photo.
The covers are soft and only known from two pictures, so their shapes are approximate."""
import os, re
import cv2, numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MESHES = os.path.join(HERE, "..", "..", "..", "robot_files", "meshes")
BLACK, CLAW, TEXT = (38, 36, 34), (176, 178, 176), (120, 38, 22)
TARP, WRAP, BOX, CABLE = (62, 70, 80), (46, 54, 64), (40, 42, 46), (30, 32, 36)
SLEEVE, PLATE, PAINT = (106, 108, 96), (232, 214, 130), (222, 186, 24)
HAT, HAT_CROWN, HAT_BAND, HAT_EDGE = (226, 112, 150), (244, 158, 186), (250, 236, 240), (250, 214, 226)
rng = np.random.default_rng(8)


def load(name):
    b = open(os.path.join(MESHES, name + ".ply"), "rb").read()
    e = b.index(b"end_header\n") + 11
    nv, nf = (int(re.search(rb"element %s (\d+)" % k, b[:e])[1]) for k in (b"vertex", b"face"))
    v = np.frombuffer(b, np.dtype([("p", "<f4", 3), ("c", "u1", 3)]), nv, e)
    f = np.frombuffer(b, np.dtype([("n", "u1"), ("i", "<i4", 3)]), nf, e + nv * 15)
    return v["p"].astype(float)[f["i"]]


class Mesh:
    def __init__(self):
        self.v, self.c, self.f = [], [], []

    def point(self, p, c):
        self.v.append(p); self.c.append(np.clip(c, 0, 254)); return len(self.v) - 1

    def grid(self, P, col, wrap=False):
        """Quads between the points P[i, j].  `col` is one colour, or one per point.  `wrap` joins the last j to the first."""
        n, m = P.shape[:2]
        C = np.broadcast_to(np.asarray(col, float), P.shape)
        ids = np.array([[self.point(P[i, j], C[i, j]) for j in range(m)] for i in range(n)])
        for i in range(n - 1):
            for j in range(m if wrap else m - 1):
                a, b, c, d = ids[i, j], ids[i + 1, j], ids[i + 1, (j + 1) % m], ids[i, (j + 1) % m]
                self.f += [(a, b, c), (a, c, d)]

    def box(self, lo, hi, col, turn=None):
        c = np.array([[(lo, hi)[(k >> a) & 1][a] for a in range(3)] for k in range(8)], float)
        if turn is not None:
            c = (c - c.mean(0)) @ turn.T + c.mean(0)
        for side in ((0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)):
            a, b, d, e = (self.point(c[k], col) for k in side)          # own corners, so that the edges stay sharp
            self.f += [(a, b, d), (a, d, e)]

    def tube(self, path, r, col, lumps=0.0, sides=12, step=14.0):
        p = smooth_path(np.array(path, float), step)
        t = np.gradient(p, axis=0); t /= np.linalg.norm(t, axis=1)[:, None]
        rr = np.full((len(p), sides), float(r)) + lumps * noise((len(p), sides), 2.2, wrap=True)
        rr[[0, -1]] *= .45
        a = np.arange(sides) / sides * 2 * np.pi
        side = np.cross(t, (0, 1, 0)); side /= np.linalg.norm(side, axis=1)[:, None]
        up = np.cross(side, t)
        P = p[:, None] + rr[..., None] * (np.cos(a)[None, :, None] * side[:, None] + np.sin(a)[None, :, None] * up[:, None])
        self.grid(P, np.asarray(col, float) + 7 * noise((len(p), sides), 2, wrap=True)[..., None], wrap=True)

    def save(self, name):
        v = np.zeros(len(self.v), np.dtype([("p", "<f4", 3), ("c", "u1", 3)])); v["p"], v["c"] = self.v, np.round(self.c)
        f = np.zeros(len(self.f), np.dtype([("n", "u1"), ("i", "<i4", 3)])); f["n"], f["i"] = 3, self.f
        head = ("ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n"
                "property uchar red\nproperty uchar green\nproperty uchar blue\nelement face %d\n"
                "property list uchar int vertex_indices\nend_header\n" % (len(v), len(f)))
        open(os.path.join(HERE, name + ".ply"), "wb").write(head.encode() + v.tobytes() + f.tobytes())
        print(name, len(f), "triangles")


def noise(shape, sigma, wrap=False):
    """Smooth random field, about -1..1."""
    n = rng.normal(size=shape)
    pad = int(4 * sigma) + 1
    n = np.pad(n, ((pad, pad), (pad, pad)), mode="wrap" if wrap else "reflect") if min(shape) > pad else np.pad(n, pad, mode="wrap")
    n = cv2.GaussianBlur(n, (0, 0), sigma)[pad:-pad, pad:-pad]
    return n / (2 * n.std())


def smooth_path(p, step):
    """Catmull-Rom curve through the points."""
    q = np.vstack([2 * p[0] - p[1], p, 2 * p[-1] - p[-2]]); out = []
    for i in range(len(p) - 1):
        a, b, c, d = q[i:i + 4]
        for t in np.arange(0, 1, 1 / max(2, round(np.linalg.norm(c - b) / step))):
            out.append(.5 * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t ** 2 + (3 * b - a - 3 * c + d) * t ** 3))
    return np.array(out + [p[-1]])


def surface(tri, axis, sign, p, q):
    """Outermost height along `axis` at (p, q) on the other two axes; nan beside the part."""
    o = [a for a in range(3) if a != axis]
    A, B, C = (tri[:, k][:, o] for k in range(3))
    d = (B[:, 1] - C[:, 1]) * (A[:, 0] - C[:, 0]) + (C[:, 0] - B[:, 0]) * (A[:, 1] - C[:, 1])
    ok = np.abs(d) > 1e-9; A, B, C, d, h = A[ok], B[ok], C[ok], d[ok], tri[ok][:, :, axis] * sign
    l1 = ((B[:, 1] - C[:, 1]) * (p - C[:, 0]) + (C[:, 0] - B[:, 0]) * (q - C[:, 1])) / d
    l2 = ((C[:, 1] - A[:, 1]) * (p - C[:, 0]) + (A[:, 0] - C[:, 0]) * (q - C[:, 1])) / d
    l3 = 1 - l1 - l2
    hit = (l1 >= -1e-7) & (l2 >= -1e-7) & (l3 >= -1e-7)
    return sign * (l1 * h[:, 0] + l2 * h[:, 1] + l3 * h[:, 2])[hit].max() if hit.any() else np.nan


def decal(mesh, field, place, col):
    """Cover the part of `field` above 0.5.  `place(u, v)` gives the point for a column and row (marching squares)."""
    seen = {}
    def pt(u, v):
        k = (round(u, 4), round(v, 4))
        if k not in seen:
            seen[k] = mesh.point(place(*k), col)
        return seen[k]
    for r in range(field.shape[0] - 1):
        for c in range(field.shape[1] - 1):
            cs = [(c, r), (c + 1, r), (c + 1, r + 1), (c, r + 1)]
            val = [field[y, x] - .5 for x, y in cs]
            poly = []
            for k in range(4):
                (x, y), (x2, y2), a, b = cs[k], cs[(k + 1) % 4], val[k], val[(k + 1) % 4]
                if a > 0: poly.append((x, y))
                if (a > 0) != (b > 0):
                    t = a / (a - b); poly.append((x + (x2 - x) * t, y + (y2 - y) * t))
            ids = [pt(*p) for p in poly]
            mesh.f += [(ids[0], ids[k], ids[k + 1]) for k in range(1, len(ids) - 1)]


def shrink(mask, step):
    """Smaller soft version of a mask: one cell for each `step` pixels."""
    m = cv2.copyMakeBorder(mask.astype(np.float32), 2 * step, 2 * step, 2 * step, 2 * step, cv2.BORDER_CONSTANT, value=0)
    m = cv2.GaussianBlur(m, (0, 0), step * .4)
    return m[::step, ::step]


def stencil():
    """The traced letters without the photo's blur: R, 0 and 8 upright, and all three together as they stand in the photo."""
    traced = (cv2.imread(os.path.join(HERE, "stencil.png"), 0) < 128).astype(np.float32)
    h, w = traced.shape
    upright = cv2.warpAffine(traced, np.float32([[1, .12, 0], [0, 1, 0]]), (w + 110, h))
    rows = np.where(upright.any(1))[0]
    letters, sheet = [], np.zeros_like(upright)
    for k, rr in enumerate(np.split(rows, np.where(np.diff(rows) > 8)[0] + 1)):
        part = upright[rr[0]:rr[-1] + 1]; cc = np.where(part.any(0))[0]; part = part[:, cc[0]:cc[-1] + 1]
        if k == 0:                                            # the stem of the R is a plain bar
            gap = np.where(part.sum(0) < 4)[0]; gap = gap[(gap > 30) & (gap < 110)]
            stem = part[:, :gap[0]] if len(gap) else part[:, :58]
            part = np.pad(part, 12); n = stem.shape[1]
            part[:, :12 + n] = 0; part[16:-16, 12:12 + min(n, 52)] = 1
        else:                                                 # 0 and 8 are the same from all sides
            part = np.pad(part, 12); part = (part + part[::-1] + part[:, ::-1] + part[::-1, ::-1]) / 4
        part = (cv2.GaussianBlur(part, (0, 0), 6) > .5).astype(np.float32)
        y, x = rr[0] - 12, cc[0] - 12
        sheet[y:y + part.shape[0], x:x + part.shape[1]] = np.maximum(sheet[y:y + part.shape[0], x:x + part.shape[1]], part)
        letters.append(part[12:-12, 12:-12])
    return letters, cv2.warpAffine(sheet, np.float32([[1, -.12, 0], [0, 1, 0]]), (w, h))


# ---------------------------------------------------------------- link 2, upper arm: x up, y to the front, z to the left
def upper_arm():
    m, link = Mesh(), load("link2")
    letters, sheet = stencil()                                                                 # 12 pixels for one of the photo's
    step = 8
    field = shrink(sheet, step)
    def front(u, v):
        px, py = 536 + (u - 2) * step / 3, 536 + (v - 2) * step / 3                            # in the enlarged photo
        x, z = 920 - (py - 400) * 1.47, 195 + (px - 560) * .97
        return x, surface(link, 1, 1, x, z) + 2, z
    decal(m, field, front, BLACK)

    # The same stencils on the right side, turned a quarter so that they read downwards.
    top = 628.0
    for part in letters:
        f = shrink(part, step); hh, ww = part.shape
        def side(u, v, top=top, hh=hh, ww=ww):
            x, y = top - (u - 2) * step / ww * 68, 73 + (.5 - (v - 2) * step / hh) * 114
            return x, y, surface(link, 2, -1, x, y) - 2
        decal(m, f, side, BLACK)
        top -= 80

    # Small pale label low on the front.
    def label(u, v):
        x, z = 300 - v * 10, 172 + u * 10
        return x, surface(link, 1, 1, x, z) + 2, z
    decal(m, np.pad(np.ones((5, 9)), 1), label, PLATE)

    # Cables on the left side, held by two brackets, in sleeves above and below them.
    for x in (395, 690):
        m.box((x - 22, 40, 345), (x + 22, 62, 440), PAINT)
        m.box((x - 24, 20, 425), (x + 24, 110, 510), PAINT)
    for y, z in ((45, 455), (78, 478)):
        m.tube([(330, y, z + 8), (410, y, z), (540, y, z - 22), (690, y, z), (770, y, z + 10)], 13, CABLE)
    m.tube([(370, 62, 474), (250, 60, 486), (110, 50, 492), (-30, 35, 480), (-90, 10, 450)], 36, SLEEVE, 5)
    m.tube([(330, 40, 325), (220, 50, 345), (90, 45, 365), (-20, 20, 372), (-85, -20, 340), (-95, -60, 290)], 36, SLEEVE, 5)
    m.tube([(740, 62, 480), (830, 70, 505), (900, 60, 500), (1010, 30, 430), (1120, 0, 350), (1180, -10, 300)], 36, SLEEVE, 6)
    m.save("link2")


# ---------------------------------------------------------------- link 3, elbow and forearm: x up, y along it, z to the left
def forearm():
    m, link = Mesh(), load("link3")

    # Black box on the right of the elbow, with a claw mark.
    lo, hi = np.array((-75, -165, -335.)), np.array((195, 45, -190.))
    m.box(lo, hi, BOX)
    claw = np.zeros((300, 300), np.float32)
    for k, (x, y, n) in enumerate(((82, 168, 70), (122, 135, 92), (170, 112, 92), (222, 100, 78))):     # a tapering, bent stroke each
        t = np.linspace(0, 1, 24)
        cx, cy, wd = x + 26 * t ** 2 - 4, y + n * t - n * .25, 2 + 11 * np.sin(np.pi * np.clip(t * .85 + .1, 0, 1))
        cx = x + 30 * (1 - t) ** 1.6 * -1 + 24
        cv2.fillPoly(claw, [np.int32(np.r_[np.c_[cx - wd, cy], np.c_[cx + wd, cy][::-1]])], 1)
    decal(m, shrink(claw, 6), lambda u, v: (hi[0] - 8 - (v - 2) * 6 * .8, lo[1] + (u - 2) * 6 * .8 - 12, lo[2] - 1.5), CLAW)

    # Maker's name along the right side of the forearm.
    text = np.zeros((60, 900), np.uint8)
    cv2.putText(text, "FANUC Robotics  R-2000iA", (6, 44), cv2.FONT_HERSHEY_DUPLEX, 1.5, 255, 5, cv2.LINE_AA)
    text = text[:, :np.where(text.any(0))[0][-1] + 6]; k = 300 / text.shape[1]
    def name(u, v):
        x, y = 246 - (v - 2) * 3 * k * 1.2, 330 + (u - 2) * 3 * k
        return x, y, surface(link, 2, -1, x, y) - 1.5
    decal(m, shrink(text / 255, 3), name, TEXT)

    # Dark sheet wrapped around the back of the elbow: rings around the forearm's direction, closed behind.
    ys = np.linspace(0, 1, 34); a = np.linspace(0, 2 * np.pi, 72, endpoint=False)
    n = 34 * noise((34, 72), 4, wrap=True) + 8 * noise((34, 72), 1.8, wrap=True)
    P = np.zeros((34, 72, 3))
    for i, t in enumerate(ys):
        y = 120 - 490 * t
        size = np.sqrt(max(0., 1 - max(0., (t - .25) / .75) ** 2.4))
        mid = np.array((95 - 55 * t, -5.))
        rx, rz = 262 * size, 222 * size
        s, c = np.sin(a), np.cos(a)
        sq = (np.abs(c) ** 3 + np.abs(s) ** 3) ** (-1 / 3)
        P[i, :, 0] = mid[0] + (rx + n[i] * size) * c * sq
        P[i, :, 2] = mid[1] + (rz + n[i] * size * .8) * s * sq
        # The front edge is cut slanted: far forward underneath, back at the top, open where the arm joins on the left.
        P[i, :, 1] = y - (1 - t) * (95 * np.clip(c, 0, 1) + 60 * np.clip(s, 0, 1)) + n[i] * .25 * (1 - t)
    m.grid(P, np.asarray(WRAP, float) + (12 * noise((34, 72), 2.5, wrap=True) + 14 * np.cos(a))[..., None] * (.8, 1, 1.2), wrap=True)

    # Cables looping out of the box and back over the wrap.
    for k in range(3):
        d = 16 * k
        m.tube([(170, 20, -330 - d / 2), (185 - d, -120, -352), (120 - d, -290 + d, -345), (10 + d, -345 + d, -320), (-35 + d, -260 + d, -338),
                (40 + d, -175, -345)], 8, (74, 84, 96), sides=8)
        m.tube([(190, 10 + d, -300), (270, 70 + d, -250), (350, 130 + d, -180), (395, 190 + d, -90)], 8, (74, 84, 96), sides=8)

    # Pink cowboy hat on top of the forearm, its front towards the tool.
    n = 72
    a = np.arange(n) / n * 2 * np.pi
    along, side = np.cos(a), np.sin(a)                              # 1 at the front, 1 on the left
    seat, middle, long, wide = 318, 505, 108, 84                    # height it sits at, place on the forearm, half sizes of the head
    def ring(out, up, pinch=0.0):
        """One ring of the hat: size as a share of the head's, height above the seat, and how narrow its front is."""
        narrow = 1 - pinch * np.clip(along, 0, 1) ** 2
        return np.stack([seat + up + 0 * a, middle + long * out * along, wide * out * side * narrow], -1)
    m.grid(np.array([ring(0, 0), ring(1, 0)]), HAT, wrap=True)      # closed underneath, as the arm does not fill it
    rows, cols = [], []
    for t in np.linspace(0, 1, 14):                                 # brim: rolled up at the sides, dipping at the front and back
        rows.append(ring(1 + 1.05 * t, 78 * t ** 1.7 * side ** 2 - 26 * t ** 1.5 * along ** 2))
        cols.append(HAT_EDGE if t > .95 else HAT)
    m.grid(np.array(rows), np.array(cols)[:, None] + 4 * noise((14, n), 2, wrap=True)[..., None], wrap=True)
    rows, cols = [], []
    for t in np.linspace(0, 1, 14):                                 # sides of the crown, with a band around the bottom
        band = .03 < t < .2
        rows.append(ring(1 - .13 * t ** 1.5 + .025 * band, 112 * t + 10 * t * along ** 2, .28 * t))
        cols.append(HAT_BAND if band else HAT_CROWN)
    for t in np.linspace(1, 0, 14)[1:]:                             # top, with the crease along the middle
        r = ring(.87 * t, 0, .28)
        edge = 112 + 10 * along ** 2 * t + 9 * np.sin(np.pi * t)
        r[:, 0] += edge - 36 * np.exp(-(r[:, 2] / 24) ** 2) * (1 - t ** 6)
        rows.append(r); cols.append(HAT_CROWN)
    m.grid(np.array(rows), np.array(cols)[:, None] + 3 * noise((len(rows), n), 2, wrap=True)[..., None], wrap=True)
    m.save("link3")


# ---------------------------------------------------------------- link 1, turntable: x to the front, y to the left, z up from joint 2
def turntable():
    m = Mesh()
    # Outline of the tarp from the right: x, height of its top, height of its hem.
    line = np.array([(-700, 130, -225), (-610, 185, -290), (-500, 225, -325), (-390, 256, -335), (-260, 280, -318), (-120, 246, -300), (20, 190, -290),
                     (150, 238, -268), (260, 250, -250), (340, 205, -236), (414, 158, -226)], float)
    N, M = 92, 84
    xs = np.linspace(line[0, 0], line[-1, 0], N)
    curve = smooth_path(line, 10)
    top, hem = (np.interp(xs, curve[:, 0], curve[:, k]) for k in (1, 2))
    folds, fine = noise((N, M), 7), noise((N, M), 2.2)
    P = np.zeros((N, M, 3))
    for i, x in enumerate(xs):
        # The balancing cylinder is on the left and swings with the arm, so this sheet stays right of it, and closer to it behind.
        # `balancer` makes the piece on top of it.  A flap closes the gap between the two.
        tail = np.clip((-330 - x) / 340, 0, 1); near = 1 - .62 * tail * tail * (3 - 2 * tail)
        T, H = top[i], hem[i]
        flap = 150 * np.clip((-130 - x) / 120, 0, 1)
        path = np.array([(8, T - 25 - flap), (2, T - 12 - flap * .3), (-40 * near, T), (-190 * near, T - 22), (-322 * near, T - 95), (-350 * near, (T + H) / 2 - 10),
                         ((-372 - 25 * np.sin(x / 70)) * near, H)])
        c = smooth_path(path, 8)
        d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(c, axis=0), axis=1))]
        s = np.linspace(0, d[-1], M)
        yz = np.c_[np.interp(s, d, c[:, 0]), np.interp(s, d, c[:, 1])]
        t = np.gradient(yz, axis=0); t /= np.linalg.norm(t, axis=1)[:, None]
        out = np.c_[t[:, 1], -t[:, 0]]
        w = np.linspace(0, 1, M)
        # Folds run down the sheet and open towards the hem.
        pleat = 20 * np.sin(x / 46 + 2.2 * w + 1.5 * np.sin(x / 150)) * np.clip((w - .5) * 2, 0, 1)
        yz = yz + out * np.abs(14 + 18 * folds[i] + 4 * fine[i] + pleat)[:, None]
        P[i] = np.c_[np.full(M, x), np.minimum(yz[:, 0], 14), yz[:, 1]]
    rust = np.clip(noise((N, M), 6) * 1.2 - .35, 0, 1)[..., None]
    shade = 9 * noise((N, M), 4)[..., None]
    m.grid(P, (np.asarray(TARP, float) + shade) * (1 - .55 * rust) + np.array((98, 78, 70.)) * .55 * rust)
    m.save("link1")


# ---------------------------------------------------------------- balancing cylinder: x to its rod, y to the left, z up, from the pin it turns on
def balancer():
    m = Mesh()
    N, M = 84, 80
    # Along the top to the rear end, and from there down behind it.
    s = np.linspace(0, 1, N); far = np.clip(s / .6, 0, 1); down = np.clip((s - .56) / .44, 0, 1)
    xs = 235 - 590 * far - 45 * np.sin(np.pi / 2 * np.clip(down * 2, 0, 1)) - 25 * down
    caps = 190 - 440 * down ** 1.3
    P = np.zeros((N, M, 3))
    for i, (x, cap) in enumerate(zip(xs, caps)):
        hem = -125 + 28 * np.sin(x / 48) - 70 * far[i]
        c = smooth_path(np.array([(-45, 112), (15, 158), (100, 178), (189, 182), (280, 172), (362, 118), (412, 40), (424, -50), (430, hem)], float), 8)
        d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(c, axis=0), axis=1))]; t = np.linspace(0, d[-1], M)
        y, z = np.interp(t, d, c[:, 0]), np.interp(t, d, c[:, 1])
        # In front the turntable comes close on the right; behind, the sheet reaches over to the main one.
        y = np.maximum(y, -45 + 115 * np.clip((x + 50) / 80, 0, 1)) - 150 * np.clip(down[i] * 4, 0, 1) * np.clip((60 - y) / 105, 0, 1)
        z = -14 * np.log(np.exp(-z / 14) + np.exp(-cap / 14))                                  # the lower of both, with a round edge
        P[i] = np.c_[np.full(M, x), y, z]
    normal = np.cross(np.gradient(P, axis=0), np.gradient(P, axis=1))
    normal /= np.linalg.norm(normal, axis=2)[..., None] + 1e-9
    normal *= np.sign((normal * (P - (-40, 189, -40))).sum(2))[..., None]
    w = np.linspace(0, 1, M)[None]
    pleat = 14 * np.sin(xs[:, None] / 40 + 2 * w) * np.clip((w - .6) * 2.5, 0, 1) + 16 * np.sin(w * 26 + 2 * s[:, None]) * down[:, None]
    P += normal * np.abs(10 + 13 * noise((N, M), 6) + 3 * noise((N, M), 2.2) + pleat)[..., None]
    rust = np.clip(noise((N, M), 6) * 1.2 - .35, 0, 1)[..., None]
    m.grid(P, (np.asarray(TARP, float) + 9 * noise((N, M), 4)[..., None]) * (1 - .55 * rust) + np.array((98, 78, 70.)) * .55 * rust)
    m.save("balancer")


turntable(); upper_arm(); forearm(); balancer()
