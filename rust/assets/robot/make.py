#!/usr/bin/env python3
"""Make the decals and covers of the real robot, as photos of the stream show them.
    python3 rust/assets/robot/make.py
Needs numpy, scipy and opencv-python.  Writes link2.ply and link3.ply next to this file: extra triangles for those
parts, in the parts' own frames (mm).  Faces that share a corner are shaded as one smooth surface.  The .sdf files are
the shapes that the tarp lies on (see src/cloth.rs, which also makes sheet.bin).  stencil.png holds the letters R, 0 and 8, traced from a photo.
The covers are soft and only known from two pictures, so their shapes are approximate."""
import os, re
import cv2, numpy as np
from scipy.spatial import cKDTree

HERE = os.path.dirname(os.path.abspath(__file__))
MESHES = os.path.join(HERE, "..", "..", "..", "robot_files", "meshes")
BLACK, CLAW, TEXT = (38, 36, 34), (176, 178, 176), (120, 38, 22)
WRAP, BOX, CABLE = (46, 54, 64), (40, 42, 46), (30, 32, 36)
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


# ---------------------------------------------------------------- shapes that the cloth over the turntable lies on
def solid(name, mesh, lo, hi, step=20.0):
    """Distance to the surface on a grid, negative inside, in whole mm (src/cloth.rs reads this)."""
    tri = load(mesh); lo, hi = np.array(lo, float), np.array(hi, float)
    n = np.ceil((hi - lo) / step).astype(int) + 1
    # Points all over the surface, at most 5 mm apart.
    pts = []
    for t in tri:
        k = int(np.ceil(max(np.linalg.norm(t[i] - t[i - 1]) for i in range(3)) / 5)) + 1
        i, j = np.meshgrid(np.arange(k + 1), np.arange(k + 1), indexing="ij"); ok = i + j <= k
        u, v = i[ok] / k, j[ok] / k
        pts.append(t[0] + u[:, None] * (t[1] - t[0]) + v[:, None] * (t[2] - t[0]))
    axes = [lo[a] + step * np.arange(n[a]) for a in range(3)]
    G = np.stack(np.meshgrid(*axes, indexing="ij"), -1)
    dist = cKDTree(np.unique(np.concatenate(pts).round(1), axis=0)).query(G.reshape(-1, 3), workers=-1)[0].reshape(n)
    # Inside, if an odd number of faces lies ahead in most of the three directions.
    votes = np.zeros(n, int)
    for a in range(3):
        o = [k for k in range(3) if k != a]; count = np.zeros(n, int)
        for t in tri:
            q = t[:, o] - .137                                                      # so that no line hits an edge
            i0 = np.maximum(np.ceil((q.min(0) - lo[o]) / step).astype(int), 0); i1 = np.minimum(np.floor((q.max(0) - lo[o]) / step).astype(int), n[o] - 1)
            d = (q[1, 1] - q[2, 1]) * (q[0, 0] - q[2, 0]) + (q[2, 0] - q[1, 0]) * (q[0, 1] - q[2, 1])
            if (i1 < i0).any() or abs(d) < 1e-9: continue
            X, Y = np.meshgrid(*(axes[o[k]][i0[k]:i1[k] + 1] for k in (0, 1)), indexing="ij")
            l1 = ((q[1, 1] - q[2, 1]) * (X - q[2, 0]) + (q[2, 0] - q[1, 0]) * (Y - q[2, 1])) / d
            l2 = ((q[2, 1] - q[0, 1]) * (X - q[2, 0]) + (q[0, 0] - q[2, 0]) * (Y - q[2, 1])) / d
            l3 = 1 - l1 - l2; hit = (l1 >= 0) & (l2 >= 0) & (l3 >= 0); h = l1 * t[0, a] + l2 * t[1, a] + l3 * t[2, a]
            ahead = hit[..., None] & (h[..., None] > axes[a])
            part = np.moveaxis(count, a, 2)                                         # a view, with `a` last
            part[i0[0]:i1[0] + 1, i0[1]:i1[1] + 1] += ahead
        votes += count % 2
    d = np.clip(np.where(votes >= 2, -dist, dist).round(), -127, 127).astype(np.int8)
    open(os.path.join(HERE, name + ".sdf"), "wb").write(np.array([*lo, step], "<f4").tobytes() + n.astype("<u4").tobytes() + d.tobytes())
    print(name, n, "%d%% inside" % (100 * (d < 0).mean()))


rng.normal(size=(4, 92, 84))                  # skipped, so that the folds stay as they were when this also made the big cover
upper_arm(); forearm()
solid("turntable", "link1", (-440, -400, -420), (640, 480, 320))
solid("arm", "link2", (-280, -360, -60), (880, 340, 460))
solid("balancer", "balancer_cylinder", (-440, -60, -240), (420, 440, 240))
