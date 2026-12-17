"""Robot model, camera model and image measurements shared by the plate calibration."""
import json, os
import cv2
import numpy as np
from scipy.spatial.transform import Rotation as R

W, H = 640, 360
CTR = np.array([W / 2, H / 2])
FY_WIDE = (H / 2) / np.tan(np.radians(37.05265914802001 / 2))  # zoom 1, from the lens data (537.1 px)
# The stream is a 4:3 picture stretched to 16:9, so pixels are 4/3 wider than tall: fx = 4/3 fy.
STRETCH = 4 / 3
K1_WIDE = -0.185   # barrel distortion at zoom 1, refined in survey.py


def limit_memory(gb=3):
    """Fail with an error instead of taking the whole desktop down."""
    import resource
    resource.setrlimit(resource.RLIMIT_AS, (gb << 30, gb << 30))


def read_ply(path):
    b = open(path, 'rb').read()
    i = b.index(b'end_header\n') + 11
    head = b[:i].decode()
    nv = int(head.split('element vertex ')[1].split()[0])
    nf = int(head.split('element face ')[1].split()[0])
    v = np.frombuffer(b, np.dtype([('p', '<f4', 3), ('c', 'u1', 3)]), nv, i)
    f = np.frombuffer(b, np.dtype([('n', 'u1'), ('i', '<i4', 3)]), nf, i + nv * 15)
    assert (f['n'] == 3).all()
    return v['p'].astype(float) / 1000, f['i'].copy(), v['c'].copy()


class Robot:
    def __init__(self, folder):
        self.cfg = json.load(open(os.path.join(folder, 'robot.json')))
        self.parts = [read_ply(os.path.join(folder, m['ply'])) for m in self.cfg['meshes'][:7]]

    def frames(self, q):
        T, out = np.eye(4), [np.eye(4)]
        for row, qi in zip(self.cfg['dh'], q):
            ca, sa = np.cos(row['alpha_rad']), np.sin(row['alpha_rad'])
            t = row['theta_offset_rad'] + qi
            ct, st, a, d = np.cos(t), np.sin(t), row['a_mm'] / 1000, row['d_mm'] / 1000
            T = T @ np.array([[ct, -st, 0, a], [st * ca, ct * ca, -sa, -d * sa],
                              [st * sa, ct * sa, ca, d * ca], [0, 0, 0, 1]])
            out.append(T)
        return out


def project(X, rv, C, f, k1):
    """Base-frame points (m) to pixels. rv: base-to-camera turn, C: camera position, as in the app's Fit;
    f: vertical focal length in pixels of a 640 x 360 picture."""
    p = (np.asarray(X) - C) @ R.from_rotvec(rv).as_matrix().T
    u = p[:, :2] / p[:, 2:]
    return u * (1 + k1 * (u ** 2).sum(1, keepdims=True)) * [f * STRETCH, f] + CTR, p[:, 2]


def undistort(px, f, k1):
    d = (np.asarray(px, float) - CTR) / [f * STRETCH, f]
    u = d.copy()
    for _ in range(10):
        u = d / (1 + k1 * (u ** 2).sum(-1, keepdims=True))
    return u


def yellow(img):
    """Yellow paint, from lit (night) to orange (snow)."""
    h = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    return ((h[..., 0] >= 14) & (h[..., 0] <= 36) & (h[..., 1] > 110) & (h[..., 2] > 85)).astype(np.uint8)


def filled(uv, faces):
    m = np.zeros((H, W), np.uint8)
    for t in np.round(uv[faces] * 16).astype(np.int32):
        cv2.fillConvexPoly(m, t, 1, shift=4)
    return m


def arm_edges(robot, q, img, rv, C, f, k1, valid, reach=10, links=(1, 2, 3, 4, 5)):
    """Where the outline of each yellow casting meets a yellow / not yellow change in the picture.

    Returns model points (base frame), outward pixel normals and the signed distance (px) to the change."""
    F = robot.frames(q)
    masks, data = {}, {}
    for k in range(7):
        v, fc, _ = robot.parts[k]
        X = v @ F[k][:3, :3].T + F[k][:3, 3]
        uv, z = project(X, rv, C, f, k1)
        masks[k] = filled(uv, fc)
        data[k] = (X, uv)
    yl = cv2.medianBlur(yellow(img), 3)
    out = []
    for k in links:
        others = np.zeros((H, W), np.uint8)
        for j in range(7):
            if j != k:
                others |= masks[j]
        others = cv2.dilate(others, np.ones((5, 5), np.uint8))
        cs, _ = cv2.findContours(masks[k], cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        sm = cv2.GaussianBlur(masks[k].astype(np.float32), (0, 0), 2)
        gx, gy = cv2.Sobel(sm, cv2.CV_32F, 1, 0), cv2.Sobel(sm, cv2.CV_32F, 0, 1)
        X, uv = data[k]
        for c in cs:
            for x, y in c[::4, 0]:
                if not (reach < x < W - reach - 1 and reach < y < H - reach - 1) or others[y, x]:
                    continue
                n = -np.array([gx[y, x], gy[y, x]])
                if np.linalg.norm(n) < 1e-3:
                    continue
                n /= np.linalg.norm(n)
                t = np.arange(-reach, reach + 1)
                P = np.round(np.array([x, y]) + t[:, None] * n).astype(int)
                if not valid[P[:, 1], P[:, 0]].all():
                    continue
                s = yl[P[:, 1], P[:, 0]].astype(int)
                # inside yellow, outside not: best split of the profile
                ins = np.cumsum(s)
                tot = ins[-1]
                score = ins + (len(t) - 1 - np.arange(len(t))) - (tot - ins)
                i = int(np.argmax(score))
                if score[i] < 0.85 * len(t) or i < 2 or i > len(t) - 4:
                    continue
                j = int(np.argmin(((uv - [x, y]) ** 2).sum(1)))
                if np.hypot(*(uv[j] - [x, y])) > 4:
                    continue
                off = np.dot(np.array([x, y]) - uv[j], n)   # contour pixel against its mesh vertex
                out.append((k, *X[j], *n, t[i] + 0.5 + off, x, y))
    return np.array(out).reshape(-1, 9)


# ---- the plate -----------------------------------------------------------------------------------------------------
# Plate: [x_far, y_left, y_right, yaw]. Far edge is behind the robot, left/right as Camera 1 sees them. z = 0 (the
# plate's top is where the base casting stands). The near edge is under gravel, so it is not used.

# Visible stretches of each edge, metres along it: far edge by y, side edges by distance in front of the far edge.
def plate_points(plate, step=0.04, side_len=1.5):
    xf, yl, yr, yaw = plate
    if not (0.5 < yr - yl < 10 and abs(xf) < 10):
        raise ValueError(f'the plate ran away: {plate}')
    far = [(xf, y) for y in np.arange(yl + .05, yr - .05, step) if abs(y) > .4]     # the base casting hides the rest
    left = [(xf + d, yl) for d in np.arange(.05, side_len, step)]
    right = [(xf + d, yr) for d in np.arange(.05, side_len, step)]
    P = np.array(far + left + right)
    edge = np.array([0] * len(far) + [1] * len(left) + [2] * len(right))
    c, s = np.cos(yaw), np.sin(yaw)
    out = np.array([[-1., 0], [0, -1.], [0, 1.]])[edge]
    rot = np.array([[c, -s], [s, c]])
    return np.c_[P @ rot.T, np.zeros(len(P))], np.c_[out @ rot.T, np.zeros(len(P))], edge


def edge_channels(img):
    """Colour plus how rough the surface is: the plate is smooth, the gravel around it is not."""
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)
    rough = np.sqrt(np.maximum(cv2.blur(g * g, (5, 5)) - cv2.blur(g, (5, 5)) ** 2, 0))
    lab = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2LAB).astype(np.float32), (0, 0), 1)
    return np.dstack([lab[..., 0] * .5, lab[..., 1], lab[..., 2], rough])


def edge_strength(ch, plate, rv, C, f, k1, valid):
    """How strong the picture's own edges are exactly where the plate's are predicted; each edge counts the same."""
    X, out, edge = plate_points(plate)
    a, z = project(X, rv, C, f, k1)
    total, n = 0., 0
    for k in range(3):
        p = a[edge == k]
        if (z[edge == k] < .1).any():
            return -1.
        t = np.gradient(p, axis=0)
        t /= np.linalg.norm(t, axis=1, keepdims=True) + 1e-9
        m = np.c_[-t[:, 1], t[:, 0]]
        ok = (p[:, 0] > 8) & (p[:, 0] < W - 9) & (p[:, 1] > 8) & (p[:, 1] < H - 9)
        ok[ok] = valid[p[ok].astype(int)[:, 1], p[ok].astype(int)[:, 0]]
        if ok.sum() < 6:
            continue
        side = []
        for s in (-1, 1):
            q = np.mean([cv2.remap(ch, *(p[ok] + s * o * m[ok]).astype(np.float32).T[:, :, None], cv2.INTER_LINEAR)[:, 0]
                         for o in (1, 2, 3)], axis=0)
            side.append(q)
        # signed difference averaged along the edge first: clutter cancels, a real edge adds up
        d = side[1] - side[0]
        parts = np.array_split(d, max(1, len(d) // 8))
        total += np.mean([np.abs(x.mean(0)).sum() for x in parts])
        n += 1
    return total / n if n >= 2 else -1.


def snap_plate(ch, plate, rv, C, f, k1, valid, reach=6, min_step=7.0):
    """Find each visible plate edge near where it is predicted. Returns sample index, normal, offset (px)."""
    X, out, edge = plate_points(plate)
    a, z = project(X, rv, C, f, k1)
    b, _ = project(X + out * .02, rv, C, f, k1)
    rows = []
    for i in range(len(X)):
        n = b[i] - a[i]
        if z[i] < .1 or np.linalg.norm(n) < 1e-6:
            continue
        n /= np.linalg.norm(n)
        # image normal of the edge itself, not of the outward direction
        j = i + 1 if i + 1 < len(X) and edge[i + 1] == edge[i] else i - 1
        t = a[j] - a[i]
        t /= np.linalg.norm(t)
        m = np.array([-t[1], t[0]])
        n = m if m @ n > 0 else -m
        o = np.arange(-reach - 4, reach + 4.5, .5)
        P = a[i] + o[:, None, None] * n + np.arange(-4, 5)[None, :, None] * t
        u, v = P[..., 0].astype(np.float32), P[..., 1].astype(np.float32)
        if u.min() < 1 or v.min() < 1 or u.max() > W - 2 or v.max() > H - 2 or \
                not valid[v.astype(int), u.astype(int)].all():
            continue
        prof = cv2.remap(ch, u, v, cv2.INTER_LINEAR).mean(1)
        cs = np.vstack([np.zeros(prof.shape[1]), np.cumsum(prof, 0)])
        k = 7
        idx = np.arange(k, len(o) - k + 1)
        step = np.abs((cs[idx + k] - cs[idx]) - (cs[idx] - cs[idx - k])).sum(1) / k
        q = int(np.argmax(step))
        if step[q] < min_step or q in (0, len(step) - 1):
            continue
        rows.append((i, *n, (o[idx[q]] + o[idx[q] - 1]) / 2, edge[i], *a[i]))
    return np.array(rows).reshape(-1, 7)


def view_valid():
    v = np.ones((H, W), bool)          # stream overlays
    v[:104, :232] = v[:104, 412:] = v[268:350, 8:158] = v[340:, 590:] = False
    return v
