"""Step 1 (once): survey the plate in the robot's base frame, with the lens and the camera's position.

    python3 survey.py <r08-calibration-data folder> [--leave-out SET] [--out plate.json]

One camera position, one lens and one plate are shared by every set; each set has its own turn. Evidence: the arm's
outline at known joints, background features matched between sets (hold the lens), and the plate's far, left and right
edges. Starts from the spike tip and flange centre read off one set (start.json).
"""
import argparse, itertools, sys
from scipy.optimize import least_squares
from robotcam import *

HERE = os.path.dirname(os.path.abspath(__file__))


def load(folder):
    sets = {}
    for s in sorted(os.listdir(f'{folder}/pictures')):
        d = f'{folder}/pictures/{s}'
        J = json.load(open(f'{d}/pictures.json'))
        ims = [cv2.imread(f'{d}/picture-{i + 1}.png') for i in range(len(J['joints']))]
        sets[s] = dict(q=J['joints'], im=ims, med=np.median(np.array(ims), axis=0).astype(np.uint8))
    return sets


def features(img):
    g = cv2.createCLAHE(3, (8, 8)).apply(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    m = (view_valid() * 255).astype(np.uint8)
    m[20:238, 235:470] = 0           # the arm
    return cv2.SIFT_create(6000, contrastThreshold=0.008).detectAndCompute(g, m)


def match(fa, fb):
    m = [x for x, y in cv2.BFMatcher().knnMatch(fa[1], fb[1], k=2) if x.distance < .78 * y.distance]
    if len(m) < 40:
        return None
    A = np.array([fa[0][x.queryIdx].pt for x in m])
    B = np.array([fb[0][x.trainIdx].pt for x in m])
    _, i = cv2.findHomography(A, B, cv2.RANSAC, 2.5)
    i = i.ravel() > 0
    return (A[i], B[i]) if i.sum() >= 40 else None     # unrelated pictures (snow against night) give a handful


def rays(px, f, k1):
    u = undistort(px, f, k1)
    return np.c_[u, np.ones(len(u))]


def pnp(robot, sets, start):
    J = sets[start['set']]['q']
    X = [(robot.frames(J[int(i) - 1])[6] @ o)[:3] for key, o in (('tip', [0, -.025, .38, 1]), ('flange', [0, 0, 0, 1]))
         for i in start[key]] + start['base_m']
    U = np.array(list(start['tip'].values()) + list(start['flange'].values()) + start['base_px'], float)
    g = lambda p: (project(np.array(X), p[:3], p[3:6], FY_WIDE, K1_WIDE)[0] - U).ravel()
    return least_squares(g, [1.2, 1.4, -1.1, 4, .25, 1.6], loss='soft_l1').x


def survey(robot, sets, start, rounds=12, log=print, fix_lens=False):
    names = list(sets)
    valid = view_valid()
    p0 = pnp(robot, sets, start)
    F = {n: features(sets[n]['med']) for n in names}
    M = {(a, b): m for a, b in itertools.combinations(names, 2) if (m := match(F[a], F[b])) is not None}
    rot = {start['set']: R.from_rotvec(p0[:3])}
    for (a, b), (A, B) in M.items():
        if start['set'] in (a, b):
            n, A, B = (a, A, B) if b == start['set'] else (b, B, A)
            unit = lambda v: v / np.linalg.norm(v, axis=1, keepdims=True)
            rot[n] = R.align_vectors(unit(rays(A, FY_WIDE, K1_WIDE)), unit(rays(B, FY_WIDE, K1_WIDE)))[0] * rot[start['set']]
    for n in names:
        rot.setdefault(n, rot[start['set']])
    # x: C, f, k1, plate(4), turns
    x = np.r_[p0[3:6], FY_WIDE, K1_WIDE, start['plate'], np.concatenate([rot[n].as_rotvec() for n in names])]
    ch = {n: edge_channels(sets[n]['med']) for n in names}
    T = lambda x, a: x[9 + 3 * a:12 + 3 * a]
    for it in range(rounds):
        E = [np.vstack([arm_edges(robot, q, m, T(x, a), x[:3], x[3], x[4], valid, reach=12 if it < 4 else 6,
                                  links=(2, 5)) for q, m in zip(sets[n]['q'], sets[n]['im'])]) for a, n in enumerate(names)]
        P = [snap_plate(ch[n], x[5:9], T(x, a), x[:3], x[3], x[4], valid, reach=8 if it < 4 else 4)
             for a, n in enumerate(names)] if it >= 2 else [np.zeros((0, 7))] * len(names)
        cur = x.copy()
        E0 = [project(e[:, 1:4], T(cur, a), cur[:3], cur[3], cur[4])[0] for a, e in enumerate(E)]
        X0, _, edge0 = plate_points(cur[5:9])
        # arm pictures of one set share their errors (covers, hoses), so a set's outline counts as ~60 points
        wa = [np.sqrt(60 / max(len(e), 1)) for e in E]

        def parts(x):
            arm = [((project(e[:, 1:4], T(x, a), x[:3], x[3], x[4])[0] - E0[a]) * e[:, 4:6]).sum(1) - e[:, 6]
                   for a, e in enumerate(E)]
            # the same spots on the plate, moved with its edges
            c, s = np.cos(cur[8]), np.sin(cur[8])
            local = X0[:, :2] @ np.array([[c, -s], [s, c]])
            d = x[5:8] - cur[5:8]
            local[edge0 == 0, 0] += d[0]
            local[edge0 == 1, 1] += d[1]
            local[edge0 == 2, 1] += d[2]
            c, s = np.cos(x[8]), np.sin(x[8])
            Xn = np.c_[local @ np.array([[c, -s], [s, c]]).T, np.zeros(len(local))]
            pl = []
            for a, e in enumerate(P):
                if len(e):
                    uv = project(Xn[e[:, 0].astype(int)], T(x, a), x[:3], x[3], x[4])[0]
                    pl.append(((uv - e[:, 5:7]) * e[:, 1:3]).sum(1) - e[:, 3])
                else:
                    pl.append(np.zeros(0))
            bg = []
            for (n1, n2), (A, B) in M.items():
                a, b = names.index(n1), names.index(n2)
                d = rays(A, x[3], x[4]) @ (R.from_rotvec(T(x, b)) * R.from_rotvec(T(x, a)).inv()).as_matrix().T
                u = d[:, :2] / d[:, 2:]
                u = u * (1 + x[4] * (u ** 2).sum(1, keepdims=True)) * [x[3] * STRETCH, x[3]] + CTR
                bg.append((u - B).ravel())
            return arm, pl, bg

        def cost(x):
            arm, pl, bg = parts(x)
            rob = lambda r, s: np.sign(r) * np.sqrt(np.log1p((r / s) ** 2)) * s
            return np.concatenate([w * rob(r, 1.5) for w, r in zip(wa, arm)] + [0.7 * rob(r, 1.5) for r in pl]
                                  + [0.5 * rob(r, 1.) for r in bg]
                                  + [[(x[3] - FY_WIDE) / (1e-3 if fix_lens else 5)],
                                     (x[5:9] - start['plate']) / [.5, .5, .5, .1]])   # loose: only until edges are found
        s = least_squares(cost, x, x_scale='jac')
        x = s.x
    arm, pl, bg = parts(x)
    J = s.jac
    cov = np.linalg.pinv(J.T @ J) * (2 * s.cost / max(len(s.fun) - len(x), 1))
    sd = np.sqrt(np.diag(cov))
    med = lambda r: float(np.median(np.abs(r))) if len(r) else None
    res = dict(camera=dict(at=x[:3].tolist(), fy_px=float(x[3]), fx_px=float(x[3] * STRETCH), k1=float(x[4])),
               plate=dict(x_far=float(x[5]), y_left=float(x[6]), y_right=float(x[7]), yaw_rad=float(x[8])),
               sd=dict(at=sd[:3].tolist(), plate=sd[5:9].tolist()),
               views={n: dict(turn=T(x, a).tolist(), arm_px=med(arm[a]), plate_px=med(pl[a]), plate_points=len(pl[a]),
                              plate_points_by_edge=[int((P[a][:, 4] == k).sum()) for k in range(3)])
                      for a, n in enumerate(names)},
               background_px=med(np.concatenate(bg)) if bg else None)
    if log:
        log(json.dumps(res, indent=1))
    return res


if __name__ == '__main__':
    limit_memory()
    ap = argparse.ArgumentParser()
    ap.add_argument('data')
    ap.add_argument('--leave-out')
    ap.add_argument('--out', default=f'{HERE}/plate.json')
    a = ap.parse_args()
    sets = load(a.data)
    if a.leave_out:
        sets.pop(next(s for s in sets if s.startswith(a.leave_out)))
    res = survey(Robot(f'{a.data}/robot'), sets, json.load(open(f'{HERE}/start.json')))
    json.dump(res, open(a.out, 'w'), indent=1)
