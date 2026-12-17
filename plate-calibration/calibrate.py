"""Step 2 (every time the camera is re-aimed): find the camera from the plate.

    python3 calibrate.py <plate.json> <picture.png> [more pictures of the same view...] --corners x,y x,y
    python3 calibrate.py <plate.json> <folder of one picture set> --corners x,y x,y

--corners: the plate's far-left and far-right corners, clicked roughly (within ~8 px of a 640 x 360 picture).
The camera stays where the survey found it and only its turn is solved (3 unknowns, 3 plate edges). With a set folder the arm, which is not used in the fit, checks the result.
"""
import argparse, sys
from scipy.optimize import least_squares
from robotcam import *


MAX_PLATE_PX = 0.5     # right fits came to 0.25-0.4 px, wrong ones to 0.66 and up
MAX_ARM_PX = 2.6       # right fits 1.7-2.2 px; with the camera moved 10 cm or zoomed 3 %, 2.3-6.7 px


def far_corners(pl):
    xf, yl, yr, w = pl
    c, s = np.cos(w), np.sin(w)
    return np.array([[c * xf - s * y, s * xf + c * y, 0] for y in (yl, yr)])


def calibrate(survey, med, corners):
    cam, pd = survey['camera'], survey['plate']
    pl = [pd[k] for k in ('x_far', 'y_left', 'y_right', 'yaw_rad')]
    C0, f, k1 = np.array(cam['at']), cam['fy_px'], cam['k1']
    valid, ch = view_valid(), edge_channels(med)
    K = far_corners(pl)
    unit = lambda v: v / np.linalg.norm(v, axis=1, keepdims=True)
    u = undistort(np.array(corners, float), f, k1)
    r = R.align_vectors(unit(np.c_[u, np.ones(2)]), unit(K - C0))[0].as_rotvec()

    def solve(p, free, rounds=6):
        for it in range(rounds):
            e = snap_plate(ch, pl, p[:3], p[3:], f, k1, valid, reach=5 if it < 2 else 3)
            got = [int((e[:, 4] == k).sum()) for k in range(3)]
            if sum(g >= 6 for g in got) < 2:
                raise SystemExit(f'plate not found: far/left/right edge points {got}. Check the clicked corners.')
            X = plate_points(pl)[0][e[:, 0].astype(int)]
            w = np.sqrt(30 / np.array(got).clip(1))[e[:, 4].astype(int)]       # each edge counts the same
            full = lambda q: np.r_[q, p[3:]] if not free else q
            g = lambda q: ((project(X, full(q)[:3], full(q)[3:], f, k1)[0] - e[:, 5:7]) * e[:, 1:3]).sum(1) - e[:, 3]
            s = least_squares(lambda q: w * g(q), p if free else p[:3], loss='cauchy', f_scale=1., x_scale='jac')
            p = full(s.x)
        return p, float(np.median(np.abs(g(s.x)))), got, s

    # The clicks are rough and clutter can look like an edge: try aims around them, keep the strongest true edges.
    near = []
    for dx in range(-10, 11, 2):
        for dy in range(-10, 11, 2):
            for roll in (-2, -1, 0, 1, 2):
                q = (R.from_euler('zxy', [np.radians(roll), -dy / f, dx / (f * STRETCH)]) * R.from_rotvec(r)).as_rotvec()
                near.append((edge_strength(ch, pl, q, C0, f, k1, valid), *q))
    near = sorted(near, reverse=True)[:20]
    tries = []
    for _, *q in near:
        try:
            t = solve(np.r_[q, C0], False)
        except SystemExit as e:
            why = e
            continue
        tries.append((edge_strength(ch, pl, t[0][:3], C0, f, k1, valid), t))
    if not tries:
        raise why
    # Clutter (a snowy plank) can be stronger than the plate, but it is ragged: take the straightest of the strong ones.
    top = max(t[0] for t in tries)
    strength, (p, err, got, s) = min((t for t in tries if t[0] > .75 * top), key=lambda t: t[1][1])
    return dict(turn=p[:3].tolist(), at=C0.tolist(), fy_px=f, fx_px=f * STRETCH, k1=k1, plate_px=err,
                edge_points=dict(zip(('far', 'left', 'right'), got)), edge_strength=float(strength),
                ok=bool(err <= MAX_PLATE_PX and min(got[0], max(got[1:])) >= 10))


def arm_check(robot, fit, qs, ims):
    """Signed outline misses of the upper arm and wrist: not used by the fit."""
    e = np.vstack([arm_edges(robot, q, m, np.array(fit['turn']), np.array(fit['at']), fit['fy_px'], fit['k1'],
                             view_valid(), reach=12, links=(2, 5)) for q, m in zip(qs, ims)])
    return dict(median_px=float(np.median(np.abs(e[:, 6]))), points=len(e)) if len(e) else None


if __name__ == '__main__':
    limit_memory()
    ap = argparse.ArgumentParser()
    ap.add_argument('survey'); ap.add_argument('pictures', nargs='+')
    ap.add_argument('--corners', nargs=2, required=True, metavar='X,Y')
    ap.add_argument('--robot', help='the data folder\'s robot/ (with a set folder: checks against the arm)')
    ap.add_argument('--draw', help='write the first picture with the plate and arm drawn on it')
    a = ap.parse_args()
    d = a.pictures[0]
    qs = None
    if os.path.isdir(d):
        qs = json.load(open(f'{d}/pictures.json'))['joints']
        files = [f'{d}/picture-{i + 1}.png' for i in range(len(qs))]
    else:
        files = a.pictures
    ims = [cv2.resize(cv2.imread(f), (W, H), interpolation=cv2.INTER_AREA) for f in files]
    fit = calibrate(json.load(open(a.survey)), np.median(np.array(ims), axis=0).astype(np.uint8),
                    [[float(v) for v in c.split(',')] for c in a.corners])
    if qs and a.robot:
        rb = Robot(a.robot)
        fit['arm_check'] = arm_check(rb, fit, qs, ims)
        fit['ok'] = bool(fit['ok'] and fit['arm_check'] and fit['arm_check']['median_px'] <= MAX_ARM_PX
                         and fit['arm_check']['points'] >= 40)
    # the same camera in the app's terms (camera.rs Fit); right only with the aspect set to 4:3, see README
    fit['app_fit'] = dict(turn=fit['turn'], at=fit['at'], focal=fit['fy_px'] * 1000 / H, bend=fit['k1'], aspect=4 / 3)
    print(json.dumps(fit, indent=1))
    if a.draw:
        cam = (np.array(fit['turn']), np.array(fit['at']), fit['fy_px'], fit['k1'])
        o = cv2.resize(ims[0], None, fx=2, fy=2, interpolation=cv2.INTER_CUBIC)
        pt = lambda p: tuple(int(v) for v in (p + .5) * 2)
        pd = json.load(open(a.survey))['plate']
        X, _, e = plate_points([pd[k] for k in ('x_far', 'y_left', 'y_right', 'yaw_rad')])
        for p, _ in zip(project(X, *cam)[0], e):
            cv2.circle(o, pt(p), 2, (0, 255, 0), -1)
        if qs and a.robot:
            F = rb.frames(qs[0])
            for k in range(7):
                v, fc, _ = rb.parts[k]
                m = filled(project(v @ F[k][:3, :3].T + F[k][:3, 3], *cam)[0], fc)
                m = cv2.resize(m, None, fx=2, fy=2, interpolation=cv2.INTER_NEAREST)
                cv2.drawContours(o, cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0], -1, (255, 60, 255), 1)
        cv2.imwrite(a.draw, o)
    if not fit['ok']:
        sys.exit('NOT ACCEPTED. Plate over the limit: click the corners again or clear the edges. Plate fine but arm over '
                 'the limit: the camera was moved or zoomed, so run survey.py again.')
    if 'arm_check' not in fit:
        print('Plate only: this cannot notice a camera that was moved or zoomed. Give a set folder and --robot to check.',
              file=sys.stderr)
