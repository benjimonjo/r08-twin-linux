"""Survey without one set, calibrate that set from the plate only, compare with the arm and with the full survey.

    python3 test_leave_one_out.py <data folder>"""
import sys
from robotcam import *
from survey import load, survey
from calibrate import calibrate, arm_check, far_corners
limit_memory()
data = sys.argv[1]; here = os.path.dirname(os.path.abspath(__file__))
sets, rb = load(data), Robot(f'{data}/robot')
start, full = json.load(open(f'{here}/start.json')), json.load(open(f'{here}/plate.json'))
old = json.load(open(f'{data}/results/bench-last.json')); rng = np.random.default_rng(1)
pl = lambda r: [r['plate'][k] for k in ('x_far', 'y_left', 'y_right', 'yaw_rad')]
out = {}
for n in sets:
    if n == start['set']:
        continue                     # holds the starting points; cannot be left out
    part = survey(rb, {k: v for k, v in sets.items() if k != n}, start, log=None)
    v, c = full['views'][n], full['camera']
    px = project(far_corners(pl(full)), np.array(v['turn']), np.array(c['at']), c['fy_px'], c['k1'])[0]
    fits = [calibrate(part, sets[n]['med'], px + rng.uniform(-6, 6, (2, 2))) for _ in range(5)]   # careless clicks
    fit = fits[0]
    spread = max(np.degrees(np.linalg.norm((R.from_rotvec(a['turn']) * R.from_rotvec(fit['turn']).inv()).as_rotvec())) for a in fits)
    # where does each put the flange, against the full survey
    X = np.array([rb.frames(q)[6][:3, 3] for q in sets[n]['q']])
    ref = project(X, np.array(v['turn']), np.array(c['at']), c['fy_px'], c['k1'])[0]
    off = np.linalg.norm(project(X, np.array(fit['turn']), np.array(fit['at']), fit['fy_px'], fit['k1'])[0] - ref, axis=1)
    r = dict(arm=arm_check(rb, fit, sets[n]['q'], sets[n]['im']), plate_px=fit['plate_px'], edges=fit['edge_points'],
             flange_vs_full_px=float(np.median(off)), click_spread_deg=float(spread), plate=pl(part), at=part['camera']['at'],
             all_clicks=[dict(plate_px=a['plate_px'], ok=a['ok'], flange_px=float(np.median(np.linalg.norm(project(X, np.array(a['turn']), np.array(a['at']), a['fy_px'], a['k1'])[0] - ref, axis=1)))) for a in fits])
    if n in old:
        o = old[n]['fit']; p = (X - o['at']) @ R.from_rotvec(o['turn']).as_matrix().T
        sq = p[:, :2] / p[:, 2:] * o['focal'] * H / 1000 + CTR      # the app's model: square pixels
        r['old_fit_flange_vs_full_px'] = float(np.median(np.linalg.norm(sq - ref, axis=1)))
    out[n] = r
    print(n, json.dumps(r, default=float), flush=True)
json.dump(out, open(f'{here}/test-results.json', 'w'), indent=1)
