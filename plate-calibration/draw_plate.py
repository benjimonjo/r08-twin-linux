"""Draw a survey's plate (green) and the edges found (red) on each set:  python3 draw_plate.py <data> <plate.json> <out.png>"""
import sys
from robotcam import *
data, pj, out = sys.argv[1:4]
r = json.load(open(pj)); c = r['camera']; pl = [r['plate'][k] for k in ('x_far', 'y_left', 'y_right', 'yaw_rad')]
valid, t, k = view_valid(), [], 3
for n, v in r['views'].items():
    d = f'{data}/pictures/{n}/'
    m = np.median(np.array([cv2.imread(d + f) for f in os.listdir(d) if f.endswith('png')]), axis=0).astype(np.uint8)
    a = (np.array(v['turn']), np.array(c['at']), c['fy_px'], c['k1'])
    o = cv2.resize(m[205:], None, fx=k, fy=k, interpolation=cv2.INTER_CUBIC)
    f = lambda p: tuple(int(q) for q in ((p - [0, 205] + .5) * k))
    X, _, e = plate_points(pl); u, _ = project(X, *a)
    for j in range(len(u) - 1):
        if e[j] == e[j + 1]: cv2.line(o, f(u[j]), f(u[j + 1]), (0, 255, 0), 1)
    for s in snap_plate(edge_channels(m), pl, *a, valid, reach=4): cv2.circle(o, f(s[5:7] + s[1:3] * s[3]), 3, (0, 0, 255), -1)
    t.append(o[:, 250:1850])
cv2.imwrite(out, np.vstack(t))
