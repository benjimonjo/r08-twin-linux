#!/usr/bin/env python3
"""Regenerate tests/fixtures from the Python original.  Run from the repository root:
    python3 rust/tests/gen_golden.py
Needs numpy and opencv-python.  Uses the 'learned' glyphs of a small synthetic bank, never your own r08_digits.npz."""
import json, math, os, sys
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
import cv2, numpy as np
from PIL import Image, ImageDraw, ImageFont
from r08 import digits, kinematics as K, planner

OUT = os.path.join(ROOT, "rust", "tests", "fixtures")
rng = np.random.default_rng(8)
lim = K.JOINT_LIMITS_RAD

# The original has the row of spikes along flange X.  Photos of the robot show it along Y, as SPIKES_IN in kinematics.rs.
K.tool_local_tip = lambda: np.array([0.0, -1.5, 14.4]) * K.IN

fk, ik = [], []
for _ in range(60):
    q = rng.uniform(lim[:, 0], lim[:, 1])
    T, jp, ja, Tf, tip = K.forward_kinematics(q)
    fk.append(dict(q=q.tolist(), rot=T[:3, :3].ravel().tolist(), tip=tip.tolist(), jp=jp.tolist(), ja=ja.tolist()))
for k in range(40):
    pose = [rng.uniform(30, 80), rng.uniform(-50, 50), rng.uniform(-30, 30), rng.uniform(-180, 180), rng.uniform(-60, 60), rng.uniform(-180, 180)]
    prev = None if k % 2 else rng.uniform(lim[:, 0] * .4, lim[:, 1] * .4)
    q, pe, re = K.solve_ik(K.table_pose_to_target(pose), prev)
    ik.append(dict(pose=pose, prev=None if prev is None else prev.tolist(), q=q.tolist(), pe=pe, re=re))

plans = []
for k in range(120):
    cur = [round(rng.uniform(-60, 80), 1) for _ in range(3)] + [float(round(rng.uniform(-180, 180))) for _ in range(3)]
    tgt = [None if rng.random() < .35 else (round(rng.uniform(-60, 80), 1) if a < 3 else float(round(rng.uniform(-180, 180)))) for a in range(6)]
    lv, plus = int(rng.integers(0, 6)), bool(rng.random() < .7)
    plan = planner.plan_presses(cur, tgt, lv, .15, 1.0, plus)
    levels = [p.level for p in plan if not p.btn.startswith("Step")]
    if levels != sorted(levels): continue                  # the original may also go from small to large steps, the port never does
    plans.append(dict(cur=cur, tgt=tgt, level=lv, plus=plus, presses=[[p.btn, p.level] for p in plan], text=planner.describe_plan(plan)))
json.dump(dict(fk=fk, ik=ik, plans=plans), open(os.path.join(OUT, "core.json"), "w"))

# ---- digit reader: one sheet of noisy synthetic cells, one under another
font = next(p for p in ("/usr/share/fonts/TTF/DejaVuSans.ttf", "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf") if os.path.exists(p))
CW, CH, N = 96, 35, 160
sheet, cells = np.zeros((N * CH, CW), np.uint8), []
for k in range(N):
    row = k % 2
    v = rng.uniform(-99, 99) if row == 0 else rng.uniform(-180, 180)
    text = f"{v:+.1f}" if row == 0 else f"{v:+.0f}"
    im = Image.new("L", (CW, CH), int(rng.integers(15, 60)))
    d = ImageDraw.Draw(im)
    f = ImageFont.truetype(font, int(rng.integers(17, 21)))
    d.text((CW - 8 - d.textlength(text, font=f), rng.integers(4, 9)), text, fill=int(rng.integers(215, 256)), font=f)
    if k % 5 == 0: d.line((0, 0, CW, 0), fill=220)
    if k % 7 == 0: d.line((0, 0, 0, CH), fill=220)
    a = cv2.GaussianBlur(np.asarray(im, np.float32), (0, 0), float(rng.uniform(.3, .8))) + rng.normal(0, 5, (CH, CW))
    sheet[k * CH:(k + 1) * CH] = np.clip(a, 0, 255).astype(np.uint8)
    cells.append(dict(row=row, text=text))
bank = digits.DigitBank("/nonexistent")
for k in range(40):                                        # teach from the first cells only
    digits.teach(sheet[k * CH:(k + 1) * CH], cells[k]["row"], cells[k]["text"], bank)
bank.path = os.path.join(OUT, "bank.npz"); bank.dirty = True; bank.save()
taught = digits.DigitBank(bank.path); taught.seed = ([], [], []); taught._rebuild()   # learned samples only
for k, c in enumerate(cells):
    cell = sheet[k * CH:(k + 1) * CH]
    g = digits.segment(cell)
    c["glyphs"] = digits.describe(g) if g else None
    r = digits.read_cell(cell, c["row"], taught)
    c["read"] = None if r is None else r.text
    c["score"] = None if r is None else r.score
    f = next((x.feat for x in g or [] if x.kind == "digit" and x.feat), None)
    if k % 8 == 0 and f is not None:
        c["feat"], c["aspect"] = [round(float(x), 6) for x in f[0]], f[1]
cv2.imwrite(os.path.join(OUT, "cells.png"), sheet)
json.dump(cells, open(os.path.join(OUT, "cells.json"), "w"))
print("python reads", sum(c["read"] == c["text"] for c in cells), "of", N)
