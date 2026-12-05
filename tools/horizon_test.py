#!/usr/bin/env python3
"""Geometry regression test for src/horizon.h.

Ports drawHorizon() to Python against a recording TFT mock and sweeps the whole
attitude envelope, asserting that NO primitive lands outside the widget
rectangle. Also asserts the pitch-ladder rungs stay parallel to the horizon.

The bug this guards: the rung's right-hand endpoint used +dyu instead of -dyu,
so at any bank the rungs were drawn horizontally, displaced by 2*dyu*half, and
their labels leaked out over the HUD data panel (there was no hard clip either).
"""
import math

X0, Y0, W, H = 4, 26, 148, 148
X1, Y1 = X0 + W - 1, Y0 + H - 1


class MockTft:
    """records everything drawHorizon() emits"""

    def __init__(self):
        self.ops = []
        self.datum = None

    def fillRect(self, x, y, w, h, c):
        self.ops.append(("fillRect", x, y, x + w - 1, y + h - 1))

    def drawPixel(self, x, y, c):
        self.ops.append(("pixel", x, y, x, y))

    def drawLine(self, x0, y0, x1, y1, c):
        self.ops.append(("line", x0, y0, x1, y1))

    def fillTriangle(self, x0, y0, x1, y1, x2, y2, c):
        self.ops.append(("tri", x0, y0, x2, y2))

    def drawRect(self, x, y, w, h, c):
        self.ops.append(("frame", x, y, x + w - 1, y + h - 1))

    def drawFastHLine(self, x, y, w, c):
        self.ops.append(("line", x, y, x + w - 1, y))

    def drawFastVLine(self, x, y, h, c):
        self.ops.append(("line", x, y, x, y + h - 1))

    def fillCircle(self, x, y, r, c):
        self.ops.append(("circle", x - r, y - r, x + r, y + r))

    def setTextColor(self, *a):
        pass

    def setTextDatum(self, d):
        self.datum = d

    def drawString(self, s, x, y, f):
        self.ops.append(("text:" + str(s), x, y, x, y))


def clip_seg(ax, ay, bx, by):
    """Liang-Barsky, same as hznClipSeg()"""
    dx, dy = bx - ax, by - ay
    t0, t1 = 0.0, 1.0
    p = (-dx, dx, -dy, dy)
    q = (ax - X0, X1 - ax, ay - Y0, Y1 - ay)
    for i in range(4):
        if abs(p[i]) < 1e-6:
            if q[i] < 0:
                return None
            continue
        r = q[i] / p[i]
        if p[i] < 0:
            if r > t1:
                return None
            if r > t0:
                t0 = r
        else:
            if r < t0:
                return None
            if r < t1:
                t1 = r
    return (ax + t0 * dx, ay + t0 * dy, ax + t1 * dx, ay + t1 * dy)


def inside_pt(x, y):
    return X0 <= x <= X1 and Y0 <= y <= Y1


def draw_horizon(tft, pitch, roll, buggy=False):
    cx, cy = X0 + W // 2, Y0 + H // 2
    ppd = H / 60.0
    r = math.radians(roll)
    sr, cr = math.sin(r), math.cos(r)
    slope = 0.0 if abs(cr) < 1e-4 else (-sr / cr)
    py = cy + pitch * ppd

    # sky/ground column fill
    for x in range(X0, X0 + W):
        yi = round(py + (x - cx) * slope)
        sky_bot = min(max(yi, Y0), Y1 + 1)
        gnd_top = min(max(yi, Y0), Y1 + 1)
        if sky_bot > Y0:
            tft.fillRect(x, Y0, 1, sky_bot - Y0, 0)
        if gnd_top < Y1 + 1:
            tft.fillRect(x, gnd_top, 1, (Y1 + 1) - gnd_top, 0)
        if Y0 <= yi < Y1 + 1:
            tft.drawPixel(x, yi, 0)

    # pitch ladder
    nx, ny = sr, cr
    dxu, dyu = cr, -sr
    L = W * 0.20
    rungs = []
    for tp in range(-40, 41, 10):
        if tp == 0:
            continue
        dist = (pitch - tp) * ppd
        if abs(dist) > H * 0.95:
            continue
        ccx, ccy = cx + nx * dist, cy + ny * dist
        major = tp % 20 == 0
        half = L if major else L * 0.55
        ex, ey = ccx + dxu * half, ccy + dyu * half
        # the ORIGINAL firmware line is reproduced with buggy=True
        sx, sy = (ccx - dxu * half, ccy + dyu * half) if buggy \
            else (ccx - dxu * half, ccy - dyu * half)
        if buggy:
            # the original had no clip at all
            tft.drawLine(round(sx), round(sy), round(ex), round(ey), 0)
        else:
            seg = clip_seg(sx, sy, ex, ey)
            if seg:
                tft.drawLine(round(seg[0]), round(seg[1]), round(seg[2]), round(seg[3]), 0)
                rungs.append((seg[2] - seg[0], seg[3] - seg[1]))
        if major:
            n = clip_seg(ccx + nx * 2, ccy + ny * 2, ccx + nx * 8, ccy + ny * 8)
            if n:
                tft.drawLine(round(n[0]), round(n[1]), round(n[2]), round(n[3]), 0)
            lab = ("-%d" if tp > 0 else "%d") % abs(tp)
            if buggy:                     # original: labels were never clipped
                tft.drawString(lab, int(sx) - 10, int(sy) - 6, 1)
            else:
                if inside_pt(int(sx) - 12, int(sy) - 5):
                    tft.drawString(lab, int(sx) - 12, int(sy) - 5, 1)
                if inside_pt(int(ex) + 12, int(ey) - 5):
                    tft.drawString(lab, int(ex) + 12, int(ey) - 5, 1)

    # bank scale + pointer
    R = min(W, H) // 2 - 6
    for t in (-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60):
        a = math.radians(t)
        px, pyv = cx + math.sin(a) * R, cy - math.cos(a) * R
        pl = 6.0 if t % 30 == 0 else 4.0
        ux, uy = math.sin(a), -math.cos(a)
        seg = clip_seg(px, pyv, px + ux * pl, pyv + uy * pl)
        if seg:
            tft.drawLine(round(seg[0]), round(seg[1]), round(seg[2]), round(seg[3]), 0)
    a = -r
    px, pyv = cx + math.sin(a) * (R - 8), cy - math.cos(a) * (R - 8)
    ux, uy = math.sin(a), -math.cos(a)
    tx, ty = -uy, ux
    pts = [(px + ux * 5, pyv + uy * 5),
           (px - ux * 2 + tx * 4, pyv - uy * 2 + ty * 4),
           (px - ux * 2 - tx * 4, pyv - uy * 2 - ty * 4)]
    if any(inside_pt(int(x), int(y)) for x, y in pts):
        tft.fillTriangle(int(pts[0][0]), int(pts[0][1]), int(pts[1][0]), int(pts[1][1]),
                         int(pts[2][0]), int(pts[2][1]), 0)

    # aircraft symbol
    wing, drop = W // 5, 6
    if cx - wing >= X0 and cx + wing <= X1 and cy - 2 >= Y0 and cy + drop <= Y1:
        tft.drawFastHLine(cx - wing, cy, wing - 8, 0)
        tft.drawFastHLine(cx + 8, cy, wing - 8, 0)
        tft.drawFastVLine(cx - wing, cy, drop, 0)
        tft.drawFastVLine(cx + wing, cy, drop, 0)
        tft.fillCircle(cx, cy, 2, 0)

    tft.drawRect(X0, Y0, W, H, 0)
    return rungs


def outside(ops):
    bad = []
    for op in ops:
        _, ax, ay, bx, by = op
        if not (inside_pt(ax, ay) and inside_pt(bx, by)):
            bad.append(op)
    return bad


def main():
    fails = 0

    def chk(name, cond, detail=""):
        nonlocal fails
        print(("PASS " if cond else "FAIL ") + name + ("  " + detail if detail else ""))
        fails += 0 if cond else 1

    worst = None
    for pitch in range(-90, 91, 3):
        for roll in range(-180, 181, 5):
            tft = MockTft()
            draw_horizon(tft, pitch, roll)
            bad = outside(tft.ops)
            if bad and worst is None:
                worst = (pitch, roll, bad[:3])
    chk("no primitive escapes the widget (61x73 attitude sweep)", worst is None,
        "" if worst is None else "pitch %d roll %d: %s" % (worst[0], worst[1], worst[2]))

    # rungs must stay parallel to the horizon at any bank angle
    ok, detail = True, ""
    for roll in (10, 30, 45, -20, -60, 90):
        r = math.radians(roll)
        want = (math.cos(r), -math.sin(r))
        rungs = draw_horizon(MockTft(), 0.0, roll)
        for dx, dy in rungs:
            n = math.hypot(dx, dy)
            if n < 1e-6:
                continue
            dot = (dx * want[0] + dy * want[1]) / n
            if dot < 0.999:
                ok = False
                detail = "roll %d: dot=%.3f" % (roll, dot)
                break
        if not ok:
            break
    chk("ladder rungs parallel to the horizon at all bank angles", ok, detail)

    # sanity: the test really can catch the original +dyu bug (unclipped lines
    # and labels) somewhere in the attitude envelope
    hit = None
    for pitch in range(-40, 41, 5):
        for roll in range(-60, 61, 5):
            tft = MockTft()
            draw_horizon(tft, pitch, roll, buggy=True)
            if outside(tft.ops):
                hit = (pitch, roll, outside(tft.ops)[0])
                break
        if hit:
            break
    chk("test detects the original +dyu bug", hit is not None,
        "e.g. pitch %s roll %s -> %s" % (hit[0], hit[1], hit[2]) if hit else "not caught")

    print()
    print("ALL PASS - horizon geometry stays inside its box"
          if fails == 0 else "%d FAILURE(S)" % fails)
    return 1 if fails else 0


if __name__ == "__main__":
    raise SystemExit(main())