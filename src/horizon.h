// ==========================================================================
// CYD GCS - artificial horizon (attitude indicator) for the TFT
//
// Renders into a rectangular region using a per-column sky/ground fill. The
// horizon is a rotated line: nose-up pushes it down, banking-right lifts the
// right end. On top we draw a pitch ladder, a bank scale with a moving pointer,
// and a fixed aircraft reference symbol.
//
// Every primitive is clipped to the widget rectangle (Liang-Barsky), so a steep
// pitch or a hard bank can never paint outside the box. The previous ladder
// code mirrored the right-hand endpoint vertically (sy used +dyu instead of
// -dyu), which drew each rung horizontally, displaced by 2*dyu*half: at any
// bank angle rungs and their labels leaked out over the data panel.
// ==========================================================================
#pragma once
#include <TFT_eSPI.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

struct HorizonStyle {
  uint16_t sky;      // sky fill
  uint16_t ground;   // ground fill
  uint16_t horizon;  // horizon line
  uint16_t ladder;   // pitch ladder + bank scale
  uint16_t symbol;   // fixed aircraft symbol
};

static inline HorizonStyle horizonDefaultStyle() {
  HorizonStyle s;
  s.sky     = 0x1A5B;   // deep sky blue
  s.ground  = 0x8245;   // earthy brown
  s.horizon = TFT_WHITE;
  s.ladder  = TFT_GREENYELLOW;
  s.symbol  = TFT_YELLOW;
  return s;
}

// ---- clipping --------------------------------------------------------------
// inclusive pixel bounds
struct HznClip { int x0, y0, x1, y1; };

static inline HznClip hznClipOf(int x, int y, int w, int h) {
  HznClip c; c.x0 = x; c.y0 = y; c.x1 = x + w - 1; c.y1 = y + h - 1;
  return c;
}
static inline bool hznInside(const HznClip &c, int x, int y) {
  return x >= c.x0 && x <= c.x1 && y >= c.y0 && y <= c.y1;
}

// Liang-Barsky segment clip: false = fully outside, otherwise the endpoints
// are moved onto the rectangle boundary.
static inline bool hznClipSeg(const HznClip &c, float &ax, float &ay, float &bx, float &by) {
  const float dx = bx - ax, dy = by - ay;
  float t0 = 0.0f, t1 = 1.0f;
  const float p[4] = { -dx, dx, -dy, dy };
  const float q[4] = { ax - (float)c.x0, (float)c.x1 - ax,
                       ay - (float)c.y0, (float)c.y1 - ay };
  for (int i = 0; i < 4; i++) {
    if (fabsf(p[i]) < 1e-6f) {
      if (q[i] < 0.0f) return false;            // parallel and outside
      continue;
    }
    const float r = q[i] / p[i];
    if (p[i] < 0.0f) { if (r > t1) return false; if (r > t0) t0 = r; }
    else             { if (r < t0) return false; if (r < t1) t1 = r; }
  }
  const float nx0 = ax + t0 * dx, ny0 = ay + t0 * dy;
  const float nx1 = ax + t1 * dx, ny1 = ay + t1 * dy;
  ax = nx0; ay = ny0; bx = nx1; by = ny1;
  return true;
}

// clipped line: the only way this file touches the panel outside the fills
static inline void hznLine(TFT_eSPI &tft, const HznClip &c,
                           float ax, float ay, float bx, float by, uint16_t col) {
  if (!hznClipSeg(c, ax, ay, bx, by)) return;
  tft.drawLine((int)lroundf(ax), (int)lroundf(ay),
               (int)lroundf(bx), (int)lroundf(by), col);
}

// clipped filled triangle (used by the bank pointer)
static inline void hznTri(TFT_eSPI &tft, const HznClip &c,
                          int x0, int y0, int x1, int y1, int x2, int y2, uint16_t col) {
  if (!hznInside(c, x0, y0) && !hznInside(c, x1, y1) && !hznInside(c, x2, y2)) return;
  tft.fillTriangle(x0, y0, x1, y1, x2, y2, col);
}

// pitchDeg: + = nose up.  rollDeg: + = bank right (right end of horizon lifts).
static void drawHorizon(TFT_eSPI &tft, int x0, int y0, int w, int h,
                        float pitchDeg, float rollDeg, const HorizonStyle &st) {
  const HznClip clip = hznClipOf(x0, y0, w, h);
  const int   cx = x0 + w / 2;
  const int   cy = y0 + h / 2;
  const float ppd = (float)h / 60.0f;                 // +/-30 deg fills the height
  const float r   = rollDeg * (float)M_PI / 180.0f;
  const float sr  = sinf(r), cr = cosf(r);
  const float slope = (fabsf(cr) < 1e-4f) ? 0.0f : (-sr / cr);   // dy per dx
  const float py = cy + pitchDeg * ppd;               // horizon y at x = cx

  // --- sky/ground column fill (clipped by construction) -------------------
  const int yBot = y0 + h;
  for (int x = x0; x < x0 + w; x++) {
    float yline = py + (x - cx) * slope;
    int yi = (int)lroundf(yline);
    int skyBot = yi;  if (skyBot > yBot) skyBot = yBot; if (skyBot < y0) skyBot = y0;
    int gndTop = yi;  if (gndTop < y0)   gndTop = y0;   if (gndTop > yBot) gndTop = yBot;
    if (skyBot > y0)     tft.fillRect(x, y0, 1, skyBot - y0, st.sky);
    if (gndTop < yBot)   tft.fillRect(x, gndTop, 1, yBot - gndTop, st.ground);
    if (yi >= y0 && yi < yBot) tft.drawPixel(x, yi, st.horizon);
  }

  // --- pitch ladder ------------------------------------------------------
  // ground-side normal n = (sin r, cos r); horizon-run direction d = (cos r, -sin r).
  // A rung is the segment  centre +/- d*half  - both ends share the SAME offset
  // along n, which is what keeps rungs parallel to the horizon at any bank.
  const float nx = sr,  ny = cr;
  const float dxu = cr, dyu = -sr;
  const float L = (float)w * 0.20f;                   // rung half-length
  for (int tp = -40; tp <= 40; tp += 10) {
    if (tp == 0) continue;                            // horizon line is drawn above
    const float dist = (pitchDeg - (float)tp) * ppd;  // + = below centre (ground side)
    if (fabsf(dist) > h * 0.95f) continue;            // far outside: skip the work
    const float ccx = cx + nx * dist, ccy = cy + ny * dist;
    const bool  major = (tp % 20 == 0);
    const float half  = major ? L : L * 0.55f;
    const float ex = ccx + dxu * half, ey = ccy + dyu * half;
    const float sx = ccx - dxu * half, sy = ccy - dyu * half;
    hznLine(tft, clip, sx, sy, ex, ey, st.ladder);
    if (major) {
      // notch pointing at the ground side + label at both ends
      hznLine(tft, clip, ccx + nx * 2, ccy + ny * 2, ccx + nx * 8, ccy + ny * 8, st.ladder);
      tft.setTextColor(st.ladder);
      tft.setTextDatum(MC_DATUM);
      const char *lab = (tp > 0) ? "-%d" : "%d";      // above horizon = negative pitch mark
      char buf[8];
      snprintf(buf, sizeof(buf), lab, abs(tp));
      if (hznInside(clip, (int)sx - 12, (int)sy - 5)) tft.drawString(buf, (int)sx - 12, (int)sy - 5, 1);
      if (hznInside(clip, (int)ex + 12, (int)ey - 5)) tft.drawString(buf, (int)ex + 12, (int)ey - 5, 1);
    }
  }

  // --- bank scale (fixed) + pointer (moves) ------------------------------
  const int R = (w < h ? w : h) / 2 - 6;              // arc radius from centre
  static const int ticks[] = { -60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60 };
  for (int i = 0; i < (int)(sizeof(ticks) / sizeof(ticks[0])); i++) {
    const float a  = (float)ticks[i] * (float)M_PI / 180.0f;  // 0 deg = wings level, up
    const float px = cx + sinf(a) * R;
    const float pyv = cy - cosf(a) * R;
    const float pl = (ticks[i] % 30 == 0) ? 6.0f : 4.0f;
    const float ux = sinf(a), uy = -cosf(a);                  // radial outward
    hznLine(tft, clip, px, pyv, px + ux * pl, pyv + uy * pl, st.ladder);
  }
  {
    const float a  = -r;                                       // horizon rotates, pointer does not
    const float px = cx + sinf(a) * (R - 8);
    const float pyv = cy - cosf(a) * (R - 8);
    const float ux = sinf(a), uy = -cosf(a);
    const float tx = -uy, ty = ux;                             // tangent
    hznTri(tft, clip,
           (int)(px + ux * 5),             (int)(pyv + uy * 5),
           (int)(px - ux * 2 + tx * 4),    (int)(pyv - uy * 2 + ty * 4),
           (int)(px - ux * 2 - tx * 4),    (int)(pyv - uy * 2 - ty * 4),
           st.symbol);
  }

  // --- fixed aircraft reference symbol -----------------------------------
  {
    const int wing = w / 5, drop = 6;
    if (cx - wing >= clip.x0 && cx + wing <= clip.x1 && cy - 2 >= clip.y0 && cy + drop <= clip.y1) {
      tft.drawFastHLine(cx - wing, cy, wing - 8, st.symbol);
      tft.drawFastHLine(cx + 8, cy, wing - 8, st.symbol);
      tft.drawFastVLine(cx - wing, cy, drop, st.symbol);
      tft.drawFastVLine(cx + wing, cy, drop, st.symbol);
      tft.fillCircle(cx, cy, 2, st.symbol);
    }
  }

  // --- frame -------------------------------------------------------------
  tft.drawRect(x0, y0, w, h, TFT_DARKGREY);
}