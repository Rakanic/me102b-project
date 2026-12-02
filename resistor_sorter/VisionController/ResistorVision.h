#pragma once
// Resistor colour-band reader for one QVGA RGB565 frame. Plain C++ (no Arduino code),
// so the same file runs on the ESP32-S3 and in the PC test (tools/vision_test.cpp).
//
// Per frame:
//  1. find the resistor body: the beige region, lying roughly horizontal, anywhere in y
//  2. fit its centre line (handles a small tilt) and its thickness
//  3. colour profile along the body: rows above and below the shiny centre line
//  4. body colour = median of the columns that look like plain body
//  5. columns that differ from the body are bands; each band gets the nearest palette
//     colour (band lightness scaled by 165/body lightness, as in calibration)
//  6. value: of the known values (the ones being sorted), the one whose colour code
//     (digit, digit, multiplier, gold) best fits 4 of the bands found, in either
//     direction. Extra segments (shadows at the end-cap steps) may be left out if weak.
// Colours are OpenCV 8-bit Lab (same as calibration), via a 64K lookup table.

#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "palette.h"

namespace rv {

constexpr int MAX_W = 320, MAX_H = 240;
constexpr int MAX_BANDS = 8;
constexpr int MAX_VALUES = 16;
constexpr int NUM_BANDS = 4;      // all the sorted resistors are 4-band, gold tolerance
constexpr float BODY_L = 165.0f;  // palette lightness is relative to this body lightness
constexpr float WL = 0.6f;        // lightness weight in colour distances (as in calibration)

struct Settings {
  float bandThr = 12;      // column differs from body by more than this = band
  float minContrast = 14;  // a used band weaker than this = faded, unreadable (faded part: ~13)
  float maxDist = 30;      // a used band this far from its colour = unknown resistor
  float maxDetour = 10;    // ... or this much further from its colour than from the nearest colour
  float minValueMargin = 6;// best value must fit this much better than the next value
  float dropMax = 26;      // only segments weaker than this may be left out (shadows ~14-22)
  float dropWeight = 0.5f; // cost of leaving a segment out, per unit of its contrast
  float missingGold = 12;  // cost of reading only the 3 colour bands (gold too faint to find)
  int capGap = 3;           // a segment this close to a body end may be a cap shadow (can be left out)
  int minLen = 50, maxLen = 130;     // body length (px)
  int minThick = 12, maxThick = 40;  // body thickness (px)
  float maxSlope = 0.6f;             // steepest tilt read (0.6 = 31 degrees)
};

struct Lab8 { uint8_t L, a, b; };

struct Band {
  int16_t x0, x1;
  int8_t colour;          // palette index
  float dist, margin;     // distance to that colour, and how much closer than the next
  float contrast;         // distance from the body colour (L relative, like the palette)
  float lab[3];           // measured (L relative to body)
};

struct Reading {
  bool found = false;      // a body was found
  bool complete = false;   // the whole body is inside the frame (bands were read)
  int x0 = 0, x1 = 0;      // body columns used for the profile
  int yTop = 0, yBot = 0;  // body rows
  float xc = 0, yc = 0, slope = 0;  // centre line: y = yc + slope * (x - xc)
  float body[3] = {0, 0, 0};
  int nBands = 0;
  Band bands[MAX_BANDS];
  int used[NUM_BANDS] = {0, 0, 0, 0};  // the 4 bands used, left to right
  float cost = 0, valueMargin = 0;     // fit of the chosen value, and how much better than the next
  int valueIdx = -1;       // index into the known values
  uint32_t ohms = 0;       // 0 = not readable
  const char *why = "";    // reason when not readable
};

// ---- colour conversion (matches OpenCV COLOR_RGB2Lab for 8-bit images) ----
inline float srgbToLinear(float c) { return c <= 0.04045f ? c / 12.92f : powf((c + 0.055f) / 1.055f, 2.4f); }
inline float labF(float t) { return t > 0.008856f ? cbrtf(t) : 7.787f * t + 16.0f / 116.0f; }
inline uint8_t sat8(float v) { return v < 0 ? 0 : v > 255 ? 255 : (uint8_t)(v + 0.5f); }

inline Lab8 rgbToLab(int r8, int g8, int b8) {
  float r = srgbToLinear(r8 / 255.0f), g = srgbToLinear(g8 / 255.0f), b = srgbToLinear(b8 / 255.0f);
  float X = (0.412453f * r + 0.357580f * g + 0.180423f * b) / 0.950456f;
  float Y = 0.212671f * r + 0.715160f * g + 0.072169f * b;
  float Z = (0.019334f * r + 0.119193f * g + 0.950227f * b) / 1.088754f;
  float fx = labF(X), fy = labF(Y), fz = labF(Z);
  float L = Y > 0.008856f ? 116.0f * fy - 16.0f : 903.3f * Y;
  return {sat8(L * 255.0f / 100.0f), sat8(500.0f * (fx - fy) + 128.0f), sat8(200.0f * (fy - fz) + 128.0f)};
}

// RGB565 expanded the same way as the camera's JPEG encoder (low bits zero),
// so on-board colours match the calibration snapshots.
inline void rgb565To888(uint16_t p, int &r, int &g, int &b) {
  r = (p >> 11) << 3;
  g = ((p >> 5) & 0x3F) << 2;
  b = (p & 0x1F) << 3;
}

class Reader {
 public:
  Settings S;

  // lut: 65536 * 3 bytes (PSRAM on the board). Takes ~0.2 s on the ESP32-S3.
  void begin(Lab8 *lut) {
    lut_ = lut;
    for (uint32_t p = 0; p < 65536; p++) {
      int r, g, b;
      rgb565To888(p, r, g, b);
      lut_[p] = rgbToLab(r, g, b);
      Lab8 c = lut_[p];
      bool beige = c.L > 90 && c.b > 145;               // resistor body colour (warm, fairly bright)
      bool dark = c.L < 60 && abs(c.a - 128) + abs(c.b - 128) < 20;  // black belt
      setBit(beigeBits_, p, beige);
      setBit(darkBits_, p, dark);
    }
  }

  // frame: RGB565, 2 bytes per pixel, high byte first (as the camera delivers it)
  void read(const uint8_t *frame, int w, int h, Reading &out) {
    out = Reading();
    f_ = frame; w_ = w; h_ = h;
    if (!findBody(out)) return;
    out.found = true;
    if (out.yTop <= 1 || out.yBot >= h - 2) { out.why = "body at the top/bottom edge"; return; }
    if (!profile(out)) return;
    out.complete = true;
    findBands(out);
    decode(out);
  }

  // The values to recognise (ohms). Returns false if one needs a colour missing from the palette.
  bool setValues(const uint32_t *ohms, int n) {
    nValues_ = 0;
    bool ok = true;
    int gold = gold_ = paletteIndex("gold");
    for (int i = 0; i < n && nValues_ < MAX_VALUES; i++) {
      uint32_t v = ohms[i];
      int m = 0;
      while (v >= 100) { v /= 10; m++; }
      int d1 = paletteIndex(DIGITS[v / 10]), d2 = paletteIndex(DIGITS[v % 10]), mm = paletteIndex(DIGITS[m]);
      if (v < 10 || d1 < 0 || d2 < 0 || mm < 0 || gold < 0) { ok = false; continue; }
      int8_t *c = code_[nValues_];
      c[0] = d1; c[1] = d2; c[2] = mm; c[3] = gold;
      values_[nValues_++] = ohms[i];
    }
    return ok;
  }

  static const char *colourName(int i) { return i >= 0 && i < N_PALETTE ? PALETTE_NAMES[i] : "?"; }

 private:
  Lab8 *lut_ = nullptr;
  uint32_t values_[MAX_VALUES];
  int8_t code_[MAX_VALUES][NUM_BANDS];
  int nValues_ = 0;
  int gold_ = -1;
  static constexpr const char *DIGITS[10] = {"black", "brown", "red", "orange", "yellow", "green", "blue", "violet", "grey", "white"};
  static int paletteIndex(const char *name) {
    for (int i = 0; i < N_PALETTE; i++) if (!strcmp(PALETTE_NAMES[i], name)) return i;
    return -1;
  }
  float bandDist_[MAX_BANDS][N_PALETTE];  // distance of each band to each palette colour
  uint8_t beigeBits_[8192], darkBits_[8192];
  const uint8_t *f_ = nullptr;
  int w_ = 0, h_ = 0;
  int16_t rowCount_[MAX_H], colCount_[MAX_W];

 public:  // per-column results of the last read, for debugging
  float prof_[MAX_W][3];
  bool valid_[MAX_W];
  int8_t label_[MAX_W];

 private:

  static void setBit(uint8_t *bits, uint32_t i, bool v) {
    if (v) bits[i >> 3] |= 1 << (i & 7); else bits[i >> 3] &= ~(1 << (i & 7));
  }
  static bool getBit(const uint8_t *bits, uint32_t i) { return bits[i >> 3] >> (i & 7) & 1; }
  uint16_t px(int x, int y) const { const uint8_t *q = f_ + 2 * (y * w_ + x); return (q[0] << 8) | q[1]; }
  bool beige(int x, int y) const { return getBit(beigeBits_, px(x, y)); }
  bool dark(int x, int y) const { return getBit(darkBits_, px(x, y)); }

  static float dist(const float *u, const float *v) {
    float dl = WL * (u[0] - v[0]), da = u[1] - v[1], db = u[2] - v[2];
    return sqrtf(dl * dl + da * da + db * db);
  }

  // 1. Body: the tallest run of rows with enough beige, then the columns in those rows
  bool findBody(Reading &o) {
    for (int y = 0; y < h_; y++) {
      int n = 0;
      for (int x = 0; x < w_; x += 2) n += beige(x, y);
      rowCount_[y] = n;
    }
    int bestA = -1, bestLen = 0, runA = -1, gap = 0;
    for (int y = 0; y <= h_; y++) {
      bool on = y < h_ && rowCount_[y] >= 12;  // >= ~24 px of beige in this row
      if (on) { if (runA < 0) runA = y; gap = 0; continue; }
      if (runA >= 0 && y < h_ && ++gap <= 1) continue;  // allow a 1-row gap
      if (runA >= 0) {
        int end = y - gap;  // last "on" row + 1
        if (end - runA > bestLen) { bestLen = end - runA; bestA = runA; }
        runA = -1; gap = 0;
      }
    }
    if (bestLen < S.minThick / 2) { o.why = "no body"; return false; }
    o.yTop = bestA; o.yBot = bestA + bestLen - 1;

    // Columns: beige in those rows; bands are not beige, so allow gaps up to 14 px
    memset(colCount_, 0, sizeof(colCount_));
    for (int y = o.yTop; y <= o.yBot; y++)
      for (int x = 0; x < w_; x++) colCount_[x] += beige(x, y);
    int xa = -1, xb = -1, bestW = 0;
    runA = -1; int last = -100;
    for (int x = 0; x <= w_; x++) {
      bool on = x < w_ && colCount_[x] >= 3;
      if (on) {
        if (runA < 0 || x - last > 15) {  // new run
          if (runA >= 0 && last - runA + 1 > bestW) { bestW = last - runA + 1; xa = runA; xb = last; }
          runA = x;
        }
        last = x;
      }
    }
    if (runA >= 0 && last - runA + 1 > bestW) { bestW = last - runA + 1; xa = runA; xb = last; }
    // x extent only: a tilted body is shorter across the image (checked along its axis below)
    if (bestW < S.minLen * 3 / 4 || bestW > S.maxLen) { o.why = "body length out of range"; return false; }
    o.x0 = xa; o.x1 = xb;

    // Centre line from the beige pixels near each end (tilt), thickness from the middle
    float sx = 0, sy = 0, sxx = 0, sxy = 0, n = 0;
    int thick[MAX_W], nt = 0;
    for (int x = xa; x <= xb; x++) {
      int cnt = 0; float ys = 0;
      for (int y = max0(o.yTop - 6); y <= min1(o.yBot + 6, h_ - 1); y++)
        if (beige(x, y)) { cnt++; ys += y; }
      if (cnt < 8) continue;  // band or end column
      float yc = ys / cnt;
      sx += x; sy += yc; sxx += (float)x * x; sxy += x * yc; n++;
      thick[nt++] = cnt;
    }
    if (n < 10) { o.why = "body too broken"; return false; }
    float mx = sx / n, my = sy / n, vx = sxx / n - mx * mx;
    o.slope = vx > 1 ? (sxy / n - mx * my) / vx : 0;
    o.xc = (xa + xb) / 2.0f;
    o.yc = my + o.slope * (o.xc - mx);

    // Refine for tilt: the rows found above miss a tilted body's ends (they sit higher
    // and lower than its middle), which cuts them off and flattens the slope. Re-measure
    // the extent and the centre line in a window that follows the current line, twice.
    const int win = S.maxThick / 2 + 4;
    for (int it = 0; it < 2; it++) {
      int lo = max0(xa - 40), hi = min1(xb + 40, w_ - 1);
      int ra = -1, last2 = -100, na = -1, nb = -1, bw = 0;
      for (int x = lo; x <= hi + 1; x++) {
        int cnt = 0;
        if (x <= hi) {
          int yl = (int)lineY(o, x);
          for (int y = max0(yl - win); y <= min1(yl + win, h_ - 1); y++) cnt += beige(x, y);
        }
        colCount_[x <= hi ? x : hi] = cnt;
        if (x <= hi && cnt >= 3) {
          if (ra < 0 || x - last2 > 15) {
            if (ra >= 0 && last2 - ra + 1 > bw) { bw = last2 - ra + 1; na = ra; nb = last2; }
            ra = x;
          }
          last2 = x;
        }
      }
      if (ra >= 0 && last2 - ra + 1 > bw) { bw = last2 - ra + 1; na = ra; nb = last2; }
      if (bw < S.minLen * 3 / 4 || bw > S.maxLen) break;  // keep the first estimate
      sx = sy = sxx = sxy = n = 0; nt = 0;
      for (int x = na; x <= nb; x++) {
        int cnt = 0; float ys = 0;
        int yl = (int)lineY(o, x);
        for (int y = max0(yl - win); y <= min1(yl + win, h_ - 1); y++)
          if (beige(x, y)) { cnt++; ys += y; }
        if (cnt < 8) continue;
        float ycol = ys / cnt;
        sx += x; sy += ycol; sxx += (float)x * x; sxy += x * ycol; n++;
        thick[nt++] = cnt;
      }
      if (n < 10) break;
      mx = sx / n; my = sy / n; vx = sxx / n - mx * mx;
      o.slope = vx > 1 ? (sxy / n - mx * my) / vx : 0;
      xa = na; xb = nb;
      o.x0 = xa; o.x1 = xb;
      o.xc = (xa + xb) / 2.0f;
      o.yc = my + o.slope * (o.xc - mx);
    }
    if (o.slope > S.maxSlope || o.slope < -S.maxSlope) { o.why = "body too tilted"; return false; }
    if (axisLen(o, xb - xa + 1) < S.minLen || axisLen(o, xb - xa + 1) > S.maxLen) { o.why = "body length out of range"; return false; }
    // a column crosses a tilted body on a slant: true thickness = vertical count * cos(angle)
    thickMid_ = (int)(median(thick, nt) / sqrtf(1 + o.slope * o.slope) + 0.5f);
    if (thickMid_ < S.minThick || thickMid_ > S.maxThick) { o.why = "body thickness out of range"; return false; }
    // the run of rows can include the leads' rows at a tilt; recompute the extent
    float half = thickMid_ / 2.0f, dy = o.slope * (xb - xa) / 2.0f;
    o.yTop = (int)(o.yc - half - fabsf(dy));
    o.yBot = (int)(o.yc + half + fabsf(dy) + 0.5f);
    return true;
  }
  int thickMid_ = 0;

  static int max0(int v) { return v < 0 ? 0 : v; }
  static int min1(int a, int b) { return a < b ? a : b; }
  static int median(int *v, int n) {  // small n: insertion sort
    for (int i = 1; i < n; i++) for (int j = i; j > 0 && v[j] < v[j - 1]; j--) { int t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
    return n ? v[n / 2] : 0;
  }
  static float medianf(float *v, int n) {
    for (int i = 1; i < n; i++) for (int j = i; j > 0 && v[j] < v[j - 1]; j--) { float t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
    return n ? v[n / 2] : 0;
  }

  float lineY(const Reading &o, float x) const { return o.yc + o.slope * (x - o.xc); }
  // length along the resistor's axis of a span of dx image columns
  static float axisLen(const Reading &o, int dx) { return dx * sqrtf(1 + o.slope * o.slope); }

  // 2-4. Profile along the centre line, skipping the shiny centre rows (|d| < 3).
  // Samples go across the body, perpendicular to its axis (bands are perpendicular to
  // the axis, so a tilted resistor is sampled along its bands, not across them).
  bool profile(Reading &o) {
    int dmax = thickMid_ / 2 - 3;
    if (dmax < 4) dmax = 4;
    float inv = 1.0f / sqrtf(1 + o.slope * o.slope);
    float nx = -o.slope * inv, ny = inv;  // unit normal to the axis
    int first = -1, lastValid = -1;
    for (int x = o.x0; x <= o.x1; x++) {
      float cy = lineY(o, x);
      float s[3] = {0, 0, 0};
      int n = 0, darkRows = 0;
      for (int d = 3; d <= dmax; d++) {
        for (int sgn = -1; sgn <= 1; sgn += 2) {
          int sx = (int)lroundf(x + sgn * d * nx), y = (int)lroundf(cy + sgn * d * ny);
          if (y < 0 || y >= h_ || sx < 0 || sx >= w_) { darkRows++; continue; }
          if (dark(sx, y)) darkRows++;
          Lab8 c = lut_[px(sx, y)];
          s[0] += c.L; s[1] += c.a; s[2] += c.b; n++;
        }
      }
      // valid = the sampled rows are on the resistor (not past the tapered ends)
      valid_[x] = darkRows == 0;
      for (int c = 0; c < 3; c++) prof_[x][c] = n ? s[c] / n : 0;
    }
    // the longest unbroken run of valid columns (a stray bright speck past the end
    // of the resistor can make a lone column look valid)
    for (int x = o.x0, runA = -1; x <= o.x1 + 1; x++) {
      if (x <= o.x1 && valid_[x]) { if (runA < 0) runA = x; continue; }
      if (runA >= 0 && x - runA > lastValid - first + 1) { first = runA; lastValid = x - 1; }
      runA = -1;
    }
    if (first < 0 || axisLen(o, lastValid - first + 1) < S.minLen) { o.why = "body ends not clear"; return false; }
    o.x0 = first; o.x1 = lastValid;

    // body colour: median of columns that look like plain body (warm, light)
    static float L[MAX_W], A[MAX_W], B[MAX_W];
    int n = 0;
    for (int x = o.x0; x <= o.x1; x++) {
      const float *p = prof_[x];
      if (valid_[x] && p[0] > 110 && fabsf(p[1] - 120) <= 9 && fabsf(p[2] - 160) <= 14) {
        L[n] = p[0]; A[n] = p[1]; B[n] = p[2]; n++;
      }
    }
    if (n < 8) { o.why = "no plain body colour"; return false; }
    o.body[0] = medianf(L, n); o.body[1] = medianf(A, n); o.body[2] = medianf(B, n);

    // The end caps taper and get darker towards the tip.
    // Walk in from each end over that shading: it gets steadily lighter going inwards.
    // Stop at plain body, at a coloured column, or where it gets darker again (a band).
    int a = o.x0, b = o.x1;
    while (a < b && isTaper(a, a + 1, o.body)) a++;
    while (b > a && isTaper(b, b - 1, o.body)) b--;
    if (axisLen(o, b - a + 1) < S.minLen * 3 / 4) { o.why = "body ends not clear"; return false; }
    o.x0 = a; o.x1 = b;
    return true;
  }

  // nearest palette colour for a measured colour (raw L); fills dist/margin
  int classify(const float *raw, const float *body, float rel[3], float &best, float &second) const {
    rel[0] = raw[0] * BODY_L / body[0]; rel[1] = raw[1]; rel[2] = raw[2];
    int bi = -1; best = second = 1e9f;
    for (int i = 0; i < N_PALETTE; i++) {
      float p[3] = {(float)PALETTE_LAB[i][0], (float)PALETTE_LAB[i][1], (float)PALETTE_LAB[i][2]};
      float d = dist(rel, p);
      if (d < best) { second = best; best = d; bi = i; }
      else if (d < second) second = d;
    }
    return bi;
  }

  bool isTaper(int x, int inner, const float *body) const {
    const float *p = prof_[x];
    if (isBody(p, body)) return false;
    // darker than the body, the body's red-green hue (dark pixels lose their yellow,
    // so b is not checked), and not darker than the next column inwards
    return fabsf(p[1] - body[1]) < 8 && p[0] < body[0] && prof_[inner][0] >= p[0] - 2;
  }

  bool isBody(const float *p, const float *body) const {
    if (dist(p, body) < S.bandThr) return true;
    // specular glint: brighter than the body, not more yellow, about the same hue
    return p[0] > body[0] + 8 && p[2] < body[2] + 10 && fabsf(p[1] - body[1]) < 15;
  }

  // 5. Bands = runs of non-body columns; a run is split where its colour changes
  void findBands(Reading &o) {
    for (int x = o.x0; x <= o.x1; x++) {
      if (isBody(prof_[x], o.body)) { label_[x] = -1; continue; }
      float rel[3], b, s;
      label_[x] = (int8_t)classify(prof_[x], o.body, rel, b, s);
    }
    // a lone column between two equal labels takes their label
    for (int x = o.x0 + 1; x < o.x1; x++)
      if (label_[x - 1] == label_[x + 1] && label_[x] != label_[x - 1]) label_[x] = label_[x - 1];

    o.nBands = 0;
    int x = o.x0;
    while (x <= o.x1) {
      if (label_[x] < 0) { x++; continue; }
      int a = x;
      while (x <= o.x1 && label_[x] >= 0) x++;
      int b = x - 1;  // non-body run a..b
      // split into sub-runs of one label that are >= 3 columns wide
      int cuts[MAX_BANDS + 1], nc = 0, s = a;
      cuts[nc++] = a;
      for (int i = a + 1; i <= b; i++) {
        if (label_[i] == label_[s]) continue;
        int j = i; while (j <= b && label_[j] == label_[i]) j++;
        if (i - s >= 3 && j - i >= 3 && nc < MAX_BANDS) cuts[nc++] = i;
        s = i;
      }
      cuts[nc] = b + 1;
      for (int k = 0; k < nc; k++) addBand(o, cuts[k], cuts[k + 1] - 1);
    }
  }

  void addBand(Reading &o, int a, int b) {
    if (b - a + 1 < 2 || o.nBands >= MAX_BANDS) return;  // 1 px: edge blur or noise
    // colour from the band's core: drop one edge column each side when it is wide enough
    int ca = b - a + 1 >= 4 ? a + 1 : a, cb = b - a + 1 >= 4 ? b - 1 : b;
    float raw[3] = {0, 0, 0};
    for (int x = ca; x <= cb; x++) for (int c = 0; c < 3; c++) raw[c] += prof_[x][c];
    for (int c = 0; c < 3; c++) raw[c] /= (cb - ca + 1);
    Band &B = o.bands[o.nBands++];
    float best, second;
    B.x0 = a; B.x1 = b;
    B.colour = (int8_t)classify(raw, o.body, B.lab, best, second);
    B.dist = best; B.margin = second - best;
    float bodyRel[3] = {BODY_L, o.body[1], o.body[2]};
    B.contrast = dist(B.lab, bodyRel);
    for (int i = 0; i < N_PALETTE; i++) {
      float q[3] = {(float)PALETTE_LAB[i][0], (float)PALETTE_LAB[i][1], (float)PALETTE_LAB[i][2]};
      bandDist_[o.nBands - 1][i] = dist(B.lab, q);
    }
  }

  // 6. Value: try every way of taking 4 of the segments (in order) against every known
  // value in both directions, and every way of taking 3 against its colour bands alone
  // (all values end in gold; a blurred or shadowed gold band may not be found).
  // cost = colour distances + a charge for each segment left out (+ missingGold for 3).
  void decode(Reading &o) {
    int n = o.nBands;
    if (n < NUM_BANDS - 1) { o.why = "fewer than 4 bands"; return; }
    if (nValues_ == 0) { o.why = "no values set"; return; }
    float best = 1e9f, second = 1e9f;
    int bestV = -1, bestK = 0, bestDir = 0, bestSel[NUM_BANDS] = {-1, -1, -1, -1};
    int sel[NUM_BANDS];
    for (int k = NUM_BANDS; k >= NUM_BANDS - 1; k--) {
      if (n < k) continue;
      // enumerate increasing index tuples of length k
      for (int i = 0; i < k; i++) sel[i] = i;
      for (;;) {
        float drop = k < NUM_BANDS ? S.missingGold : 0;
        bool ok = true;
        for (int i = 0, j = 0; i < n; i++) {
          if (j < k && sel[j] == i) { j++; continue; }
          // A strong segment is a real band and can't be left out, except a gold-coloured one
          // inside the resistor (gold is only ever the end band: a shadow at a cap step),
          // or one right at a body end (the cap's shadow).
          const Band &B = o.bands[i];
          bool shadow = B.colour == gold_ && i > 0 && i < n - 1;
          bool capEnd = (i == 0 && B.x0 - o.x0 <= S.capGap) || (i == n - 1 && o.x1 - B.x1 <= S.capGap);
          if (B.contrast > S.dropMax && !shadow && !capEnd) { ok = false; break; }
          drop += S.dropWeight * (B.contrast < S.dropMax ? B.contrast : S.dropMax);
        }
        if (ok) {
          for (int v = 0; v < nValues_; v++) {
            for (int dir = 0; dir < 2; dir++) {  // dir 1: gold on the left, read right to left
              float c = drop;
              for (int t = 0; t < k; t++) c += bandDist_[sel[t]][codeAt(v, k, dir, t)];
              if (c < best) {
                if (v != bestV) second = best;
                best = c; bestV = v; bestK = k; bestDir = dir;
                for (int t = 0; t < NUM_BANDS; t++) bestSel[t] = t < k ? sel[t] : -1;
              } else if (v != bestV && c < second) {
                second = c;
              }
            }
          }
        }
        // next tuple
        int i = k - 1;
        while (i >= 0 && sel[i] == n - k + i) i--;
        if (i < 0) break;
        sel[i]++;
        for (int j = i + 1; j < k; j++) sel[j] = sel[j - 1] + 1;
      }
    }
    if (bestV < 0) { o.why = "too many strong bands"; return; }
    o.valueIdx = bestV; o.cost = best; o.valueMargin = second - best;
    memcpy(o.used, bestSel, sizeof(bestSel));

    // the chosen value must really fit: each used band close to its colour, and clear
    for (int t = 0; t < bestK; t++) {
      const Band &B = o.bands[bestSel[t]];
      float d = bandDist_[bestSel[t]][codeAt(bestV, bestK, bestDir, t)];
      if (B.contrast < S.minContrast) { o.why = "faint band"; return; }
      if (d > S.maxDist || d - B.dist > S.maxDetour) { o.why = "colours don't match a known value"; return; }
    }
    if (o.valueMargin < S.minValueMargin) { o.why = "two values fit about equally"; return; }
    o.ohms = values_[bestV];
    o.why = "";
  }

  // Colour of the t-th used band (left to right) for value v read with k bands in direction
  // dir. With k = 3 the gold band is missing: dir 0 reads d1 d2 mult, dir 1 mult d2 d1.
  int codeAt(int v, int k, int dir, int t) const {
    return dir ? code_[v][k - 1 - t] : code_[v][t];
  }
};

}  // namespace rv
