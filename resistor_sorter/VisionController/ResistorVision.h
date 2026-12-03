#pragma once

#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "palette.h"

namespace rv {

constexpr int MAX_W = 320, MAX_H = 240;
constexpr int MAX_BANDS = 8;
constexpr int MAX_VALUES = 16;
constexpr int NUM_BANDS = 4;
constexpr float BODY_L = 165.0f;
constexpr float WL = 0.6f;

struct Settings {
  float bandThr = 12;
  float minContrast = 14;
  float maxDist = 30;
  float maxDetour = 10;
  float minValueMargin = 6;
  float dropMax = 26;
  float dropWeight = 0.5f;
  float missingGold = 12;
  int capGap = 3;
  int maxDarkBand = 8, minBodyRun = 10;
  int minLen = 50, maxLen = 130;
  int minThick = 12, maxThick = 40;
  float maxSlope = 0.6f;
};

struct Lab8 { uint8_t L, a, b; };

struct Band {
  int16_t x0, x1;
  int8_t colour;
  float dist, margin;
  float contrast;
  float lab[3];
};

struct Reading {
  bool found = false;
  bool complete = false;
  int x0 = 0, x1 = 0;
  int yTop = 0, yBot = 0;
  float xc = 0, yc = 0, slope = 0;
  float body[3] = {0, 0, 0};
  int nBands = 0;
  Band bands[MAX_BANDS];
  int used[NUM_BANDS] = {0, 0, 0, 0};
  float cost = 0, valueMargin = 0;
  int valueIdx = -1;
  uint32_t ohms = 0;
  const char *why = "";
};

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

inline void rgb565To888(uint16_t p, int &r, int &g, int &b) {
  r = (p >> 11) << 3;
  g = ((p >> 5) & 0x3F) << 2;
  b = (p & 0x1F) << 3;
}

class Reader {
 public:
  Settings S;

  float prof_[MAX_W][3];
  bool valid_[MAX_W];
  int8_t label_[MAX_W];

  void begin(Lab8 *lut) {
    lut_ = lut;
    for (uint32_t p = 0; p < 65536; p++) {
      int r, g, b;
      rgb565To888(p, r, g, b);
      lut_[p] = rgbToLab(r, g, b);
      Lab8 c = lut_[p];
      setBit(beigeBits_, p, c.L > 90 && c.b > 145);
      setBit(darkBits_, p, c.L < 60 && abs(c.a - 128) + abs(c.b - 128) < 20);
    }
  }

  void read(const uint8_t *frame, int w, int h, Reading &out) {
    out = Reading();
    f_ = frame;
    w_ = w;
    h_ = h;
    if (!findBody(out)) return;
    out.found = true;
    if (out.yTop <= 1 || out.yBot >= h - 2) {
      out.why = "body at the top/bottom edge";
      return;
    }
    if (!profile(out)) return;
    out.complete = true;
    findBands(out);
    decode(out);
  }

  bool setValues(const uint32_t *ohms, int n) {
    nValues_ = 0;
    bool ok = true;
    int gold = gold_ = paletteIndex("gold");
    black_ = paletteIndex("black");
    brown_ = paletteIndex("brown");
    for (int i = 0; i < n && nValues_ < MAX_VALUES; i++) {
      uint32_t v = ohms[i];
      int m = 0;
      while (v >= 100) { v /= 10; m++; }
      int d1 = paletteIndex(DIGITS[v / 10]), d2 = paletteIndex(DIGITS[v % 10]), mm = paletteIndex(DIGITS[m]);
      if (v < 10 || d1 < 0 || d2 < 0 || mm < 0 || gold < 0) { ok = false; continue; }
      int8_t *c = code_[nValues_];
      c[0] = d1;
      c[1] = d2;
      c[2] = mm;
      c[3] = gold;
      values_[nValues_++] = ohms[i];
    }
    return ok;
  }

  static const char *colourName(int i) { return i >= 0 && i < N_PALETTE ? PALETTE_NAMES[i] : "?"; }

 private:
  static constexpr const char *DIGITS[10] = {"black", "brown", "red", "orange", "yellow", "green", "blue", "violet", "grey", "white"};

  Lab8 *lut_ = nullptr;
  uint32_t values_[MAX_VALUES];
  int8_t code_[MAX_VALUES][NUM_BANDS];
  int nValues_ = 0;
  int gold_ = -1, black_ = -1, brown_ = -1;
  float bandDist_[MAX_BANDS][N_PALETTE];
  uint8_t beigeBits_[8192], darkBits_[8192];
  const uint8_t *f_ = nullptr;
  int w_ = 0, h_ = 0;
  int16_t rowCount_[MAX_H], colCount_[MAX_W];
  int thickMid_ = 0;

  static int paletteIndex(const char *name) {
    for (int i = 0; i < N_PALETTE; i++)
      if (!strcmp(PALETTE_NAMES[i], name)) return i;
    return -1;
  }

  static void setBit(uint8_t *bits, uint32_t i, bool v) {
    if (v) bits[i >> 3] |= 1 << (i & 7);
    else bits[i >> 3] &= ~(1 << (i & 7));
  }
  static bool getBit(const uint8_t *bits, uint32_t i) { return bits[i >> 3] >> (i & 7) & 1; }

  uint16_t px(int x, int y) const {
    const uint8_t *q = f_ + 2 * (y * w_ + x);
    return (q[0] << 8) | q[1];
  }
  bool beige(int x, int y) const { return getBit(beigeBits_, px(x, y)); }
  bool dark(int x, int y) const { return getBit(darkBits_, px(x, y)); }

  static float dist(const float *u, const float *v) {
    float dl = WL * (u[0] - v[0]), da = u[1] - v[1], db = u[2] - v[2];
    return sqrtf(dl * dl + da * da + db * db);
  }

  static int max0(int v) { return v < 0 ? 0 : v; }
  static int min1(int a, int b) { return a < b ? a : b; }

  static int median(int *v, int n) {
    for (int i = 1; i < n; i++)
      for (int j = i; j > 0 && v[j] < v[j - 1]; j--) { int t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
    return n ? v[n / 2] : 0;
  }

  static float medianf(float *v, int n) {
    for (int i = 1; i < n; i++)
      for (int j = i; j > 0 && v[j] < v[j - 1]; j--) { float t = v[j]; v[j] = v[j - 1]; v[j - 1] = t; }
    return n ? v[n / 2] : 0;
  }

  float lineY(const Reading &o, float x) const { return o.yc + o.slope * (x - o.xc); }
  static float axisLen(const Reading &o, int dx) { return dx * sqrtf(1 + o.slope * o.slope); }

  bool findBody(Reading &o) {
    for (int y = 0; y < h_; y++) {
      int n = 0;
      for (int x = 0; x < w_; x += 2) n += beige(x, y);
      rowCount_[y] = n;
    }

    int bestA = -1, bestLen = 0, runA = -1, gap = 0;
    for (int y = 0; y <= h_; y++) {
      bool on = y < h_ && rowCount_[y] >= 12;
      if (on) {
        if (runA < 0) runA = y;
        gap = 0;
        continue;
      }
      if (runA >= 0 && y < h_ && ++gap <= 1) continue;
      if (runA >= 0) {
        int end = y - gap;
        if (end - runA > bestLen) { bestLen = end - runA; bestA = runA; }
        runA = -1;
        gap = 0;
      }
    }
    if (bestLen < S.minThick / 2) { o.why = "no body"; return false; }
    o.yTop = bestA;
    o.yBot = bestA + bestLen - 1;

    memset(colCount_, 0, sizeof(colCount_));
    for (int y = o.yTop; y <= o.yBot; y++)
      for (int x = 0; x < w_; x++) colCount_[x] += beige(x, y);

    int xa = -1, xb = -1, bestW = 0;
    runA = -1;
    int last = -100;
    for (int x = 0; x <= w_; x++) {
      bool on = x < w_ && colCount_[x] >= 3;
      if (!on) continue;
      if (runA < 0 || x - last > 15) {
        if (runA >= 0 && last - runA + 1 > bestW) { bestW = last - runA + 1; xa = runA; xb = last; }
        runA = x;
      }
      last = x;
    }
    if (runA >= 0 && last - runA + 1 > bestW) { bestW = last - runA + 1; xa = runA; xb = last; }
    if (bestW < S.minLen * 3 / 4 || bestW > S.maxLen) { o.why = "body length out of range"; return false; }
    o.x0 = xa;
    o.x1 = xb;

    float sx = 0, sy = 0, sxx = 0, sxy = 0, n = 0;
    int thick[MAX_W], nt = 0;
    for (int x = xa; x <= xb; x++) {
      int cnt = 0;
      float ys = 0;
      for (int y = max0(o.yTop - 6); y <= min1(o.yBot + 6, h_ - 1); y++)
        if (beige(x, y)) { cnt++; ys += y; }
      if (cnt < 8) continue;
      float yc = ys / cnt;
      sx += x; sy += yc; sxx += (float)x * x; sxy += x * yc; n++;
      thick[nt++] = cnt;
    }
    if (n < 10) { o.why = "body too broken"; return false; }
    float mx = sx / n, my = sy / n, vx = sxx / n - mx * mx;
    o.slope = vx > 1 ? (sxy / n - mx * my) / vx : 0;
    o.xc = (xa + xb) / 2.0f;
    o.yc = my + o.slope * (o.xc - mx);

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
      if (bw < S.minLen * 3 / 4 || bw > S.maxLen) break;

      sx = sy = sxx = sxy = n = 0;
      nt = 0;
      for (int x = na; x <= nb; x++) {
        int cnt = 0;
        float ys = 0;
        int yl = (int)lineY(o, x);
        for (int y = max0(yl - win); y <= min1(yl + win, h_ - 1); y++)
          if (beige(x, y)) { cnt++; ys += y; }
        if (cnt < 8) continue;
        float ycol = ys / cnt;
        sx += x; sy += ycol; sxx += (float)x * x; sxy += x * ycol; n++;
        thick[nt++] = cnt;
      }
      if (n < 10) break;
      mx = sx / n;
      my = sy / n;
      vx = sxx / n - mx * mx;
      o.slope = vx > 1 ? (sxy / n - mx * my) / vx : 0;
      xa = na;
      xb = nb;
      o.x0 = xa;
      o.x1 = xb;
      o.xc = (xa + xb) / 2.0f;
      o.yc = my + o.slope * (o.xc - mx);
    }

    if (o.slope > S.maxSlope || o.slope < -S.maxSlope) { o.why = "body too tilted"; return false; }
    if (axisLen(o, xb - xa + 1) < S.minLen || axisLen(o, xb - xa + 1) > S.maxLen) { o.why = "body length out of range"; return false; }
    thickMid_ = (int)(median(thick, nt) / sqrtf(1 + o.slope * o.slope) + 0.5f);
    if (thickMid_ < S.minThick || thickMid_ > S.maxThick) { o.why = "body thickness out of range"; return false; }

    float half = thickMid_ / 2.0f, dy = o.slope * (xb - xa) / 2.0f;
    o.yTop = (int)(o.yc - half - fabsf(dy));
    o.yBot = (int)(o.yc + half + fabsf(dy) + 0.5f);
    return true;
  }

  bool profile(Reading &o) {
    int dmax = thickMid_ / 2 - 3;
    if (dmax < 4) dmax = 4;
    float inv = 1.0f / sqrtf(1 + o.slope * o.slope);
    float nx = -o.slope * inv, ny = inv;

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
          s[0] += c.L; s[1] += c.a; s[2] += c.b;
          n++;
        }
      }
      valid_[x] = darkRows == 0;
      for (int c = 0; c < 3; c++) prof_[x][c] = n ? s[c] / n : 0;
    }

    bridgeDarkBands(o);

    int first = -1, lastValid = -1;
    for (int x = o.x0, runA = -1; x <= o.x1 + 1; x++) {
      if (x <= o.x1 && valid_[x]) {
        if (runA < 0) runA = x;
        continue;
      }
      if (runA >= 0 && x - runA > lastValid - first + 1) { first = runA; lastValid = x - 1; }
      runA = -1;
    }
    if (first < 0 || axisLen(o, lastValid - first + 1) < S.minLen) { o.why = "body ends not clear"; return false; }
    o.x0 = first;
    o.x1 = lastValid;

    static float L[MAX_W], A[MAX_W], B[MAX_W];
    int n = 0;
    for (int x = o.x0; x <= o.x1; x++) {
      const float *p = prof_[x];
      if (valid_[x] && p[0] > 110 && fabsf(p[1] - 120) <= 9 && fabsf(p[2] - 160) <= 14) {
        L[n] = p[0]; A[n] = p[1]; B[n] = p[2];
        n++;
      }
    }
    if (n < 8) { o.why = "no plain body colour"; return false; }
    o.body[0] = medianf(L, n);
    o.body[1] = medianf(A, n);
    o.body[2] = medianf(B, n);

    int a = o.x0, b = o.x1;
    while (a < b && isTaper(a, a + 1, o.body)) a++;
    while (b > a && isTaper(b, b - 1, o.body)) b--;
    if (axisLen(o, b - a + 1) < S.minLen * 3 / 4) { o.why = "body ends not clear"; return false; }
    o.x0 = a;
    o.x1 = b;
    return true;
  }

  void bridgeDarkBands(const Reading &o) {
    int x = o.x0;
    while (x <= o.x1) {
      int a = x;
      while (x <= o.x1 && valid_[x] == valid_[a]) x++;
      if (valid_[a] || a == o.x0 || x > o.x1 || x - a > S.maxDarkBand) continue;
      int left = 0, right = 0;
      for (int k = a - 1; k >= o.x0 && valid_[k]; k--) left++;
      for (int k = x; k <= o.x1 && valid_[k]; k++) right++;
      if (left < S.minBodyRun || right < S.minBodyRun) continue;
      for (int k = a; k < x; k++) valid_[k] = true;
    }
  }

  bool sameBand(int a, int b) const {
    if (a == b) return true;
    return (a == black_ && b == brown_) || (a == brown_ && b == black_);
  }

  int classify(const float *raw, const float *body, float rel[3], float &best, float &second) const {
    rel[0] = raw[0] * BODY_L / body[0];
    rel[1] = raw[1];
    rel[2] = raw[2];
    int bi = -1;
    best = second = 1e9f;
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
    return fabsf(p[1] - body[1]) < 8 && p[0] < body[0] && prof_[inner][0] >= p[0] - 2;
  }

  bool isBody(const float *p, const float *body) const {
    if (dist(p, body) < S.bandThr) return true;
    return p[0] > body[0] + 8 && p[2] < body[2] + 10 && fabsf(p[1] - body[1]) < 15;
  }

  void findBands(Reading &o) {
    for (int x = o.x0; x <= o.x1; x++) {
      if (isBody(prof_[x], o.body)) { label_[x] = -1; continue; }
      float rel[3], b, s;
      label_[x] = (int8_t)classify(prof_[x], o.body, rel, b, s);
    }
    for (int x = o.x0 + 1; x < o.x1; x++)
      if (label_[x - 1] == label_[x + 1] && label_[x] != label_[x - 1]) label_[x] = label_[x - 1];

    o.nBands = 0;
    int x = o.x0;
    while (x <= o.x1) {
      if (label_[x] < 0) { x++; continue; }
      int a = x;
      while (x <= o.x1 && label_[x] >= 0) x++;
      int b = x - 1;

      int cuts[MAX_BANDS + 1], nc = 0, s = a;
      cuts[nc++] = a;
      for (int i = a + 1; i <= b; i++) {
        if (sameBand(label_[i], label_[s])) continue;
        int j = i;
        while (j <= b && sameBand(label_[j], label_[i])) j++;
        if (i - s >= 3 && j - i >= 3 && nc < MAX_BANDS) cuts[nc++] = i;
        s = i;
      }
      cuts[nc] = b + 1;
      for (int k = 0; k < nc; k++) addBand(o, cuts[k], cuts[k + 1] - 1);
    }
  }

  void addBand(Reading &o, int a, int b) {
    if (b - a + 1 < 2 || o.nBands >= MAX_BANDS) return;
    int ca = b - a + 1 >= 4 ? a + 1 : a, cb = b - a + 1 >= 4 ? b - 1 : b;
    float raw[3] = {0, 0, 0};
    for (int x = ca; x <= cb; x++)
      for (int c = 0; c < 3; c++) raw[c] += prof_[x][c];
    for (int c = 0; c < 3; c++) raw[c] /= (cb - ca + 1);

    Band &B = o.bands[o.nBands++];
    float best, second;
    B.x0 = a;
    B.x1 = b;
    B.colour = (int8_t)classify(raw, o.body, B.lab, best, second);
    B.dist = best;
    B.margin = second - best;
    float bodyRel[3] = {BODY_L, o.body[1], o.body[2]};
    B.contrast = dist(B.lab, bodyRel);
    for (int i = 0; i < N_PALETTE; i++) {
      float q[3] = {(float)PALETTE_LAB[i][0], (float)PALETTE_LAB[i][1], (float)PALETTE_LAB[i][2]};
      bandDist_[o.nBands - 1][i] = dist(B.lab, q);
    }
  }

  int codeAt(int v, int k, int dir, int t) const { return dir ? code_[v][k - 1 - t] : code_[v][t]; }

  bool canDrop(const Reading &o, int i) const {
    const Band &B = o.bands[i];
    int n = o.nBands;
    bool shadow = B.colour == gold_ && i > 0 && i < n - 1;
    bool capEnd = (i == 0 && B.x0 - o.x0 <= S.capGap) || (i == n - 1 && o.x1 - B.x1 <= S.capGap);
    return B.contrast <= S.dropMax || shadow || capEnd;
  }

  void decode(Reading &o) {
    int n = o.nBands;
    if (n < NUM_BANDS - 1) { o.why = "fewer than 4 bands"; return; }
    if (nValues_ == 0) { o.why = "no values set"; return; }

    float best = 1e9f, second = 1e9f;
    int bestV = -1, bestK = 0, bestDir = 0, bestSel[NUM_BANDS] = {-1, -1, -1, -1};
    int sel[NUM_BANDS];

    for (int k = NUM_BANDS; k >= NUM_BANDS - 1; k--) {
      if (n < k) continue;
      for (int i = 0; i < k; i++) sel[i] = i;
      for (;;) {
        float drop = k < NUM_BANDS ? S.missingGold : 0;
        bool ok = true;
        for (int i = 0, j = 0; i < n; i++) {
          if (j < k && sel[j] == i) { j++; continue; }
          if (!canDrop(o, i)) { ok = false; break; }
          float c = o.bands[i].contrast;
          drop += S.dropWeight * (c < S.dropMax ? c : S.dropMax);
        }
        if (ok) {
          for (int v = 0; v < nValues_; v++) {
            for (int dir = 0; dir < 2; dir++) {
              float c = drop;
              for (int t = 0; t < k; t++) c += bandDist_[sel[t]][codeAt(v, k, dir, t)];
              if (c < best) {
                if (v != bestV) second = best;
                best = c;
                bestV = v;
                bestK = k;
                bestDir = dir;
                for (int t = 0; t < NUM_BANDS; t++) bestSel[t] = t < k ? sel[t] : -1;
              } else if (v != bestV && c < second) {
                second = c;
              }
            }
          }
        }
        int i = k - 1;
        while (i >= 0 && sel[i] == n - k + i) i--;
        if (i < 0) break;
        sel[i]++;
        for (int j = i + 1; j < k; j++) sel[j] = sel[j - 1] + 1;
      }
    }

    if (bestV < 0) { o.why = "too many strong bands"; return; }
    o.valueIdx = bestV;
    o.cost = best;
    o.valueMargin = second - best;
    memcpy(o.used, bestSel, sizeof(bestSel));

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
};

}
