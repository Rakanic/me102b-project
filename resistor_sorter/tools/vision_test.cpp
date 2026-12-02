// PC test of the on-board reader (VisionController/ResistorVision.h): the exact code the
// board runs, fed with calibration snapshots converted to raw RGB565.
// Built and driven by tools/test_vision.py; prints one line of JSON per frame.
#include <cstdio>
#include <cstdlib>
#include <vector>
#include "ResistorVision.h"
#include "SortValues.h"

int main(int argc, char **argv) {
  static rv::Lab8 lut[65536];
  static rv::Reader reader;
  reader.begin(lut);
  uint32_t ohms[NUM_SORT_VALUES];
  for (int i = 0; i < NUM_SORT_VALUES; i++) ohms[i] = SORT_VALUES[i].ohms;
  if (!reader.setValues(ohms, NUM_SORT_VALUES)) fprintf(stderr, "a value needs a colour missing from the palette\n");
  std::vector<uint8_t> buf(320 * 240 * 2);
  for (int i = 1; i < argc; i++) {
    FILE *f = fopen(argv[i], "rb");
    if (!f || fread(buf.data(), 1, buf.size(), f) != buf.size()) { printf("{\"file\":\"%s\",\"error\":\"read\"}\n", argv[i]); continue; }
    fclose(f);
    rv::Reading r;
    reader.read(buf.data(), 320, 240, r);
    printf("{\"file\":\"%s\",\"found\":%d,\"complete\":%d,\"x0\":%d,\"x1\":%d,\"yTop\":%d,\"yBot\":%d,\"yc\":%.1f,\"slope\":%.3f,"
           "\"body\":[%.0f,%.0f,%.0f],\"ohms\":%u,\"why\":\"%s\",\"cost\":%.1f,\"margin\":%.1f,\"used\":[%d,%d,%d,%d],\"bands\":[",
           argv[i], r.found, r.complete, r.x0, r.x1, r.yTop, r.yBot, r.yc, r.slope,
           r.body[0], r.body[1], r.body[2], r.ohms, r.why, r.cost, r.valueMargin, r.used[0], r.used[1], r.used[2], r.used[3]);
    for (int k = 0; k < r.nBands; k++) {
      const rv::Band &B = r.bands[k];
      printf("%s{\"x0\":%d,\"x1\":%d,\"colour\":\"%s\",\"dist\":%.1f,\"margin\":%.1f,\"contrast\":%.1f,\"lab\":[%.0f,%.0f,%.0f]}",
             k ? "," : "", B.x0, B.x1, rv::Reader::colourName(B.colour), B.dist, B.margin, B.contrast, B.lab[0], B.lab[1], B.lab[2]);
    }
    printf("]}\n");
    if (getenv("DUMP") && r.found)
      for (int x = r.x0 - 4; x <= r.x1 + 4; x++)
        if (x >= 0 && x < 320)
          fprintf(stderr, "%3d %c L%4.0f a%4.0f b%4.0f  %s\n", x, reader.valid_[x] ? 'v' : '.', reader.prof_[x][0],
                  reader.prof_[x][1], reader.prof_[x][2],
                  x >= r.x0 && x <= r.x1 ? (reader.label_[x] < 0 ? "body" : rv::Reader::colourName(reader.label_[x])) : "");
  }
}
