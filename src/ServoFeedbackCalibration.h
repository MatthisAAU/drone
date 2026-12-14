#pragma once
#include <SdFat.h>
#include <math.h>

// Shared file format for the manual calibration sketch and Servo_test.
// Half-count medians from 100 ten-bit samples are stored as doubled integers.
struct ServoFeedbackCalibration {
  int low[2] = {}, mid[2] = {}, high[2] = {};

  bool valid() const {
    for (unsigned i = 0; i < 2; ++i) {
      if (low[i] < 0 || low[i] > 2046 || high[i] < 0 || high[i] > 2046) return false;
      const int direction = high[i] > low[i] ? 1 : -1;
      if ((mid[i] - low[i]) * direction < 2 || (high[i] - mid[i]) * direction < 2) return false;
    }
    return true;
  }
  float angleFromCounts(unsigned i, float counts) const {
    if (!valid()) return NAN;
    const float x = 2 * counts;
    const bool first = high[i] > low[i] ? x <= mid[i] : x >= mid[i];
    const int origin = first ? low[i] : mid[i];
    const int end = first ? mid[i] : high[i];
    return (first ? 0.0f : 45.0f) + 45.0f * (x - origin) / (end - origin);
  }
  // An incomplete final line (e.g. power loss during save) is ignored.
  bool load(SdFs& sd) {
    FsFile f;
    if (!f.open("SERVOCAL.CSV", O_RDONLY)) return false;
    char line[100];
    bool found = false;
    while (f.fgets(line, sizeof(line)) > 0) {
      ServoFeedbackCalibration c;
      int end = 0;
      if (sscanf(line, "out2,0,45,90,%d,%d,%d,%d,%d,%d,END%n", &c.low[0], &c.mid[0], &c.high[0],
                 &c.low[1], &c.mid[1], &c.high[1], &end) == 6 && end && strchr(line + end, '\n') && c.valid()) {
        *this = c;
        found = true;
      }
    }
    f.close();
    return found;
  }
  bool save(SdFs& sd) const {
    FsFile f;
    if (!valid() || !f.open("SERVOCAL.CSV", O_WRONLY | O_CREAT | O_APPEND)) return false;
    f.printf("\nout2,0,45,90,%d,%d,%d,%d,%d,%d,END\n",low[0],mid[0],high[0],low[1],mid[1],high[1]);
    bool ok = !f.getWriteError() && f.sync();
    return f.close() && ok;
  }
};
