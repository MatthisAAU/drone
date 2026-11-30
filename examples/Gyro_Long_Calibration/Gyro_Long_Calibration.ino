#include <Sensors.h>

itc::Imu imu;
constexpr unsigned fitBlocks = 18;
constexpr unsigned validationBlocks = 6;
constexpr uint32_t blockMs = 10000;

// Reject individual shocks; sustained motion or noisy blocks still fail.
bool collectBlock(double sum[3], unsigned &count) {
  const uint32_t start = millis();
  unsigned fresh = 0, invalid = 0, motion = 0;
  double squares[3] = {};
  constexpr unsigned bins = blockMs / 1000;
  double binSum[bins][3] = {};
  unsigned binCount[bins] = {};
  while (millis() - start < blockMs) {
    itc::ImuSample sample;
    delay(5);
    if (!imu.readFresh(sample)) continue;
    const unsigned bin = (millis() - start) / 1000;
    if (bin >= bins) break;
    ++fresh;
    float gravitySquared = 0;
    float peak = 0;
    bool finite = true;
    for (unsigned axis = 0; axis < 3; ++axis) {
      const float rate = sample.gyroDps[axis];
      finite &= isfinite(rate) && isfinite(sample.accelG[axis]);
      peak = fmaxf(peak, fabsf(rate));
      gravitySquared += sample.accelG[axis] * sample.accelG[axis];
    }
    if (!finite) {
      ++invalid;
      continue;
    }
    if (peak > 10 || gravitySquared < 0.64f || gravitySquared > 1.44f) {
      ++motion;
      continue;
    }
    ++count;
    ++binCount[bin];
    for (unsigned axis = 0; axis < 3; ++axis) {
      const double raw = sample.gyroDps[axis] + itc::config::GYRO_BIAS_DPS[axis];
      sum[axis] += raw;
      squares[axis] += raw * raw;
      binSum[bin][axis] += raw;
    }
  }
  double worstStd = 0;
  if (count) {
    for (unsigned axis = 0; axis < 3; ++axis) {
      const double mean = sum[axis] / count;
      worstStd = fmax(worstStd, sqrt(fmax(0.0, squares[axis] / count - mean * mean)));
    }
  }
  Serial.printf("Fresh=%u usable=%u invalid=%u motion=%u max gyro SD=%.3f deg/s\n",
                fresh, count, invalid, motion, worstStd);
  if (fresh < 100) Serial.println("Too few fresh readings (minimum 100 per 10 s).");
  if (fresh && count * 100 < fresh * 95) Serial.println("Over 5% invalid or outside motion limits.");
  double maxSpan = 0;
  for (unsigned axis = 0; axis < 3; ++axis) {
    double low = INFINITY, high = -INFINITY;
    for (unsigned bin = 0; bin < bins; ++bin) {
      if (binCount[bin] < 5) {
        Serial.printf("Too few usable readings in second %u: %u\n", bin + 1, binCount[bin]);
        return false;
      }
      const double mean = binSum[bin][axis] / binCount[bin];
      low = fmin(low, mean);
      high = fmax(high, mean);
    }
    maxSpan = fmax(maxSpan, high - low);
  }
  Serial.printf("Largest span of one-second axis means: %.3f deg/s (limit 1.000)\n", maxSpan);
  return fresh >= 100 && count * 100 >= fresh * 95 && maxSpan <= 1;
}

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);
  if (!imu.begin(true, itc::config::IMU_SPI_HZ, true)) {
    Serial.println("IMU startup failed. Check wiring and reset.");
    return;
  }
  Serial.println("Keep the IMU still on a fixed surface. Warming up for 3 minutes.");
  delay(180000);
  double total[3] = {}, bias[3] = {};
  unsigned samples = 0;
  unsigned consecutiveFailures = 0;
  for (unsigned block = 0; block < fitBlocks + validationBlocks;) {
    double sum[3] = {};
    unsigned count = 0;
    if (!collectBlock(sum, count)) {
      if (++consecutiveFailures == 3) {
        Serial.println("Calibration stopped after three failed blocks. Check diagnostics above.");
        return;
      }
      continue;
    }
    consecutiveFailures = 0;
    ++block;
    Serial.printf("Block %u, %u samples, mean XYZ (deg/s): ", block, count);
    for (unsigned axis = 0; axis < 3; ++axis) {
      Serial.printf("%.5f ", sum[axis] / count);
      total[axis] += sum[axis];
    }
    Serial.println();
    samples += count;
    if (block == fitBlocks) {
      for (unsigned axis = 0; axis < 3; ++axis) {
        bias[axis] = total[axis] / samples;
        total[axis] = 0;
      }
      samples = 0;
      Serial.println("Starting independent 60-second validation.");
    }
  }
  Serial.printf("constexpr float GYRO_BIAS_DPS[3] = {%.6ff, %.6ff, %.6ff};\n",
                bias[0], bias[1], bias[2]);
  Serial.println("Validation stationary residual XYZ (deg/s):");
  for (unsigned axis = 0; axis < 3; ++axis)
    Serial.printf("%.6f ", total[axis] / samples - bias[axis]);
  Serial.println();
}

void loop() {}
