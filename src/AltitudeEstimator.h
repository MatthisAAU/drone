#pragma once
 
#include <math.h>
#include <stdint.h>
#include "Config.h"
#include "Types.h"
 
namespace itc {
 

// HEIGHT FUSION: range sensor (main) + barometer (bridges dropouts)

// measures the distance to whatever is below the sensor.
//
//   h = w * h_range + (1 - w) * h_baro_corrected
//   w = w_height(h_range) * q
//
// 1. Jump rejection     single wrong echoes are ignored; a new surface below
//                       is accepted once it is confirmed by several readings.
// 2. Rate limiter       smooths the range sensor (tau 0.1 s, max 1 m/s).
// 3. Offset tracking    while the range sensor is STEADY, the barometer is
//                       slowly aligned to it, so it is ready for a dropout.
// 4. Quality factor q   trust depends on how much the range readings scatter;
//                       q changes slowly, so every hand-over is smooth.
// 5. Sigmoid w_height   near the end of the range the barometer takes over.
//
// Like HeightController.h, this file contains no Arduino calls, so exactly the
// same code can run in a desktop test with logged data.
// Developed and tested with an HC-SR04 + BMP280 bench setup (fusion v3).
 
// All tuning values in one record. The defaults come from Config.h section 10.
struct AltitudeFusionSettings {
  float rateKPerS = config::ALT_RATE_K_PER_S;
  float rateStepM = config::ALT_RATE_STEP_M;
  float jumpM = config::ALT_JUMP_M;
  unsigned persistSamples = config::ALT_PERSIST_SAMPLES;
  float persistTolM = config::ALT_PERSIST_TOL_M;
  unsigned stableSamples = config::ALT_STABLE_SAMPLES;
  float stableRangeM = config::ALT_STABLE_RANGE_M;
  float spreadGoodM = config::ALT_SPREAD_GOOD_M;
  float spreadBadM = config::ALT_SPREAD_BAD_M;
  float qRampS = config::ALT_Q_RAMP_S;
  uint32_t rangeHoldUs = config::ALT_RANGE_HOLD_US;
  float baroTauS = config::ALT_BARO_TAU_S;
  float offsetTauS = config::ALT_OFFSET_TAU_S;
  float offsetTrackMaxM = config::ALT_OFFSET_TRACK_MAX_M;
  float h0M = config::ALT_H0_M;
  float kPerM = config::ALT_K_PER_M;
  uint32_t bridgeMaxUs = config::ALT_BRIDGE_MAX_US;
  bool resetQualityOnRestart = true;