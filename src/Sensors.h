#pragma once

#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <VL53L1X.h>
#include <ICM_20948.h>
#include "Types.h"
#include "Config.h"
#include <Adafruit_BMP280.h>
#include <Adafruit_Sensor.h>

namespace itc {

// The I2C bus selected by config::SENSOR_I2C_BUS (ToF and barometer share it).
inline TwoWire& sensorBus() {
  return config::SENSOR_I2C_BUS == 0 ? Wire
       : (config::SENSOR_I2C_BUS == 2 ? Wire2 : Wire1);
}

// Offsets measured while the IMU is stationary and level. Array order is X/Y/Z.
struct ImuCalibration {
  float accelBiasG[3] = {};
  float gyroBiasDps[3] = {};
};

// Rotate through all orientations for magnetometer calibration (motors off).
// Diagonal scale correction approximates axis-aligned soft-iron distortion.
struct MagnetometerCalibration {
  float biasUt[3] = {};
  float scale[3] = {1.0f, 1.0f, 1.0f};
  bool valid = false;
};

// Reads raw acceleration and rotation, converts units and subtracts offsets.
// Estimating angles is a separate job, done by AttitudeEstimator.
class Imu {
 public:
  static constexpr auto benchGyroRange = dps1000;
  static constexpr unsigned benchGyroFullScaleDps = 250u << benchGyroRange;
  Imu();
  // Fast mode is for standalone measurement tests: configurable SPI, DLPF bypass.
  // Default false preserves the flight application's existing configuration.
  // useBenchGyroRange: gyro range +-1000 dps instead of +-250 dps (David's ADRC tests).
  // enableDlpf: IMU internal low-pass filters on (only with fastMeasurements).
  bool begin(bool fastMeasurements = false, uint32_t measurementSpiHz = 7000000,
             bool useBenchGyroRange = false, bool enableDlpf = false);
  const char* initializationStep() const { return initializationStep_; }
  const char* statusString() { return device_.statusString(); }
  ImuSample read();
  // Returns false unless the device signals new data. Never returns the cache.
  // One ready event is NOT proof that every axis group updated together.
  bool readFresh(ImuSample& measurement);
  ImuCalibration calibrate(unsigned numberOfSamples = 12000);
  // Blocking setup-only routine; rotates vehicle by hand for durationMs.
  // Returns and applies a valid result; failure leaves old calibration intact.
  MagnetometerCalibration calibrateMagnetometer(uint32_t durationMs = 30000);
  bool setMagnetometerCalibration(const MagnetometerCalibration& calibration);
  MagnetometerCalibration magnetometerCalibration() const { return magCalibration_; }

 private:
  ICM_20948_SPI device_;
  const char* initializationStep_ = "not started";
  bool started_ = false;
  bool hasSample_ = false;
  uint32_t lastSampleUs_ = 0;
  ImuSample lastSample_;
  MagnetometerCalibration magCalibration_;
};

// Handles the distance sensor and corrects its reading for vehicle tilt.
class RangeSensor {
 public:
  bool begin(float maxHeightM = config::MAX_HEIGHT_M,
             uint32_t timingBudgetUs = config::RANGE_BUDGET_US);
  // Cached optical rates from the most recent range result (no extra I2C reads).
  float peakSignalMCPS() const { return device_.ranging_data.peak_signal_count_rate_MCPS; }
  float ambientMCPS() const { return device_.ranging_data.ambient_count_rate_MCPS; }
  uint32_t timingBudgetUs() { return device_.getMeasurementTimingBudget(); }
  const RangeState& update(const Attitude& attitude, uint32_t currentTimeUs);
  // Restart the sensor if it delivered no result for RANGE_RESTART_US (it can stop
  // without any I2C error). Blocks for a few ms: call only where that is harmless,
  // e.g. while disarmed. Returns true if a restart was attempted.
  bool restartIfSilent(uint32_t currentTimeUs);

  const RangeState& state() const {
    return state_;
  }

 private:
  float maxHeightM_ = config::MAX_HEIGHT_M;
  uint32_t timingBudgetUs_ = config::RANGE_BUDGET_US;
  uint32_t startedUs_ = 0, lastRestartUs_ = 0;
  bool beginCalled_ = false;
  VL53L1X device_;
  RangeState state_;
  bool accepted_ = false;
  uint32_t previousPollTimeUs_ = 0;
  uint32_t previousFilterTimeUs_ = 0;
};
// Reads air pressure and temperature from the BMP280 on sensorBus().
class Barometer {
 public:
  bool begin();
  const BarometerState& update(uint32_t currentTimeUs);

  const BarometerState& state() const {
    return state_;
  }

 private:
  Adafruit_BMP280 device_{&sensorBus()};
  BarometerState state_;
  uint32_t previousPollTimeUs_ = 0;
};

} // namespace itc