#include <BenchYawControl.h>

constexpr bool enableSpeedControl = true; // false: throttle sets the thrust directly, heading still automatic
constexpr bool speedFromImuOnly = false;  // true: integrated IMU only (drifts), false: IMU + model
constexpr bool useMagnetometerHeading = false; // true: gyro + compass (absolute), false: gyro only (drifts slowly)
constexpr char logNameFormat[] = "CAT%03u.CSV";

#define ITC_BENCH_SD_LOGGING 1  // 0 = run without SD, 1 = save each run to CSV
#define ITC_ATTITUDE_MAVLINK 0  // 1 = also send status over MAVLink (ESP32 on Serial8)
#define ITC_DISARMED_AUX_SERVOS 1
#include <CatamaranBench.h>