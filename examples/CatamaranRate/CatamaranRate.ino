#include <BenchYawControl.h>

// Catamaran, auto mode controls only the YAW RATE (no heading hold).
// CH7 high = auto: yaw stick = target turn rate (full stick = CAT_YAW_RATE_DPS),
// centre stick = no turning (the heading is not held, it may drift with disturbances).
// Throttle below 5 %: yaw stick turns the boat on the spot, stick centred = motors off.
// CH8 = rate steps 0 / -15 / 0 / +15 / 0 deg/s (6 s each). CH9 = open-loop yaw thrust.
// Logs: CRTxxx.CSV, column yaw_rate_target_dps instead of heading_target_deg.
constexpr bool enableSpeedControl = true; // false: throttle sets the thrust directly
constexpr bool speedFromImuOnly = false;  // true: integrated IMU only (drifts), false: IMU + model
constexpr bool useMagnetometerHeading = false; // heading is only logged in this mode
constexpr char logNameFormat[] = "CRT%03u.CSV";

#define ITC_BENCH_SD_LOGGING 1  // 0 = run without SD, 1 = save each run to CSV
#define ITC_ATTITUDE_MAVLINK 0  // 1 = also send status over MAVLink (ESP32 on Serial8)
#define ITC_DISARMED_AUX_SERVOS 1
#define ITC_CAT_YAW_RATE_MODE 1 // 1 = yaw-rate control, 0 = heading control (Catamaran.ino)
#include <CatamaranBench.h>