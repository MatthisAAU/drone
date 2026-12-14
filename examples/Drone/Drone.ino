#include <BenchYawControl.h>

constexpr bool enableRollControl = true;
constexpr bool enablePitchControl = true;
constexpr BenchYawMode yawMode = BenchYawMode::Rate; // Off, Heading, or Rate
constexpr char logNameFormat[] = "NEW%03u.CSV";

#define ITC_BENCH_SD_LOGGING 1  // 0 = run without SD, 1 = save each run to CSV
#define ITC_BENCH_HEIGHT_CONTROL 0
#define ITC_BENCH_HEIGHT_PREVIEW 1  // Fly manual collective and log the equivalent height loop.
#define ITC_BENCH_HEIGHT_SOURCE_CF 1  // 1 = height estimator (range + barometer + IMU), 0 = range sensor only
#define ITC_ATTITUDE_MAVLINK 1
#define ITC_DISARMED_AUX_SERVOS 0
#include <AdrcAttitudeBench.h>