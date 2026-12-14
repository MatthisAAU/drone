#include <BenchYawControl.h>

// Pitch-only rig: throttle above the engagement threshold selects fixed collective.
// Set to 0 for manual pitch-stick tests.
#define ITC_RIG_PITCH_SEQUENCE 1
#define ITC_BENCH_TILT_WC 8.5
#define ITC_BENCH_FIXED_COLLECTIVE_WEIGHT 0.70
constexpr bool enableRollControl = false;
constexpr bool enablePitchControl = true;
constexpr BenchYawMode yawMode = BenchYawMode::Off; // Off, Heading, or Rate
constexpr char logNameFormat[] = "YRT%03u.CSV";

#include <AdrcAttitudeBench.h>
