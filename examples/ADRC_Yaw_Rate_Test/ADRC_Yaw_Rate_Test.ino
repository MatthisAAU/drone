#include <BenchYawControl.h>

constexpr bool enableRollControl = true;
constexpr bool enablePitchControl = false;
constexpr BenchYawMode yawMode = BenchYawMode::Rate; // Off, Heading, or Rate
constexpr char logNameFormat[] = "YRT%03u.CSV";

#include <AdrcAttitudeBench.h>
