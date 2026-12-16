// Teensy 4.1. Catamaran (water) mode: the two rear motors push, the front motors stay off.
//   CH7 low  = manual: throttle = forward thrust, yaw stick = thrust difference
//   CH7 high = auto:   throttle = speed target, yaw stick turns the heading target (as in Drone)
//                      throttle at zero: yaw stick turns the boat on the spot, centred = stop
//   CH8 on (auto only) = heading maneuver: psi0, -30, 0, +30, 0 deg relative to the start (steps)
//   CH9 on (auto only) = open-loop yaw thrust for identification: RL/RR fixed (identThrust)
//   A test starts when its switch is flipped on and stops at switch off, CH7 low or throttle
//   zero. CH9 wins over CH8. A test start restarts the 30 s log, so the whole test is recorded.
// Auto starts only after CH7 was low while armed. Settings: Config.h section 10.
// Every run is saved as CSV after disarming with the arm switch OFF.
#pragma once
#include <ADRC.h>
#include <BenchYawControl.h>
#include <Control.h>
#include <Motors.h>
#include <Receiver.h>
#include <Sensors.h>
#if defined(ITC_DISARMED_AUX_SERVOS) && ITC_DISARMED_AUX_SERVOS
#include <Servos.h>
itc::FeedbackServo servo1(36, A14);
itc::FeedbackServo servo2(37, A15);
int lastServoDegrees = itc::config::SERVO1_POSITION_1_DEG;
#endif
#include <SdFat.h>

#ifndef ITC_BENCH_SD_LOGGING
#define ITC_BENCH_SD_LOGGING 1
#endif
// 0 = auto controls the heading (yaw stick turns the target heading, heading hold).
// 1 = auto controls only the yaw rate (yaw stick = target rate, no heading hold).
#ifndef ITC_CAT_YAW_RATE_MODE
#define ITC_CAT_YAW_RATE_MODE 0
#endif
using namespace itc;
namespace cfg = itc::config;
constexpr bool yawRateMode = ITC_CAT_YAW_RATE_MODE;

static_assert(ITC_OUTPUT_MODE == 2, "Select output mode 2 for the catamaran test.");

constexpr double dt = cfg::CONTROL_PERIOD_US * 1e-6; // Main loop, 1 ms.
constexpr unsigned adrcDivider = 10;                 // Heading and speed ADRC every 10 ms.
constexpr double Ts = adrcDivider * dt;              // 0.01 s, as in catamaran_params.m.
constexpr uint16_t throttleHighUs = 2000;
constexpr unsigned FL = 0, FR = 1;                   // Motor::FrontLeft, Motor::FrontRight (keep-alive only)
constexpr unsigned RL = 2, RR = 3;                   // Motor::RearLeft, Motor::RearRight
uint32_t frontKickStartMs = 0;                       // arming time; keep-alive kicks count from here
constexpr double g = 9.81;
constexpr double degToRad = 3.141592653589793 / 180.0;

// CH8 / CH9 test sequences. Phase k (1..5) runs until ...EndS[k-1] seconds after the start.
constexpr uint8_t TEST_NONE = 0, TEST_MANEUVER = 1, TEST_IDENT = 2;
constexpr unsigned testPhases = 5;
constexpr double maneuverEndS[testPhases] = {3, 9, 15, 21, 27};
constexpr double maneuverOffsetDeg[testPhases] = {0, -30, 0, 30, 0}; // heading target - psi0
constexpr double maneuverRateDps[testPhases] = {0, -15, 0, 15, 0};   // yaw-rate mode: rate steps
constexpr double identEndS[testPhases] = {4, 8, 12, 16, 20};
constexpr double identThrust[testPhases][2] = {                       // RL, RR [N]
    {1.0, 1.0}, {1.5, 0.5}, {1.0, 1.0}, {0.5, 1.5}, {1.0, 1.0}};       // N = +-0.116 N m

AdrcController headingAdrc, speedAdrc, yawRateAdrc;
double yawRateMeas = 0;      // turn rate, heading convention (right turn positive) [deg/s]
double yawRateTarget = 0;    // yaw-rate mode: target turn rate [deg/s]
Imu imu;
AttitudeEstimator estimator;
Receiver radio;
Motors motors;
SdFs card;
FsFile logFile;

struct Row {
  uint32_t timeUs;
  float angle[4];                 // roll, pitch, yaw (Madgwick), heading (unwrapped)
  float headingTarget, yawRateDps;
  float accelG[3], gyroDps[3];    // raw IMU sample
  float magUt[3], magHeading, magNorm; // calibrated magnetometer, compass heading, |m|
  float speedTarget, speedHat, speedImu, speedModel, accelForward;
  float requested[2], allocated[2]; // surge [N], yaw moment [N m]
  uint16_t motor[2], applied[2];  // RL, RR DShot: requested / after the safety guard
  uint32_t erpm[MOTOR_COUNT];
  uint16_t armUs, throttleUs, yawUs, modeUs, currentAdc;
  bool autoMode, imuFresh, attitudeValid, rcValid, guardArmed, controlReady, rpmFeedbackUsed;
  bool magValid;
  bool maneuverSwitch, identSwitch; // CH8 / CH9 on
  uint8_t testKind, testPhase;      // 0 none, 1 maneuver, 2 ident / phase 1..5 (0 = no test)
  const char* event;
  float currentFilteredA;
  float headingGyro;                // gyro-only heading, 0 at arming
};
constexpr unsigned capacity = 3000; // 30 seconds at 100 Hz.
DMAMEM Row rows[capacity + 2];      // Reserve rows for the stop request and guard confirmation.
unsigned count = 0;
bool regularLogFull = false;
uint32_t tickUs, lastFreshUs, lastLogUs;
unsigned adrcTick = 0;

double heading, previousYaw, headingTarget;                  // degrees, right turn positive
double magHeading = NAN, magNorm = NAN;                      // compass, 0 = magnetic north
double gyroHeading = 0, gyroPreviousYaw = 0;                 // gyro-only heading (serial check)
bool gyroHeadingSet = false;
bool magHeadingOk = false;
float currentFilteredA = 0;                                  // low-passed ESC current [A]
bool currentFilterSet = false;
uint32_t lastPrintMs = 0;
double imuStep = 0;                                          // time since the previous IMU sample [s]
double speedTarget, speedHat, speedImu, speedModel;          // m/s
double accelForward, accelBias, pitch0, stoppedTime;
double surgeRequest, yawRequest, thrustRL, thrustRR;         // controller output
double appliedSurge, appliedYaw;                             // what reached the water
double headingGyroRun = 0;                                   // gyro-only heading since arming (log)
double headingTargetRate = 0;                                // deg/s, rate of the heading target
uint8_t testKind = TEST_NONE, testPhase = 0;                 // running CH8 / CH9 test
uint32_t testStartMs = 0;
double testPsi0 = 0;                                         // heading target when the maneuver started
bool maneuverSwitch = false, identSwitch = false;            // CH8 / CH9 on
bool maneuverSwitchPrev = false, identSwitchPrev = false;    // for the switch-on edge
const char* testEvent = nullptr;                             // replaces the next logged event
bool configured, active, finished, haveSample, guardStopLogged;
bool autoMode, sawManual, biasSet, rpmFeedbackUsed;
ImuSample sample;
Attitude attitude;


// Thrust [N] -> DShot command with the measured curve in Control.cpp. 0 = motor off.
uint16_t commandFromThrust(double newtons) {
  if (newtons < 0.02) return 0;
  uint16_t low = 48, high = cfg::FLIGHT_MAX_COMMAND;
  if (thrustFromDshot(high) <= newtons) return high;
  while (high - low > 1) {
    const uint16_t middle = (low + high) / 2;
    if (thrustFromDshot(middle) < newtons) low = middle;
    else high = middle;
  }
  return high;
}

// Thrust from the measured rotor speed, the same model as estimateRotorEffort().
double thrustFromErpm(uint32_t erpm) {
  const double omega = erpm * (6.283185307179586 / (60.0 * cfg::MOTOR_POLE_PAIRS));
  return cfg::ROTOR_THRUST_PER_RAD_S_SQ * omega * omega;
}

// Surge X and yaw moment N -> rear thrusts. N = b*(T_RL - T_RR), N > 0 turns right.
// The motors only push forward, so a moment N needs  |N|/b <= X <= 2*T_max - |N|/b
// (one motor at 0 or at the maximum, the other one pushing the difference).
//  - Heading priority (CAT_HEADING_PRIORITY): N is kept (up to b*T_max) and X is moved
//    into that band; the speed controller gets the closest possible surge.
//  - Surge priority: X is kept and N is limited instead.
// Both controllers are told what was really applied (commit), so neither builds up a
// wrong estimate when the allocation gives it less (or more) than it asked for.
void allocateRear(double surge, double yaw, double& rl, double& rr) {
  const double tMax = cfg::CAT_THRUST_MAX_N, b = cfg::CAT_LEVER_ARM_M;
  surge = constrain(surge, 0.0, 2 * tMax);
  if (cfg::CAT_HEADING_PRIORITY) {
    yaw = constrain(yaw, -b * tMax, b * tMax);       // largest moment possible at all
    const double band = fabs(yaw) / b;               // thrust difference the moment needs
    surge = constrain(surge, band, 2 * tMax - band); // speed gets what is left
  } else {
    const double yawMax = b * min(surge, 2 * tMax - surge);
    yaw = constrain(yaw, -yawMax, yawMax);
  }
  rl = constrain(surge / 2 + yaw / (2 * b), 0.0, tMax);
  rr = constrain(surge / 2 - yaw / (2 * b), 0.0, tMax);
}

// Forward speed: IMU for fast changes, surge model for slow ones (complementary filter).
// Called with every fresh IMU sample.
void updateSpeedEstimate(double step) {
  const double accel = cfg::CAT_FWD_SIGN * g * attitude.filtered.accelG[cfg::CAT_FWD_AXIS];
  const double pitch = attitude.pitchDeg * degToRad;
  if (!biasSet) {
    accelBias = accel;
    pitch0 = pitch;
    biasSet = true;
  }
  stoppedTime = appliedSurge < 0.05 ? stoppedTime + step : 0;
  const bool atRest = stoppedTime > cfg::CAT_ZUPT_S;  // no thrust for a while: speed is zero
  if (atRest) {
    accelBias += step * (accel - accelBias);           // 1 s filters
    pitch0 += step * (pitch - pitch0);
  }
  accelForward = accel - accelBias - cfg::CAT_PITCH_SIGN * g * (sin(pitch) - sin(pitch0));
  if (atRest) {
    speedHat = speedImu = speedModel = 0;
    return;
  }
  speedImu += accelForward * step;
  speedModel += (appliedSurge + cfg::CAT_XU_N_PER_MPS * speedModel) / cfg::CAT_M11_KG * step;
  speedHat += (accelForward + cfg::CAT_FUSION_W * (speedModel - speedHat)) * step;
}

// Compass heading from the calibrated magnetometer, tilt-compensated with the
// accelerometer. Everything is done in sensor axes, so no roll/pitch sign convention
// is needed. AK09916 axes: x as the accelerometer, y and z reversed (ICM-20948 datasheet).
// Result in degrees: 0 = magnetic north, increasing clockwise (right turn), like heading.
bool compassHeading(double& headingDeg, double& normUt, double step) {
  // "Down" comes from a slow low-pass of the accelerometer (CAT_TILT_TAU_S). Motor
  // vibration (up to +-2 g) would otherwise swing the tilt correction and the heading.
  static double tiltAccel[3] = {0, 0, 0};
  static bool tiltAccelSet = false;
  const float* raw = sample.accelG;
  if (!tiltAccelSet) {
    for (unsigned i = 0; i < 3; ++i) tiltAccel[i] = raw[i];
    tiltAccelSet = true;
  } else {
    const double k = step / (cfg::CAT_TILT_TAU_S + step);
    for (unsigned i = 0; i < 3; ++i) tiltAccel[i] += k * (raw[i] - tiltAccel[i]);
  }
  if (!sample.magValid || !sample.magCalibrated) return false;
  const double m[3] = {sample.magUt[0], -sample.magUt[1], -sample.magUt[2]};
  const double* a = tiltAccel;
  const double aNorm = sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  if (!(aNorm > 0.5)) return false;
  const double d[3] = {-a[0] / aNorm, -a[1] / aNorm, -a[2] / aNorm};          // down
  const double e[3] = {d[1] * m[2] - d[2] * m[1], d[2] * m[0] - d[0] * m[2],  // east = down x mag
                       d[0] * m[1] - d[1] * m[0]};
  const double n[3] = {e[1] * d[2] - e[2] * d[1], e[2] * d[0] - e[0] * d[2],  // north = east x down
                       e[0] * d[1] - e[1] * d[0]};
  double forward[3] = {0, 0, 0};
  forward[cfg::CAT_FWD_AXIS] = cfg::CAT_FWD_SIGN;
  const double fe = forward[0] * e[0] + forward[1] * e[1] + forward[2] * e[2];
  const double fn = forward[0] * n[0] + forward[1] * n[1] + forward[2] * n[2];
  normUt = sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
  if (!isfinite(fe) || !isfinite(fn) || (fe == 0 && fn == 0)) return false;
  headingDeg = atan2(fe, fn) / degToRad;
  return true;
}

// ESC current: read every 1 ms loop and low-pass it (tau = ESC_CURRENT_FILTER_TAU_S).
void updateCurrentFilter(double step) {
  if (cfg::ESC_CURRENT_PIN < 0) return;
  const uint16_t adc = analogRead(cfg::ESC_CURRENT_PIN);
  const float sensorMv = adc * (3300.0f / 4095.0f) * cfg::ESC_CURRENT_DIVIDER_RATIO;
  const float amps = (sensorMv - cfg::ESC_CURRENT_ZERO_MV) / cfg::ESC_CURRENT_MV_PER_AMP;
  if (!currentFilterSet) {
    currentFilteredA = amps;
    currentFilterSet = true;
    return;
  }
  const float k = float(step / (cfg::ESC_CURRENT_FILTER_TAU_S + step));
  currentFilteredA += k * (amps - currentFilteredA);
}

double measuredSpeed() {
  return speedFromImuOnly ? speedImu : speedHat;
}

// Ends a running CH8 / CH9 test. After the open-loop yaw thrust both controllers restart at
// the present state (no jump); after the maneuver the present heading target is kept.
bool endTest(const char* event) {
  bool ok = true;
  if (testKind == TEST_IDENT) {
    headingTarget = heading;
    ok = headingAdrc.reset(heading, appliedYaw) && speedAdrc.reset(measuredSpeed(), appliedSurge)
        && (!yawRateMode || yawRateAdrc.reset(yawRateMeas, appliedYaw));
  }
  if (testKind != TEST_NONE) testEvent = event;
  testKind = TEST_NONE;
  testPhase = 0;
  return ok;
}


// SD log

bool openLog() {
  char name[16];
  for (unsigned i = 0; i < 1000; ++i) {
    snprintf(name, sizeof(name), logNameFormat, i);
    if (card.exists(name)) continue;
    if (!logFile.open(name, O_CREAT | O_EXCL | O_WRITE)) return false;
    // Yaw-rate mode: the target column holds the target turn rate instead of a heading.
    logFile.print(yawRateMode ? "us,roll_deg,pitch_deg,yaw_deg,heading_deg,yaw_rate_target_dps,"
                              : "us,roll_deg,pitch_deg,yaw_deg,heading_deg,heading_target_deg,");
    logFile.println("yaw_rate_dps,"
                    "accel_x_g,accel_y_g,accel_z_g,gyro_x_dps,gyro_y_dps,gyro_z_dps,"
                    "mag_x_uT,mag_y_uT,mag_z_uT,mag_heading_deg,mag_norm_uT,mag_valid,"
                    "speed_target_mps,speed_hat_mps,speed_imu_mps,speed_model_mps,accel_forward_mps2,"
                    "surge_req_N,yaw_req_Nm,surge_alloc_N,yaw_alloc_Nm,"
                    "RL_cmd,RR_cmd,RL_applied,RR_applied,FL_erpm,FR_erpm,RL_erpm,RR_erpm,"
                    "arm_us,throttle_us,yaw_us,mode_us,auto_mode,imu_fresh,attitude_valid,rc_valid,"
                    "guard_armed,control_ready,erpm_feedback_used,esc_current_adc,esc_current_A,esc_current_filt_A,event,"
                    "heading_wc,heading_keso,heading_b0,speed_wc,speed_keso,speed_b0,speed_control,speed_imu_only,thrust_max_N,"
                    "mag_heading_used,mag_tau_s,"
                    "heading_gyro_deg,maneuver_switch,ident_switch,test_kind,test_phase,"
                    "heading_rate_ff,yaw_rate_max_dps,yaw_rate_mode,yaw_rate_wc,yaw_rate_keso");
    return !logFile.getWriteError() && logFile.sync();
  }
  return false;
}

bool saveLog() {
  for (unsigned i = 0; i < count; ++i) {
    const Row& r = rows[i];
    logFile.printf("%lu", (unsigned long)r.timeUs);
    for (float x : r.angle) logFile.printf(",%.4f", x);
    logFile.printf(",%.4f,%.4f", r.headingTarget, r.yawRateDps);
    for (float x : r.accelG) logFile.printf(",%.5f", x);
    for (float x : r.gyroDps) logFile.printf(",%.5f", x);
    for (float x : r.magUt) logFile.printf(",%.3f", x);
    logFile.printf(",%.3f,%.3f,%u", r.magHeading, r.magNorm, unsigned(r.magValid));
    logFile.printf(",%.4f,%.4f,%.4f,%.4f,%.4f", r.speedTarget, r.speedHat, r.speedImu,
                   r.speedModel, r.accelForward);
    logFile.printf(",%.5f,%.5f,%.5f,%.5f", r.requested[0], r.requested[1], r.allocated[0], r.allocated[1]);
    logFile.printf(",%u,%u,%u,%u", unsigned(r.motor[0]), unsigned(r.motor[1]),
                   unsigned(r.applied[0]), unsigned(r.applied[1]));
    for (uint32_t x : r.erpm) {
      // An empty field means the ESC driver had no telemetry in this window.
      if (x == UINT32_MAX) logFile.print(',');
      else logFile.printf(",%lu", (unsigned long)x);
    }
    logFile.printf(",%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u", unsigned(r.armUs), unsigned(r.throttleUs),
                   unsigned(r.yawUs), unsigned(r.modeUs), unsigned(r.autoMode), unsigned(r.imuFresh),
                   unsigned(r.attitudeValid), unsigned(r.rcValid), unsigned(r.guardArmed),
                   unsigned(r.controlReady), unsigned(r.rpmFeedbackUsed));
    if (r.currentAdc == UINT16_MAX) {
      logFile.print(",,,");
    } else {
      const float sensorMv = r.currentAdc * (3300.0f / 4095.0f) * cfg::ESC_CURRENT_DIVIDER_RATIO;
      logFile.printf(",%u,%.3f,%.3f", unsigned(r.currentAdc),
                     (sensorMv - cfg::ESC_CURRENT_ZERO_MV) / cfg::ESC_CURRENT_MV_PER_AMP,
                     r.currentFilteredA);
    }
    logFile.printf(",%s,%.3f,%.3f,%.4f,%.3f,%.3f,%.4f,%u,%u,%.3f,%u,%.2f", r.event,
                   cfg::CAT_HEADING_WC, cfg::CAT_HEADING_KESO, cfg::CAT_HEADING_B0,
                   cfg::CAT_SPEED_WC, cfg::CAT_SPEED_KESO, cfg::CAT_SPEED_B0,
                   unsigned(enableSpeedControl), unsigned(speedFromImuOnly), cfg::CAT_THRUST_MAX_N,
                   unsigned(useMagnetometerHeading), cfg::CAT_MAG_TAU_S);
    logFile.printf(",%.4f,%u,%u,%u,%u,%.2f,%.1f,%u,%.2f,%.2f\n", r.headingGyro,
                   unsigned(r.maneuverSwitch), unsigned(r.identSwitch), unsigned(r.testKind),
                   unsigned(r.testPhase), cfg::CAT_HEADING_RATE_FF, cfg::CAT_YAW_RATE_DPS,
                   unsigned(yawRateMode), cfg::CAT_YAW_RATE_WC, cfg::CAT_YAW_RATE_KESO);
  }
  const bool ok = !logFile.getWriteError() && logFile.sync();
  const bool closed = logFile.close();
  return ok && closed;
}

void captureRow(bool imuFresh, const RcState& rc, const MotorStatus& guard,
                const ControlFrame& frame, const char* event) {
  Row& r = rows[count++];
  r.timeUs = frame.heartbeatUs;
  r.angle[0] = attitude.rollDeg;
  r.angle[1] = attitude.pitchDeg;
  r.angle[2] = attitude.yawDeg;
  r.angle[3] = float(heading);
  r.headingTarget = float(yawRateMode ? yawRateTarget : headingTarget);
  r.yawRateDps = attitude.filtered.gyroDps[2];
  for (unsigned axis = 0; axis < 3; ++axis) {
    r.accelG[axis] = sample.accelG[axis];
    r.gyroDps[axis] = sample.gyroDps[axis];
    r.magUt[axis] = sample.magCalibrated ? sample.magUt[axis] : NAN;
  }
  r.magHeading = magHeadingOk ? float(magHeading) : NAN;
  r.magNorm = magHeadingOk ? float(magNorm) : NAN;
  r.magValid = magHeadingOk;
  r.speedTarget = float(speedTarget);
  r.speedHat = float(speedHat);
  r.speedImu = float(speedImu);
  r.speedModel = float(speedModel);
  r.accelForward = float(accelForward);
  r.requested[0] = float(surgeRequest);
  r.requested[1] = float(yawRequest);
  r.allocated[0] = float(appliedSurge);
  r.allocated[1] = float(appliedYaw);
  r.motor[0] = frame.commands.value[RL];
  r.motor[1] = frame.commands.value[RR];
  r.applied[0] = guard.applied[RL];
  r.applied[1] = guard.applied[RR];
  motors.readErpm(r.erpm);
  r.armUs = rc.armUs;
  r.throttleUs = rc.throttleUs;
  r.yawUs = rc.yawUs;
  r.modeUs = rc.modeUs;
  r.currentAdc = cfg::ESC_CURRENT_PIN < 0 ? UINT16_MAX : analogRead(cfg::ESC_CURRENT_PIN);
  r.currentFilteredA = currentFilteredA;
  r.autoMode = autoMode;
  r.imuFresh = imuFresh;
  r.attitudeValid = attitude.valid;
  r.rcValid = rc.valid;
  r.guardArmed = guard.armed;
  r.controlReady = frame.ready;
  r.rpmFeedbackUsed = rpmFeedbackUsed;
  r.event = event;
  r.headingGyro = float(headingGyroRun);
  r.maneuverSwitch = maneuverSwitch;
  r.identSwitch = identSwitch;
  r.testKind = testKind;
  r.testPhase = testPhase;
}

// One status line on the USB serial monitor, 10 times per second.
// Never waits: the line is skipped if the USB buffer is full.
void printStatus(const RcState& rc, bool armed) {
  if (uint32_t(millis() - lastPrintMs) < 100) return;
  lastPrintMs = millis();
  const char* mode = "DISARMED";
  if (finished) mode = "STOPPED (arm switch OFF saves log)";
  else if (active && autoMode) mode = yawRateMode ? "AUTO-RATE" : "AUTO";
  else if (active && rc.modeUs >= cfg::MODE_AUTO_US && !sawManual) mode = "MANUAL (CH7 low first)";
  else if (active) mode = "MANUAL";
  (void)armed;
  // Compass vs gyro-only heading: diff stays near 0 when turning if both agree.
  const double gyro = remainder(gyroHeading, 360.0);
  const double diff = magHeadingOk ? remainder(gyroHeading - magHeading, 360.0) : NAN;
  char line[160];
  const int n = snprintf(line, sizeof(line),
      "%-8s compass=%7.1f gyro=%7.1f diff=%7.1f | rate=%6.1f | heading=%7.1f target=%7.1f test=%u/%u\n",
      mode, magHeadingOk ? magHeading : NAN, gyro, diff,
      attitude.filtered.gyroDps[2], heading, headingTarget,
      unsigned(testKind), unsigned(testPhase));
  if (Serial && n > 0 && n < int(sizeof(line)) && Serial.availableForWrite() >= n) {
    Serial.write(line, n);
  }
}

#if defined(ITC_ATTITUDE_MAVLINK) && ITC_ATTITUDE_MAVLINK
#include <FlightTelemetry.h>
FlightTelemetry flightTelemetry;

void publishFlightStatus(const RcState& rc, const ControlFrame& frame) {
  const uint32_t ms = millis();
  const MotorStatus actual = motors.status();
  if (flightTelemetry.snapshotDue(ms)) {
    flightTelemetry.beginSnapshot(ms);
    flightTelemetry.addValue("setup_ok", configured);
    flightTelemetry.addValue("armed", actual.armed);
    flightTelemetry.addValue("rc_ok", rc.valid);
    flightTelemetry.addValue("ctrl_ok", frame.ready);
    flightTelemetry.addValue("auto", autoMode);
    flightTelemetry.addValue("mode_us", rc.modeUs);
    flightTelemetry.addValue("heading", heading);
    flightTelemetry.addValue("head_tgt", headingTarget);
    flightTelemetry.addValue("mag_head", magHeadingOk ? magHeading : NAN);
    flightTelemetry.addValue("mag_norm", magHeadingOk ? magNorm : NAN);
    flightTelemetry.addValue("speed", measuredSpeed());
    flightTelemetry.addValue("speed_tgt", speedTarget);
    flightTelemetry.addValue("rl_cmd", actual.applied[RL]);
    flightTelemetry.addValue("rr_cmd", actual.applied[RR]);
    flightTelemetry.addValue("log_rows", count);
    flightTelemetry.addValue("log_full", regularLogFull);
  }
  flightTelemetry.update(ms, actual.armed, ITC_OUTPUT_MODE, configured && frame.ready);
}
#endif

// ---------------------------------------------------------------------------
void setup() {
#if defined(ITC_ATTITUDE_MAVLINK) && ITC_ATTITUDE_MAVLINK
  flightTelemetry.begin();
#endif
  Serial.begin(cfg::USB_BAUD);
  if (cfg::ESC_CURRENT_PIN >= 0) {
    analogReadResolution(12);
    analogReadAveraging(cfg::ESC_CURRENT_ADC_AVERAGING);  // Teensy averages several conversions
  }
  motors.begin();
#if defined(ITC_DISARMED_AUX_SERVOS) && ITC_DISARMED_AUX_SERVOS
  servo1.begin(lastServoDegrees);
  servo2.begin(lastServoDegrees);
#endif
  MagnetometerCalibration magCal;
  for (unsigned axis = 0; axis < 3; ++axis) {
    magCal.biasUt[axis] = cfg::MAG_BIAS_UT[axis];
    magCal.scale[axis] = cfg::MAG_SCALE[axis];
  }
  magCal.valid = cfg::MAG_CALIBRATION_ENABLED;
  configured = imu.begin(true, cfg::IMU_SPI_HZ, true) && radio.begin()
      && (!cfg::MAG_CALIBRATION_ENABLED || imu.setMagnetometerCalibration(magCal))
      && (!useMagnetometerHeading || cfg::MAG_CALIBRATION_ENABLED)
      && headingAdrc.configure(makeADRC_D(cfg::CAT_HEADING_WC, cfg::CAT_HEADING_KESO, cfg::CAT_HEADING_B0, Ts))
      && (!yawRateMode || yawRateAdrc.configure(
             makeBenchYawRateADRC(cfg::CAT_YAW_RATE_WC, cfg::CAT_YAW_RATE_KESO, cfg::CAT_HEADING_B0, Ts)))
      && speedAdrc.configure(makeBenchYawRateADRC(cfg::CAT_SPEED_WC, cfg::CAT_SPEED_KESO, cfg::CAT_SPEED_B0, Ts))
      && (!ITC_BENCH_SD_LOGGING || (card.begin(SdioConfig(FIFO_SDIO)) && openLog()));
  Serial.println(configured ? "Ready: arm at low throttle with CH7 low (manual)." : "Check configuration, IMU, magnetometer calibration, receiver and SD.");
  tickUs = micros();
}

void loop() {
  if (!configured) {
#if defined(ITC_ATTITUDE_MAVLINK) && ITC_ATTITUDE_MAVLINK
    publishFlightStatus(RcState{}, ControlFrame{});
#endif
    return;
  }
  const RcState rc = radio.update();
  motors.publishReceiver(rc);
  const uint32_t now = micros();
  const uint32_t elapsed = now - tickUs;
  if (elapsed < cfg::CONTROL_PERIOD_US) return;
  tickUs = now;
  updateCurrentFilter(elapsed * 1e-6);

  // A recovered sample must not hide an IMU timeout during an active run.
  const bool imuTimedOut = active && !freshTimestamp(now, lastFreshUs, cfg::CONTROL_TIMEOUT_US);
  const bool imuFresh = imu.readFresh(sample);
  if (imuFresh) {
    const uint32_t sampleDt = haveSample ? now - lastFreshUs : elapsed;
    attitude = estimator.update(sample, sampleDt * 1e-6f);
    lastFreshUs = now;
    haveSample = true;
    imuStep = sampleDt * 1e-6;
    updateSpeedEstimate(imuStep);
    magHeadingOk = compassHeading(magHeading, magNorm, imuStep);
    // Gyro-only heading for the serial check: starts at the compass, then only the gyro.
    if (!gyroHeadingSet && magHeadingOk) {
      gyroHeading = magHeading;
      gyroHeadingSet = true;
    } else if (gyroHeadingSet) {
      gyroHeading += cfg::CAT_HEADING_SIGN * remainder(attitude.yawDeg - gyroPreviousYaw, 360.0);
    }
    gyroPreviousYaw = attitude.yawDeg;
  }

  const MotorStatus status = motors.status();
#if defined(ITC_DISARMED_AUX_SERVOS) && ITC_DISARMED_AUX_SERVOS
  if (rc.valid && !status.armed && rc.armUs <= cfg::ARM_LOW_US) {
    const int target = rc.auxUs >= 1500 ? cfg::SERVO1_POSITION_2_DEG : cfg::SERVO1_POSITION_1_DEG;
    if (target != lastServoDegrees) {
      servo1.seek(target);
      servo2.seek(target);
      lastServoDegrees = target;
    }
  }
#endif
  ControlFrame frame{};
  frame.heartbeatUs = now;
  frame.ready = !finished && !imuTimedOut
      && haveSample && attitude.valid && rc.valid
      && now - lastFreshUs < cfg::CONTROL_TIMEOUT_US && elapsed < cfg::CONTROL_TIMEOUT_US;
  const bool run = frame.ready && status.armed && rc.armUs >= cfg::ARM_HIGH_US;

  const char* stopReason = nullptr;
  bool recordSample = false;
  rpmFeedbackUsed = false;
  uint32_t electricalRpm[MOTOR_COUNT];
  const bool haveRotorFeedback = cfg::USE_ERPM_EFFORT_FEEDBACK && motors.latestElectricalRpm(electricalRpm);
  if (!run) appliedSurge = appliedYaw = 0;

  if (run) {
    if (!active) {
      previousYaw = attitude.yawDeg;
      // Absolute start with the compass, otherwise the heading starts at 0.
      heading = headingTarget = (useMagnetometerHeading && magHeadingOk) ? magHeading : 0;
      thrustRL = thrustRR = surgeRequest = yawRequest = speedTarget = 0;
      autoMode = sawManual = false;
      headingGyroRun = 0;
      testKind = TEST_NONE;
      testPhase = 0;
      testEvent = nullptr;
      adrcTick = 0;
      uint32_t discardedErpm[MOTOR_COUNT];
      motors.readErpm(discardedErpm); // Start the telemetry window at arming.
      frontKickStartMs = millis();
      active = true;
    }
    const double yawStep = cfg::CAT_HEADING_SIGN * remainder(attitude.yawDeg - previousYaw, 360.0);
    heading += yawStep;
    headingGyroRun += yawStep;   // never corrected by the compass
    previousYaw = attitude.yawDeg;
    // Turn rate in the heading convention (same sign as the heading; CAT062: heading rising
    // while the raw gyro z was negative).
    yawRateMeas = cfg::CAT_HEADING_SIGN * attitude.filtered.gyroDps[2];
    // Pull the gyro heading slowly towards the compass (removes gyro drift).
    // Unwrapped: heading may go beyond 360 deg, only the difference is wrapped.
    if (useMagnetometerHeading && magHeadingOk && imuFresh) {
      heading += remainder(magHeading - heading, 360.0) * (imuStep / cfg::CAT_MAG_TAU_S);
    }

    const bool autoSwitch = rc.modeUs >= cfg::MODE_AUTO_US;
    if (!autoSwitch) sawManual = true;
    const float throttle = clampValue(float(rc.throttleUs - cfg::THROTTLE_LOW_US)
        / (throttleHighUs - cfg::THROTTLE_LOW_US), 0.0f, 1.0f);
    const float yawStick = clampValue((float(rc.yawUs) - 1500) / 500, -1.0f, 1.0f);
    maneuverSwitch = rc.maneuverUs >= cfg::TEST_SWITCH_ON_US;
    identSwitch = rc.identUs >= cfg::TEST_SWITCH_ON_US;

    // Heading and speed controllers run every adrcDivider-th loop (100 Hz).
    const bool adrcStep = adrcTick++ % adrcDivider == 0;
    if (adrcStep) {
      if (autoSwitch && sawManual) {
        if (!autoMode) {
          // Switch moment: both controllers start at the present state (no jump).
          headingTarget = heading;
          frame.ready = headingAdrc.reset(heading, appliedYaw)
              && speedAdrc.reset(measuredSpeed(), appliedSurge)
              && (!yawRateMode || yawRateAdrc.reset(yawRateMeas, appliedYaw));
          autoMode = true;
        }
        // CH8 / CH9 tests: abort, start on the switch-on edge, then step through the phases.
        const bool throttleOn = throttle >= cfg::CAT_AUTO_MIN_THROTTLE;
        const uint32_t ms = millis();
        if (testKind != TEST_NONE
            && (!throttleOn || !(testKind == TEST_IDENT ? identSwitch : maneuverSwitch))) {
          frame.ready = endTest("test_abort") && frame.ready;
        }
        const bool identEdge = identSwitch && !identSwitchPrev;
        const bool maneuverEdge = maneuverSwitch && !maneuverSwitchPrev;
        if (throttleOn && (identEdge || (maneuverEdge && testKind != TEST_IDENT))) {
          frame.ready = endTest("test_abort") && frame.ready;  // a running maneuver is replaced
          testKind = identEdge ? TEST_IDENT : TEST_MANEUVER;
          testPhase = 1;
          testStartMs = ms;
          testPsi0 = headingTarget;
          testEvent = identEdge ? "ident_start" : "maneuver_start";
          count = 0;                  // restart the log: the whole test fits into the 30 s
          regularLogFull = false;
        }
        maneuverSwitchPrev = maneuverSwitch;
        identSwitchPrev = identSwitch;
        if (testKind != TEST_NONE) {
          const double t = (ms - testStartMs) * 1e-3;
          const double* phaseEnd = testKind == TEST_IDENT ? identEndS : maneuverEndS;
          unsigned phase = 1;
          while (phase <= testPhases && t >= phaseEnd[phase - 1]) ++phase;
          if (phase > testPhases) frame.ready = endTest("test_done") && frame.ready;
          else testPhase = uint8_t(phase);
        }

        // Heading target and its rate. The yaw stick moves the target at a known rate; that
        // rate goes to the controller as feedforward (CAT_HEADING_RATE_FF). The CH8 steps
        // have no rate (a step has r_dot = 0 except at the jump itself).
        headingTargetRate = 0;
        yawRateTarget = 0;
        if (yawRateMode) {
          // Rate mode: the stick (or the CH8 rate steps) sets the turn rate directly.
          if (testKind == TEST_MANEUVER) yawRateTarget = maneuverRateDps[testPhase - 1];
          else if (testKind == TEST_NONE && fabsf(yawStick) > 0.05f)
            yawRateTarget = yawStick * cfg::CAT_YAW_RATE_DPS;
          headingTarget = heading;   // no heading hold; kept for the switch back to heading mode
        } else if (testKind == TEST_MANEUVER) {
          headingTarget = testPsi0 + maneuverOffsetDeg[testPhase - 1];  // yaw stick ignored
        } else if (testKind == TEST_NONE && fabsf(yawStick) > 0.05f) {
          headingTargetRate = yawStick * cfg::CAT_YAW_RATE_DPS;
          headingTarget += headingTargetRate * Ts;
        }
        speedTarget = throttle * cfg::CAT_SPEED_MAX_MPS;
        if (testKind == TEST_IDENT) {
          // Open loop: fixed rear thrusts; both controllers and the throttle are bypassed.
          thrustRL = identThrust[testPhase - 1][0];
          thrustRR = identThrust[testPhase - 1][1];
          surgeRequest = thrustRL + thrustRR;
          yawRequest = cfg::CAT_LEVER_ARM_M * (thrustRL - thrustRR);
          headingTarget = heading;
        } else {
          surgeRequest = throttle * 2 * cfg::CAT_THRUST_MAX_N;  // used if speed control is off
          frame.ready = frame.ready
              && (yawRateMode
                  ? yawRateAdrc.calculate(yawRateTarget, yawRateMeas, yawRequest)
                  : headingAdrc.calculate(headingTarget, cfg::CAT_HEADING_RATE_FF * headingTargetRate,
                                          heading, yawRequest))
              && (!enableSpeedControl || speedAdrc.calculate(speedTarget, measuredSpeed(), surgeRequest));
          if (!frame.ready) stopReason = "controller_calculate";
          if (!throttleOn) {
            // Throttle at zero, stick centred = stop (both motors off), also in auto.
            // Yaw stick deflected = turn on the spot, in heading mode (the target heading moves
            // at stick x CAT_YAW_RATE_DPS) and in yaw-rate mode. No forward thrust is
            // requested; with heading priority allocateRear() gives one rear motor just the
            // thrust |N|/b the moment needs (logs CRT002/CRT005: steering at low throttle
            // was lost because both motors were off).
            if (testKind == TEST_NONE && fabsf(yawStick) > 0.05f) {
              allocateRear(0.0, yawRequest, thrustRL, thrustRR);
            } else {
              thrustRL = thrustRR = 0;
            }
          } else {
            allocateRear(surgeRequest, yawRequest, thrustRL, thrustRR);
          }
        }
      } else {
        if (testKind != TEST_NONE) endTest("test_abort");  // CH7 low (or auto not allowed yet)
        maneuverSwitchPrev = maneuverSwitch;
        identSwitchPrev = identSwitch;
        // Manual: throttle pushes both, yaw stick right = more thrust on RL = turn right.
        autoMode = false;
        const double k = cfg::CAT_MANUAL_YAW_MIX * yawStick;
        thrustRL = cfg::CAT_THRUST_MAX_N * constrain(throttle + k, 0.0, 1.0);
        thrustRR = cfg::CAT_THRUST_MAX_N * constrain(throttle - k, 0.0, 1.0);
        surgeRequest = thrustRL + thrustRR;
        yawRequest = cfg::CAT_LEVER_ARM_M * (thrustRL - thrustRR);
        speedTarget = 0;
        headingTarget = heading;
      }
    }
    frame.commands.value[RL] = commandFromThrust(thrustRL);
    frame.commands.value[RR] = commandFromThrust(thrustRR);
    // Front ESC keep-alive (see Config.h): a very short non-zero command at arming and then
    // every CAT_FRONT_KICK_PERIOD_MS resets the ESC beacon timer, so the front motors stay quiet.
    if (cfg::CAT_FRONT_KICK_CMD > 0
        && (millis() - frontKickStartMs) % cfg::CAT_FRONT_KICK_PERIOD_MS < cfg::CAT_FRONT_KICK_MS) {
      frame.commands.value[FL] = cfg::CAT_FRONT_KICK_CMD;
      frame.commands.value[FR] = cfg::CAT_FRONT_KICK_CMD;
    }

    // What reached the water: measured rotor speed if available (as in Drone).
    double rl = thrustFromDshot(frame.commands.value[RL]);
    double rr = thrustFromDshot(frame.commands.value[RR]);
    if (haveRotorFeedback) {
      rl = thrustFromErpm(electricalRpm[RL]);
      rr = thrustFromErpm(electricalRpm[RR]);
      rpmFeedbackUsed = true;
    }
    appliedSurge = rl + rr;
    appliedYaw = cfg::CAT_LEVER_ARM_M * (rl - rr);
    if (adrcStep && autoMode && frame.ready && testKind != TEST_IDENT) {  // open loop: nothing to commit
      frame.ready = (yawRateMode ? yawRateAdrc.commit(appliedYaw) : headingAdrc.commit(appliedYaw))
          && (!enableSpeedControl || speedAdrc.commit(appliedSurge));
      if (!frame.ready) stopReason = "controller_commit";
    }
    recordSample = frame.ready && count < capacity && (count == 0 || now - lastLogUs >= 10000);
  }
  if (active && (!run || !frame.ready)) {
    if (!stopReason) {
      if (!rc.valid) stopReason = "rc_invalid";
      else if (rc.armUs <= cfg::ARM_LOW_US) stopReason = "arm_switch_low";
      else if (rc.armUs < cfg::ARM_HIGH_US) stopReason = "arm_switch_middle";
      else if (elapsed >= cfg::CONTROL_TIMEOUT_US) stopReason = "control_timeout";
      else if (imuTimedOut) stopReason = "imu_timeout";
      else if (!attitude.valid) stopReason = "attitude_invalid";
      else if (!status.armed) stopReason = "guard_disarmed";
      else stopReason = "control_unready";
    }
    finished = true;
    active = false;
    autoMode = false;
    testKind = TEST_NONE;
    testPhase = 0;
    frame.ready = false;
    frame.commands = MotorCommands{};
  }

  // The guard status is a snapshot from before publishing this cycle's proposal.
  motors.publishControl(frame);
#if defined(ITC_ATTITUDE_MAVLINK) && ITC_ATTITUDE_MAVLINK
  publishFlightStatus(rc, frame);
#endif
  printStatus(rc, status.armed);
  if (recordSample) {
    lastLogUs = now;
    captureRow(imuFresh, rc, status, frame, testEvent ? testEvent : (autoMode ? "auto" : "manual"));
    testEvent = nullptr;
    regularLogFull = count == capacity;
  } else if (stopReason) {
    captureRow(imuFresh, rc, status, frame, stopReason);
  }
  if (finished && !guardStopLogged) {
    const MotorStatus stopped = motors.status();
    if (!stopped.armed) {
      captureRow(imuFresh, rc, stopped, frame, "guard_stop");
      guardStopLogged = true;
    }
  }
  if (finished && guardStopLogged && rc.valid && rc.armUs <= cfg::ARM_LOW_US
      && freshTimestamp(micros(), rc.receivedUs, cfg::RC_TIMEOUT_US)) {
    // The unready frame keeps the guard disarmed throughout SD access.
    if (ITC_BENCH_SD_LOGGING && !saveLog()) {
      configured = false;
      Serial.println("SD write failed. Reset before the next run.");
      return;
    }
    if (ITC_BENCH_SD_LOGGING && !openLog()) {
      configured = false;
      Serial.println("Log saved, but opening the next CSV failed. Reset before the next run.");
      return;
    }
    count = 0;
    regularLogFull = false;
    guardStopLogged = false;
    finished = false;
    haveSample = false;
    tickUs = micros();
    Serial.println(ITC_BENCH_SD_LOGGING ? "Log saved. Ready: arm again at low throttle." : "SD logging off. Ready: arm again at low throttle.");
  }
}
