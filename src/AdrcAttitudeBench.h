// Teensy 4.1. Radio-commanded roll/pitch angles, heading changes, and collective thrust.
#pragma once
#include <ADRC.h>
#include "BenchHeightAdrc.h"
#include <BenchYawControl.h>
#include <Control.h>
#include <Motors.h>
#include <Receiver.h>
#include <Sensors.h>
#include <VerticalFilter.h>
#if defined(ITC_DISARMED_AUX_SERVOS) && ITC_DISARMED_AUX_SERVOS
#include <Servos.h>
itc::FeedbackServo servo1(36, A14);
itc::FeedbackServo servo2(37, A15);
bool servoPosition2Selected = false;
#endif
#include <SdFat.h>

#ifndef ITC_BENCH_SD_LOGGING
#define ITC_BENCH_SD_LOGGING 1
#endif

#ifndef ITC_BENCH_HEIGHT_CONTROL
#define ITC_BENCH_HEIGHT_CONTROL 0
#endif

#ifndef ITC_BENCH_HEIGHT_PREVIEW
#define ITC_BENCH_HEIGHT_PREVIEW 0
#endif
static_assert(!(ITC_BENCH_HEIGHT_PREVIEW && ITC_BENCH_HEIGHT_CONTROL), "Select one height mode.");

// Height used by the height controller (and logged as height_measured_m):
//   0 = filtered range sensor only (previous behaviour; any range dropout > 0.2 s = height fault)
//   1 = height estimator: stage 1 (range + barometer, AltitudeEstimator.h) and
//       stage 2 (complementary filter with the IMU, VerticalFilter.h). The barometer
//       bridges range dropouts, so they no longer stop the height loop.
// Both are always computed and logged, so a preview flight shows them side by side.
#ifndef ITC_BENCH_HEIGHT_SOURCE_CF
#define ITC_BENCH_HEIGHT_SOURCE_CF 0
#endif
using namespace itc;
namespace cfg = itc::config;

static_assert(ITC_OUTPUT_MODE == 2, "Select output mode 2 for the attitude bench test.");

constexpr bool enableYawControl = yawMode != BenchYawMode::Off;
constexpr bool useYawRate = yawMode == BenchYawMode::Rate;
inline double yawRateTarget(double stickDps) { return -stickDps; }
constexpr double dt = cfg::CONTROL_PERIOD_US * 1e-6;
const double maxCollectiveWeight = MOTOR_COUNT * thrustFromDshot(cfg::FLIGHT_MAX_COMMAND) / cfg::WEIGHT_N;
#ifdef ITC_BENCH_TILT_WC
constexpr double benchTiltWc = ITC_BENCH_TILT_WC;
#else
constexpr double benchTiltWc = cfg::TILT_ADRC_WC;
#endif
constexpr uint16_t throttleHighUs = 2000;
constexpr double yawWc = cfg::YAW_ADRC_WC; // Heading controller bandwidth.
constexpr double yawKeso = cfg::YAW_ADRC_KESO;
constexpr double yawB0 = cfg::YAW_ADRC_B0;

const AdrcCoefficients yawTuning = useYawRate
    ? makeBenchYawRateADRC(cfg::YAW_ADRC_RATE_WC, cfg::YAW_ADRC_RATE_KESO, yawB0, dt)
    : makeADRC_D(yawWc, yawKeso, yawB0, dt);
AdrcController roll, pitch, yaw;
TrackingDifferentiator rollTd(dt, cfg::ANGLE_TD_R0, cfg::ANGLE_TD_H0_S);
TrackingDifferentiator pitchTd(dt, cfg::ANGLE_TD_R0, cfg::ANGLE_TD_H0_S);

TDOutput tiltReference(TrackingDifferentiator& td, double target, double measured, bool entering) {
  if (!cfg::USE_ANGLE_TD) return {target, 0.0, true};
  if (entering && !td.reset(measured, 0.0)) return {};
  TDOutput ref = td.update(target);
  ref.dref *= cfg::ANGLE_TD_DREF_WEIGHT; // Scale rate feedforward at the controller input.
  return ref;
}
Imu imu;
RangeSensor rangeSensor;
Barometer barometer;
AltitudeEstimator altitude;                 // stage 1: range + barometer
VerticalComplementaryFilter vertical;       // stage 2: stage 1 + IMU -> height, velocity
// Must fit the range period (budget <= period - 4 ms). Short mode: 20 ms budget, 24 ms period.
constexpr uint32_t previewRangeBudgetUs = cfg::RANGE_BUDGET_US;
uint32_t rangeBudgetReadbackUs = 0;
BenchHeightAdrc height;
// Full throttle stick = this height. The range sensor in Short mode reaches ~1.3 m;
// above that the barometer alone carries the estimate (flagged "degraded") and the
// target is limited to HEIGHT_DEGRADED_CLIMB_M above the last range-sensor height.
constexpr float heightCeilingM = 1.5f;
float lastRangeHeightM = NAN;   // last height while the range sensor carried the estimate
// Height controller input when ITC_BENCH_HEIGHT_SOURCE_CF = 1: the complementary filter
// output is sampled once per controller period (the ADRC was designed for that period).
constexpr uint32_t heightPeriodUs = uint32_t(BenchHeightAdrc::period * 1e6 + 0.5);
uint32_t cfHeightStampUs = 0;
float controllerHeightM = NAN;   // what the height controller received (for the log)

bool usableCfHeight(const VerticalEstimate& cf, const Attitude& att) {
  return cf.valid && isfinite(cf.heightM) && att.valid
      && fabsf(att.rollDeg) <= cfg::MAX_TILT_DEG && fabsf(att.pitchDeg) <= cfg::MAX_TILT_DEG;
}

float heightRequest(uint16_t pulse) {
  return heightCeilingM * clampValue((float(pulse) - cfg::THROTTLE_LOW_US) / (throttleHighUs - cfg::THROTTLE_LOW_US), 0, 1);
}
uint32_t gyroClipCount[3] = {};
bool controlEngaged = false;
#if defined(ITC_RIG_PITCH_SEQUENCE) && ITC_RIG_PITCH_SEQUENCE
uint32_t pitchSequenceStartUs;
bool pitchSequenceFinished;
int8_t rigPitchTargetDeg;

int8_t rigPitchReference(uint32_t nowUs, bool starting) {
  if (starting) {
    pitchSequenceStartUs = nowUs;
    pitchSequenceFinished = false;
  }
  const uint32_t t = nowUs - pitchSequenceStartUs;
  // Hold level for 8 s, hold +8 degrees for 10 s, then hold level.
  if (t >= 18000000u) pitchSequenceFinished = true;
  return !pitchSequenceFinished && t >= 8000000u ? 8 : 0;
}
#endif
bool rpmFeedbackUsed = false;
AttitudeEstimator estimator;
Receiver radio;
Motors motors;
SdFs card;
FsFile logFile;

struct Row {
  uint32_t timeUs;
  float angle[4], requested[3], allocated[3];
  uint32_t loopUs, imuAgeUs, rcAgeUs;
  float accelG[3], gyroDps[3];
  uint32_t erpm[MOTOR_COUNT];
  uint16_t motor[MOTOR_COUNT], applied[MOTOR_COUNT], armUs, throttleUs;
  bool imuFresh, attitudeValid, rcValid, guardArmed, controlReady;
  uint16_t rollUs, pitchUs, yawUs;
  float relativeHeadingTarget;
  float yawRateDps;
#if ITC_BENCH_HEIGHT_CONTROL || ITC_BENCH_HEIGHT_PREVIEW
  int16_t measuredMm, targetMm;
#endif
  const char* event;
  float requestedCollectiveWeight, allocatedCollectiveWeight;
  uint32_t gyroClipCount[3];
  bool controlEngaged, rpmFeedbackUsed;
  uint16_t currentAdc;
};
constexpr unsigned capacity = 3000; // 30 seconds at 100 Hz.
// Keep the additional 100 Hz reference history in RAM1. RAM2 holds the main rows.
struct TiltReferences {
  float rollDeg, rollDps, pitchDeg, pitchDps;
};
TiltReferences tiltLog[capacity + 2];
#if defined(ITC_RIG_PITCH_SEQUENCE) && ITC_RIG_PITCH_SEQUENCE
int8_t rigPitchTargetLog[capacity + 2];
#endif
#if ITC_BENCH_HEIGHT_CONTROL || ITC_BENCH_HEIGHT_PREVIEW
// Keep height diagnostics in RAM1; the attitude buffer nearly fills RAM2.
struct RangeLog {
  RangeState reading;
  float limitedWeight, peakSignalMCPS, ambientMCPS;
  bool tracking, fault;
};
RangeLog rangeLog[capacity + 2];
BenchHeightAdrc::StepLog heightSteps[capacity + 2];
// Height estimator, packed small (RAM1 is nearly full): mm, mm/s, mm/s^2.
struct EstimatorLog {
  int16_t hCfMm, vCfMmps, biasMmps2, baroCorrMm;
  uint8_t weight250;   // range weight w * 250
  uint8_t flags;       // bit0-1 cf_mode, bit2 cf_valid, bit3 degraded, bit4 bridging
};
EstimatorLog estimatorLog[capacity + 2];

int16_t packMm(float metres) {
  return isfinite(metres) ? int16_t(lroundf(clampValue(metres * 1000.0f, -32000.0f, 32000.0f))) : INT16_MIN;
}
#endif
DMAMEM Row rows[capacity + 2]; // Reserve rows for the stop request and guard confirmation.
unsigned count = 0;
bool regularLogFull = false;
uint32_t tickUs, lastFreshUs, lastLogUs;
double heading, previousYaw;
double headingTarget;
bool configured, active, finished, haveSample, guardStopLogged;
ImuSample sample;
Attitude attitude;

bool openLog() {
  char name[16];
  for (unsigned i = 0; i < 1000; ++i) {
    snprintf(name, sizeof(name), logNameFormat, i);
    if (card.exists(name)) continue;
    if (!logFile.open(name, O_CREAT | O_EXCL | O_WRITE)) return false;
    logFile.println("us,roll_deg,pitch_deg,yaw_deg,relative_yaw_deg,roll_req_Nm,pitch_req_Nm,yaw_req_Nm,roll_alloc_Nm,pitch_alloc_Nm,yaw_alloc_Nm,FL_cmd,FR_cmd,RL_cmd,RR_cmd,"
                    "FL_applied,FR_applied,RL_applied,RR_applied,FL_erpm,FR_erpm,RL_erpm,RR_erpm,"
                    "accel_x_g,accel_y_g,accel_z_g,gyro_x_dps,gyro_y_dps,gyro_z_dps,"
                    "loop_us,imu_age_us,imu_fresh,attitude_valid,rc_age_us,rc_valid,"
                    "arm_us,throttle_us,guard_armed,control_ready,event,"
                    "collective_req_weight,collective_alloc_weight,control_engaged,"
                    "gyro_clip_x_count,gyro_clip_y_count,gyro_clip_z_count,"
                    "tilt_wc,tilt_keso,yaw_wc,yaw_keso,yaw_b0,ixx_kg_m2,iyy_kg_m2,izz_kg_m2,"
                    "roll_enabled,pitch_enabled,yaw_enabled,gyro_full_scale_dps,control_period_us,"
                    "mass_kg,dshot_thrust_model,motor_idle_cmd,motor_max_cmd,throttle_low_us,throttle_high_us,roll_target_deg,pitch_target_deg,yaw_stick_dps,relative_yaw_target_deg,yaw_mode,yaw_rate_dps,yaw_rate_target_dps,roll_ref_deg,roll_ref_dps,pitch_ref_deg,pitch_ref_dps,angle_td_enabled,angle_td_dref_weight"
#if ITC_BENCH_HEIGHT_CONTROL || ITC_BENCH_HEIGHT_PREVIEW
                    ",height_request_m,height_target_m,height_measured_m,height_step_us,height_step_request_m,"
                    "height_td_rate_mps,height_effort_req_N,height_commit_N,height_wc,height_keso,height_b0,"
                    "height_td_r0,height_td_h0_s,height_period_s,height_preview,height_limited_weight,height_tracking,height_fault,"
                    "range_started,range_polls,range_poll_errors,range_results,range_result_us,range_accepted_us,"
                    "range_status,range_bus_status,range_timeout,range_result_accepted,range_slant_m,range_raw_height_m,peak_signal_count_rate_MCPS,ambient_count_rate_MCPS,range_budget_readback_us,range_start_period_ms,"
                    "height_source_cf,h_cf_m,v_cf_mps,bias_cf_mps2,baro_corr_m,w_range,cf_mode,cf_valid,cf_degraded,bridging"
#endif
                    ",erpm_feedback_enabled,erpm_feedback_used,esc_current_adc,esc_current_A");
    return !logFile.getWriteError() && logFile.sync();
  }
  return false;
}

bool saveLog() {
  for (unsigned i = 0; i < count; ++i) {
    const Row& r = rows[i];
    RcState sticks;
    sticks.rollUs = r.rollUs;
    sticks.pitchUs = r.pitchUs;
    sticks.yawUs = r.yawUs;
    Setpoints target = mapCommands(sticks);
#if defined(ITC_RIG_PITCH_SEQUENCE) && ITC_RIG_PITCH_SEQUENCE
    target.pitchDeg = rigPitchTargetLog[i];
#endif
    logFile.printf("%lu", (unsigned long)r.timeUs);
    for (float x : r.angle) logFile.printf(",%.5f", x);
    for (float x : r.requested) logFile.printf(",%.6f", x);
    for (float x : r.allocated) logFile.printf(",%.6f", x);
    for (unsigned x : r.motor) logFile.printf(",%u", x);
    for (unsigned x : r.applied) logFile.printf(",%u", x);
    for (uint32_t x : r.erpm) {
      // An empty field means the ESC driver had no telemetry in this window.
      if (x == UINT32_MAX) logFile.print(',');
      else logFile.printf(",%lu", (unsigned long)x);
    }
    for (float x : r.accelG) logFile.printf(",%.5f", x);
    for (float x : r.gyroDps) logFile.printf(",%.5f", x);
    logFile.printf(",%lu,%lu,%u,%u,", (unsigned long)r.loopUs, (unsigned long)r.imuAgeUs,
                   unsigned(r.imuFresh), unsigned(r.attitudeValid));
    if (r.rcValid) logFile.printf("%lu", (unsigned long)r.rcAgeUs);
    logFile.printf(",%u,%u,%u,%u,%u,%s,%.6f,%.6f", unsigned(r.rcValid), unsigned(r.armUs),
                   unsigned(r.throttleUs), unsigned(r.guardArmed), unsigned(r.controlReady), r.event,
                   r.requestedCollectiveWeight, r.allocatedCollectiveWeight);
    logFile.printf(",%u", unsigned(r.controlEngaged));
    for (uint32_t clips : r.gyroClipCount) logFile.printf(",%lu", (unsigned long)clips);
    logFile.printf(",%.6f,%.6f,%.6f,%.6f,%.6f,%.8f,%.8f,%.8f",
                   benchTiltWc, cfg::TILT_ADRC_KESO, yawTuning.wc, yawTuning.kESO, yawTuning.b0,
                   cfg::IXX_KG_M2, cfg::IYY_KG_M2, cfg::IZZ_KG_M2);
    logFile.printf(",%u,%u,%u,%u,%lu,%.6f,%s,%u,%u,%u,%u",
                   unsigned(enableRollControl), unsigned(enablePitchControl), unsigned(enableYawControl),
                   Imu::benchGyroFullScaleDps, (unsigned long)cfg::CONTROL_PERIOD_US,
                   cfg::MASS_KG, "staircase_v1", unsigned(cfg::MOTOR_IDLE_COMMAND),
                   unsigned(cfg::FLIGHT_MAX_COMMAND), unsigned(cfg::THROTTLE_LOW_US), unsigned(throttleHighUs));
    logFile.printf(",%.4f,%.4f,%.4f,%.4f,%s,%.4f,%.4f", target.rollDeg, target.pitchDeg, target.yawDps,
                   r.relativeHeadingTarget, useYawRate ? "rate" : (enableYawControl ? "heading" : "off"),
                   r.yawRateDps, useYawRate ? yawRateTarget(target.yawDps) : 0.0);
    const auto& refs = tiltLog[i];
    logFile.printf(",%.4f,%.4f,%.4f,%.4f,%u,%.5g", refs.rollDeg, refs.rollDps,
                   refs.pitchDeg, refs.pitchDps, unsigned(cfg::USE_ANGLE_TD), cfg::ANGLE_TD_DREF_WEIGHT);
#if ITC_BENCH_HEIGHT_CONTROL || ITC_BENCH_HEIGHT_PREVIEW
    logFile.printf(",%.3f,%.3f,%.3f", heightRequest(r.throttleUs), r.targetMm * 0.001,
                   r.measuredMm < 0 ? NAN : r.measuredMm * 0.001);
    const auto& h = heightSteps[i];
    if (h.sampleUs) {
      logFile.printf(",%lu,%.4f,%.5f,%.6f,%.6f", (unsigned long)h.sampleUs,
                     h.requestM, h.referenceRateMps, h.requestedN, h.feedbackN);
    } else {
      logFile.print(",,,,,");
    }
    logFile.printf(",%.6f,%.6f,%.6f,%.6f,%.6f,%.6f", cfg::HEIGHT_ADRC_WC,
                   cfg::HEIGHT_ADRC_KESO, cfg::HEIGHT_ADRC_B0, cfg::HEIGHT_TD_R0,
                   cfg::HEIGHT_TD_H0_S, BenchHeightAdrc::period);
    const auto& d = rangeLog[i];
    const auto& v = d.reading;
    logFile.printf(",%u,%.6f,%u,%u,%u,%lu,%lu,%lu,%lu,%lu,%u,%u,%u,%u,%.4f,%.4f",
                   unsigned(ITC_BENCH_HEIGHT_PREVIEW), d.limitedWeight, unsigned(d.tracking),
                   unsigned(d.fault), unsigned(v.started), (unsigned long)v.polls,
                   (unsigned long)v.pollErrors, (unsigned long)v.results, (unsigned long)v.resultUs,
                   (unsigned long)v.acceptedUs, unsigned(v.status), unsigned(v.resultBusStatus),
                   unsigned(v.resultTimedOut), unsigned(v.resultAccepted), v.slantM, v.rawHeightM);
    logFile.printf(",%.5f,%.5f,%lu,%lu", d.peakSignalMCPS, d.ambientMCPS,
                   (unsigned long)rangeBudgetReadbackUs, (unsigned long)cfg::RANGE_PERIOD_MS);
    const auto& e = estimatorLog[i];
    logFile.printf(",%u", unsigned(ITC_BENCH_HEIGHT_SOURCE_CF));
    if (e.hCfMm == INT16_MIN) logFile.print(','); else logFile.printf(",%.3f", e.hCfMm * 0.001);
    logFile.printf(",%.3f,%.3f", e.vCfMmps * 0.001, e.biasMmps2 * 0.001);
    if (e.baroCorrMm == INT16_MIN) logFile.print(','); else logFile.printf(",%.3f", e.baroCorrMm * 0.001);
    logFile.printf(",%.3f,%u,%u,%u,%u", e.weight250 / 250.0, unsigned(e.flags & 3u),
                   unsigned((e.flags >> 2) & 1u), unsigned((e.flags >> 3) & 1u), unsigned((e.flags >> 4) & 1u));
#endif
    logFile.printf(",%u,%u", unsigned(cfg::USE_ERPM_EFFORT_FEEDBACK), unsigned(r.rpmFeedbackUsed));
    if (r.currentAdc == UINT16_MAX) {
      logFile.println(",,");
    } else {
      const float sensorMv = r.currentAdc * (3300.0f / 4095.0f) * cfg::ESC_CURRENT_DIVIDER_RATIO;
      logFile.printf(",%u,%.3f\n", unsigned(r.currentAdc),
                     (sensorMv - cfg::ESC_CURRENT_ZERO_MV) / cfg::ESC_CURRENT_MV_PER_AMP);
    }
  }
  const bool ok = !logFile.getWriteError() && logFile.sync();
  const bool closed = logFile.close();
  return ok && closed;
}

void captureRow(uint32_t elapsed, bool imuFresh, const RcState& rc,
                const MotorStatus& guard, const ControlFrame& frame,
                const FlightEffort& requested, const FlightEffort& allocated,
                const char* event, const TiltReferences& refs) {
  #if defined(ITC_RIG_PITCH_SEQUENCE) && ITC_RIG_PITCH_SEQUENCE
  rigPitchTargetLog[count] = controlEngaged ? rigPitchTargetDeg : 0;
#endif
  tiltLog[count] = refs;
  Row& r = rows[count++];
  r.timeUs = frame.heartbeatUs;
  r.angle[0] = attitude.rollDeg;
  r.angle[1] = attitude.pitchDeg;
  r.angle[2] = attitude.yawDeg;
  r.angle[3] = float(heading);
  r.requested[0] = float(requested.rollNm);
  r.requested[1] = float(requested.pitchNm);
  r.requested[2] = float(requested.yawNm);
  r.allocated[0] = float(allocated.rollNm);
  r.allocated[1] = float(allocated.pitchNm);
  r.allocated[2] = float(allocated.yawNm);
  for (unsigned axis = 0; axis < 3; ++axis) {
    r.accelG[axis] = sample.accelG[axis];
    r.gyroDps[axis] = sample.gyroDps[axis];
  }
  for (unsigned i = 0; i < MOTOR_COUNT; ++i) {
    r.motor[i] = frame.commands.value[i];
    r.applied[i] = guard.applied[i];
  }
  motors.readErpm(r.erpm);
  r.loopUs = elapsed;
  r.imuAgeUs = r.timeUs - lastFreshUs;
  r.rcAgeUs = r.timeUs - rc.receivedUs;
  r.armUs = rc.armUs;
  r.throttleUs = rc.throttleUs;
  r.imuFresh = imuFresh;
  r.attitudeValid = attitude.valid;
  r.rcValid = rc.valid;
  r.guardArmed = guard.armed;
  r.controlReady = frame.ready;
  r.rollUs = rc.rollUs;
  r.pitchUs = rc.pitchUs;
  r.yawUs = rc.yawUs;
  r.relativeHeadingTarget = float(headingTarget);
  r.yawRateDps = attitude.filtered.gyroDps[2];
  r.event = event;
#if ITC_BENCH_HEIGHT_CONTROL || ITC_BENCH_HEIGHT_PREVIEW
  rangeLog[count - 1] = {rangeSensor.state(), float(height.collectiveWeight),
                         rangeSensor.state().results ? rangeSensor.peakSignalMCPS() : NAN,
                         rangeSensor.state().results ? rangeSensor.ambientMCPS() : NAN, height.tracking(), height.faulted()};
  heightSteps[count - 1] = height.lastStep;
  {
    const VerticalEstimate& cf = vertical.state();
    const AltitudeEstimate& fused = altitude.state();
    EstimatorLog& e = estimatorLog[count - 1];
    e.hCfMm = packMm(cf.valid ? cf.heightM : NAN);
    e.vCfMmps = packMm(cf.velocityMps);
    e.biasMmps2 = packMm(cf.biasMps2);
    e.baroCorrMm = packMm(fused.baroCorrM);
    e.weight250 = uint8_t(lroundf(clampValue(fused.weight, 0.0f, 1.0f) * 250.0f));
    e.flags = uint8_t((unsigned(cf.mode) & 3u) | (cf.valid ? 4u : 0u)
        | (cf.degraded ? 8u : 0u) | (fused.bridging ? 16u : 0u));
  }
  r.targetMm = lroundf(height.targetM * 1000);
  r.measuredMm = frame.heightReady && isfinite(controllerHeightM) ? lroundf(controllerHeightM * 1000) : -1;
#endif
  r.controlEngaged = controlEngaged;
  r.currentAdc = cfg::ESC_CURRENT_PIN < 0 ? UINT16_MAX : analogRead(cfg::ESC_CURRENT_PIN);
  r.rpmFeedbackUsed = rpmFeedbackUsed && frame.ready;
  for (unsigned axis = 0; axis < 3; ++axis) r.gyroClipCount[axis] = gyroClipCount[axis];
  r.requestedCollectiveWeight = float(requested.collectiveWeight);
  r.allocatedCollectiveWeight = float(allocated.collectiveWeight);
}

#if defined(ITC_ATTITUDE_MAVLINK) && ITC_ATTITUDE_MAVLINK
#include <FlightTelemetry.h>
FlightTelemetry flightTelemetry;

void publishFlightStatus(const RcState& rc, const ControlFrame& frame,
                         const FlightEffort& request, const FlightEffort& allocated) {
  const uint32_t ms = millis();
  const MotorStatus actual = motors.status();
  if (flightTelemetry.snapshotDue(ms)) {
    flightTelemetry.beginSnapshot(ms);
    flightTelemetry.addValue("setup_ok", configured);
    flightTelemetry.addValue("armed", actual.armed);
    flightTelemetry.addValue("rc_ok", rc.valid);
    flightTelemetry.addValue("ctrl_ok", frame.ready);
    flightTelemetry.addValue("engaged", controlEngaged);
    flightTelemetry.addValue("thr_us", rc.throttleUs);
    flightTelemetry.addValue("roll_deg", attitude.valid ? attitude.rollDeg : NAN);
    flightTelemetry.addValue("pitch_deg", attitude.valid ? attitude.pitchDeg : NAN);
    flightTelemetry.addValue("yaw_deg", attitude.valid ? attitude.yawDeg : NAN);
    flightTelemetry.addValue("coll_req", request.collectiveWeight);
    flightTelemetry.addValue("coll_act", allocated.collectiveWeight);
    flightTelemetry.addValue("fl_cmd", actual.applied[0]);
    flightTelemetry.addValue("fr_cmd", actual.applied[1]);
    flightTelemetry.addValue("rl_cmd", actual.applied[2]);
    flightTelemetry.addValue("rr_cmd", actual.applied[3]);
    flightTelemetry.addValue("h_preview", ITC_BENCH_HEIGHT_PREVIEW);
    flightTelemetry.addValue("h_ok", frame.heightReady);
    const auto& fused = altitude.state();
    flightTelemetry.addValue("hf_m", fused.heightM);
    flightTelemetry.addValue("hf_ok", usableFusedHeight(fused, attitude, micros()));
    flightTelemetry.addValue("hf_w", fused.weight);
    flightTelemetry.addValue("hf_baro", fused.baroCorrM);
    const auto& cf = vertical.state();
    flightTelemetry.addValue("hcf_m", cf.valid ? cf.heightM : NAN);
    flightTelemetry.addValue("hcf_vz", cf.velocityMps);
    flightTelemetry.addValue("hcf_deg", cf.degraded);
    flightTelemetry.addValue("height_m", frame.heightReady ? rangeSensor.state().heightM : NAN);
    flightTelemetry.addValue("h_req_m", rc.valid ? heightRequest(rc.throttleUs) : NAN);
    flightTelemetry.addValue("h_fault", height.faulted());
    flightTelemetry.addValue("log_rows", count);
    flightTelemetry.addValue("log_full", regularLogFull);
  }
  flightTelemetry.update(ms, actual.armed, ITC_OUTPUT_MODE, configured && frame.ready);
}
#endif

void setup() {
#if defined(ITC_ATTITUDE_MAVLINK) && ITC_ATTITUDE_MAVLINK
  flightTelemetry.begin();
#endif
  Serial.begin(cfg::USB_BAUD);
  if (cfg::ESC_CURRENT_PIN >= 0) analogReadResolution(12);
  motors.begin();
#if defined(ITC_DISARMED_AUX_SERVOS) && ITC_DISARMED_AUX_SERVOS
  servo1.begin(cfg::SERVO1_POSITION_1_DEG);
  servo2.begin(cfg::SERVO2_POSITION_1_DEG);
#endif
  if (ITC_BENCH_HEIGHT_PREVIEW && !(height.begin() && rangeSensor.begin(cfg::MAX_SLANT_M, previewRangeBudgetUs)))
    Serial.println("Height preview unavailable. Manual collective selected.");
  configured = imu.begin(true, cfg::IMU_SPI_HZ, true) && radio.begin()
      && (!ITC_BENCH_HEIGHT_CONTROL || (height.begin() && rangeSensor.begin(cfg::MAX_SLANT_M)))
      && (!enableRollControl || roll.configure(makeADRC_D(benchTiltWc, cfg::TILT_ADRC_KESO, cfg::ROLL_ADRC_B0, dt)))
      && (!enablePitchControl || pitch.configure(makeADRC_D(benchTiltWc, cfg::TILT_ADRC_KESO, cfg::PITCH_ADRC_B0, dt)))
      && (!enableYawControl || yaw.configure(yawTuning))
      && allocateFlightEffort(FlightEffort{}, true).commands.valid
      && (!ITC_BENCH_SD_LOGGING || (card.begin(SdioConfig(FIFO_SDIO)) && openLog()));
  if (ITC_BENCH_HEIGHT_PREVIEW || ITC_BENCH_HEIGHT_CONTROL) barometer.begin();
  if (rangeSensor.state().started) rangeBudgetReadbackUs = rangeSensor.timingBudgetUs();
  Serial.println(configured ? "Ready: arm at low throttle." : "Check configuration, IMU, receiver and SD.");
  tickUs = micros();
}

void loop() {
  if (!configured) {
#if defined(ITC_ATTITUDE_MAVLINK) && ITC_ATTITUDE_MAVLINK
    publishFlightStatus(RcState{}, ControlFrame{}, FlightEffort{}, FlightEffort{});
#endif
    return;
  }
  const RcState rc = radio.update();
  motors.publishReceiver(rc);
  const uint32_t now = micros();
  const uint32_t elapsed = now - tickUs;
  if (elapsed < cfg::CONTROL_PERIOD_US) return;
  tickUs = now;

  // A recovered sample must not hide an IMU timeout during an active run.
  const bool imuTimedOut = active &&
      !freshTimestamp(now, lastFreshUs, cfg::CONTROL_TIMEOUT_US);
  const bool imuFresh = imu.readFresh(sample);
  if (imuFresh) {
    const uint32_t sampleDt = haveSample ? now - lastFreshUs : elapsed;
    attitude = estimator.update(sample, sampleDt * 1e-6f);
    lastFreshUs = now;
    haveSample = true;
  }

  const MotorStatus status = motors.status();
#if defined(ITC_DISARMED_AUX_SERVOS) && ITC_DISARMED_AUX_SERVOS
  if (rc.valid && !status.armed && rc.armUs <= cfg::ARM_LOW_US) {
    const bool selectPosition2 = rc.auxUs >= 1500;
    if (selectPosition2 != servoPosition2Selected) {
      servo1.seek(selectPosition2 ? cfg::SERVO1_POSITION_2_DEG : cfg::SERVO1_POSITION_1_DEG);
      servo2.seek(selectPosition2 ? cfg::SERVO2_POSITION_2_DEG : cfg::SERVO2_POSITION_1_DEG);
      servoPosition2Selected = selectPosition2;
    }
  }
#endif
  ControlFrame frame{};
  frame.heartbeatUs = now;
  frame.ready = !finished && !imuTimedOut
      && haveSample && attitude.valid && rc.valid
      && now - lastFreshUs < cfg::CONTROL_TIMEOUT_US && elapsed < cfg::CONTROL_TIMEOUT_US;
  bool engage = rc.throttleUs > cfg::THROTTLE_LOW_US;
  if (ITC_BENCH_HEIGHT_CONTROL || ITC_BENCH_HEIGHT_PREVIEW) {
    if (!status.armed) rangeSensor.restartIfSilent(now);  // a restart blocks a few ms: never while armed
    const RangeState& reading = rangeSensor.update(attitude, now);
    const BarometerState& pressure = barometer.update(micros());
    const uint32_t afterRead = micros();
    const AltitudeEstimate& fused = altitude.update(reading, pressure, afterRead);
    const VerticalEstimate& cf = vertical.update(attitude, fused, elapsed * 1e-6f, afterRead);
    float request = heightRequest(rc.throttleUs);
    uint32_t heightStampUs;
    if (ITC_BENCH_HEIGHT_SOURCE_CF) {
      // h_cf is new every cycle; hand it to the controller once per controller period.
      if (cfHeightStampUs == 0 || afterRead - cfHeightStampUs >= heightPeriodUs) cfHeightStampUs = afterRead;
      heightStampUs = cfHeightStampUs;
      controllerHeightM = cf.heightM;
      frame.heightReady = usableCfHeight(cf, attitude);
      // Barometer only for a while: climb at most HEIGHT_DEGRADED_CLIMB_M above the last
      // height the range sensor carried, until it is back.
      if (cf.valid && !cf.degraded) lastRangeHeightM = cf.heightM;
      if (cf.degraded && isfinite(lastRangeHeightM))
        request = fminf(request, lastRangeHeightM + cfg::HEIGHT_DEGRADED_CLIMB_M);
    } else {
      heightStampUs = reading.acceptedUs;
      controllerHeightM = reading.heightM;
      frame.heightReady = usableHeight(reading, attitude, afterRead);
    }
    frame.heightSampleUs = heightStampUs;
    height.update(heightStampUs, controllerHeightM, request,
                  frame.heightReady, status.armed && frame.ready && rc.armUs >= cfg::ARM_HIGH_US,
                  rc.valid && rc.armUs <= cfg::ARM_LOW_US, maxCollectiveWeight);
    frame.ready = frame.ready && freshTimestamp(afterRead, lastFreshUs, cfg::CONTROL_TIMEOUT_US);
    if (ITC_BENCH_HEIGHT_CONTROL) {
      frame.ready = frame.ready && frame.heightReady && !height.faulted();
      engage = height.tracking();
    }
  }
  const bool run = frame.ready && status.armed && rc.armUs >= cfg::ARM_HIGH_US;

  const char* stopReason = nullptr;
  bool resetOk = true;
  bool recordSample = false;
  rpmFeedbackUsed = false;
  uint32_t electricalRpm[MOTOR_COUNT];
  const bool haveRotorFeedback = cfg::USE_ERPM_EFFORT_FEEDBACK && motors.latestElectricalRpm(electricalRpm);
  FlightEffort effort;
  TiltReferences refs{NAN, NAN, NAN, NAN};
  FlightAllocation allocation;
  if (run) {
    if (!active) {
      previousYaw = attitude.yawDeg;
      heading = 0;
      headingTarget = 0;
      uint32_t discardedErpm[MOTOR_COUNT];
      motors.readErpm(discardedErpm); // Start the telemetry window at arming.
      active = true;
    }
    heading += remainder(attitude.yawDeg - previousYaw, 360.0);
    previousYaw = attitude.yawDeg;
    if (engage) {
      const double yawMeasurement = useYawRate ? attitude.filtered.gyroDps[2] : heading;
      if (!controlEngaged) {
        resetOk = (!enableRollControl || roll.reset(attitude.rollDeg, 0))
            && (!enablePitchControl || pitch.reset(attitude.pitchDeg, 0))
            && (!enableYawControl || yaw.reset(yawMeasurement, 0));
      }
      Setpoints target = mapCommands(rc);
#if defined(ITC_RIG_PITCH_SEQUENCE) && ITC_RIG_PITCH_SEQUENCE
      rigPitchTargetDeg = rigPitchReference(now, !controlEngaged);
      target.pitchDeg = rigPitchTargetDeg;
#endif
      if (yawMode == BenchYawMode::Heading) headingTarget += target.yawDps * (elapsed * 1e-6);
      // Linear in thrust above the low-throttle threshold used for arming.
      const float throttle = clampValue(float(rc.throttleUs - cfg::THROTTLE_LOW_US)
          / (throttleHighUs - cfg::THROTTLE_LOW_US), 0.0f, 1.0f);
      if (ITC_BENCH_HEIGHT_CONTROL) {
        effort.collectiveWeight = height.collectiveWeight;
      } else {
#ifdef ITC_BENCH_FIXED_COLLECTIVE_WEIGHT
        effort.collectiveWeight = ITC_BENCH_FIXED_COLLECTIVE_WEIGHT;
#else
        effort.collectiveWeight = throttle * maxCollectiveWeight;
#endif
      }
      const TDOutput rollRef = enableRollControl
          ? tiltReference(rollTd, target.rollDeg, attitude.rollDeg, !controlEngaged) : TDOutput{};
      const TDOutput pitchRef = enablePitchControl
          ? tiltReference(pitchTd, target.pitchDeg, attitude.pitchDeg, !controlEngaged) : TDOutput{};
      if (rollRef.valid) { refs.rollDeg = rollRef.ref; refs.rollDps = rollRef.dref; }
      if (pitchRef.valid) { refs.pitchDeg = pitchRef.ref; refs.pitchDps = pitchRef.dref; }
      frame.ready = resetOk && (!enableRollControl || (rollRef.valid &&
          roll.calculate(rollRef.ref, rollRef.dref, attitude.rollDeg, effort.rollNm)))
          && (!enablePitchControl || (pitchRef.valid &&
          pitch.calculate(pitchRef.ref, pitchRef.dref, attitude.pitchDeg, effort.pitchNm)))
          && (!enableYawControl || yaw.calculate(useYawRate ? yawRateTarget(target.yawDps) : headingTarget, yawMeasurement, effort.yawNm));
      if (!frame.ready) {
        stopReason = resetOk ? "controller_calculate" : "controller_reset";
      } else {
        allocation = allocateFlightEffort(effort, true);
        if (allocation.commands.valid && haveRotorFeedback) {
          allocation.allocated = estimateRotorEffort(electricalRpm);
          rpmFeedbackUsed = true;
        }
        frame.ready = allocation.commands.valid && (!enableRollControl || roll.commit(allocation.allocated.rollNm))
            && (!enablePitchControl || pitch.commit(allocation.allocated.pitchNm))
            && (!enableYawControl || yaw.commit(allocation.allocated.yawNm))
            && (!ITC_BENCH_HEIGHT_CONTROL || height.commit(allocation.allocated.collectiveWeight));
        if (!frame.ready) {
          stopReason = allocation.commands.valid ? "controller_commit" : "allocation";
        } else {
          frame.commands = allocation.commands;
        }
      }
    }
    // The preview observer sees the plant input selected by manual throttle and the allocator.
    if (!engage && haveRotorFeedback) {
      allocation.allocated = estimateRotorEffort(electricalRpm);
      rpmFeedbackUsed = true;
    }
    if (ITC_BENCH_HEIGHT_PREVIEW) height.commit(frame.ready ? allocation.allocated.collectiveWeight : 0);
    controlEngaged = frame.ready && engage;
    recordSample = frame.ready && count < capacity && (count == 0 || now - lastLogUs >= 10000);
  }
  if (active && imuFresh) {
    for (unsigned axis = 0; axis < 3; ++axis) {
      if (sample.gyroClipMask & (1u << axis)) ++gyroClipCount[axis];
    }
  }
  if (active && (!run || !frame.ready)) {
    if (!stopReason) {
      if (!rc.valid) stopReason = "rc_invalid";
      else if (rc.armUs <= cfg::ARM_LOW_US) stopReason = "arm_switch_low";
      else if (rc.armUs < cfg::ARM_HIGH_US) stopReason = "arm_switch_middle";
      else if (elapsed >= cfg::CONTROL_TIMEOUT_US) stopReason = "control_timeout";
      else if (imuTimedOut) stopReason = "imu_timeout";
      else if (!attitude.valid) stopReason = "attitude_invalid";
      else if (ITC_BENCH_HEIGHT_CONTROL && (!frame.heightReady || height.faulted())) stopReason = "height_fault";
      else if (!status.armed) stopReason = "guard_disarmed";
      else stopReason = "control_unready";
    }
    finished = true;
    active = false;
    controlEngaged = false;
    frame.ready = false;
    frame.commands = MotorCommands{};
  }

  // The guard status is a snapshot from before publishing this cycle's proposal.
  motors.publishControl(frame);
#if defined(ITC_ATTITUDE_MAVLINK) && ITC_ATTITUDE_MAVLINK
  publishFlightStatus(rc, frame, effort, allocation.allocated);
#endif
  if (recordSample) {
    lastLogUs = now;
    captureRow(elapsed, imuFresh, rc, status, frame, effort, allocation.allocated, "sample", refs);
    regularLogFull = count == capacity;
  } else if (stopReason) {
    captureRow(elapsed, imuFresh, rc, status, frame, effort, FlightEffort{}, stopReason, refs);
  }
  if (finished && !guardStopLogged) {
    const MotorStatus stopped = motors.status();
    if (!stopped.armed) {
      captureRow(elapsed, imuFresh, rc, stopped, frame, FlightEffort{}, FlightEffort{}, "guard_stop", {NAN, NAN, NAN, NAN});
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
    for (uint32_t& clips : gyroClipCount) clips = 0;
    guardStopLogged = false;
    finished = false;

    // Require a fresh IMU sample and restart timing after the blocking SD work.
    // The guard must see arm low again before it can accept a new arm edge.
    haveSample = false;
    tickUs = micros();
    Serial.println(ITC_BENCH_SD_LOGGING ? "Log saved. Ready: arm again at low throttle." : "SD logging off. Ready: arm again at low throttle.");
  }
}
