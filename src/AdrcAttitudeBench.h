// Teensy 4.1. Radio-commanded roll/pitch angles, heading changes, and collective thrust.
#pragma once
#include <ADRC.h>
#include <BenchYawControl.h>
#include <Control.h>
#include <Motors.h>
#include <Receiver.h>
#include <Sensors.h>
#include <SdFat.h>

#ifndef ITC_BENCH_SD_LOGGING
#define ITC_BENCH_SD_LOGGING 1
#endif

using namespace itc;
namespace cfg = itc::config;

static_assert(ITC_OUTPUT_MODE == 2, "Select output mode 2 for the attitude bench test.");

constexpr bool enableYawControl = yawMode != BenchYawMode::Off;
constexpr bool useYawRate = yawMode == BenchYawMode::Rate;
constexpr double dt = cfg::CONTROL_PERIOD_US * 1e-6;
constexpr double maxCollectiveWeight = MOTOR_COUNT * cfg::THRUST_N_PER_RAW_DSHOT_SQ
    * cfg::FLIGHT_MAX_COMMAND * cfg::FLIGHT_MAX_COMMAND / cfg::WEIGHT_N;
constexpr uint16_t throttleHighUs = 2000;
constexpr double yawWc = cfg::YAW_ADRC_WC; // Heading controller bandwidth.
constexpr double yawKeso = cfg::YAW_ADRC_KESO;
constexpr double yawB0 = cfg::YAW_ADRC_B0;



const AdrcCoefficients yawTuning = useYawRate
    ? makeBenchYawRateADRC(cfg::YAW_ADRC_RATE_WC, cfg::YAW_ADRC_RATE_KESO, yawB0, dt)
    : makeADRC_D(yawWc, yawKeso, yawB0, dt);
AdrcController roll, pitch, yaw;
Imu imu;
uint32_t gyroClipCount[3] = {};
bool controlEngaged = false;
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
  const char* event;
  float requestedCollectiveWeight, allocatedCollectiveWeight;
  uint32_t gyroClipCount[3];
  bool controlEngaged;
};
constexpr unsigned capacity = 3000; // 30 seconds at 100 Hz.
DMAMEM Row rows[capacity + 2]; // Reserve rows for the stop request and guard confirmation.
unsigned count = 0;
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
                    "mass_kg,thrust_n_per_dshot_sq,motor_idle_cmd,motor_max_cmd,throttle_low_us,throttle_high_us,roll_target_deg,pitch_target_deg,yaw_stick_dps,relative_yaw_target_deg,yaw_mode,yaw_rate_dps,yaw_rate_target_dps");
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
    const Setpoints target = mapCommands(sticks);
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
                   cfg::TILT_ADRC_WC, cfg::TILT_ADRC_KESO, yawTuning.wc, yawTuning.kESO, yawTuning.b0,
                   cfg::IXX_KG_M2, cfg::IYY_KG_M2, cfg::IZZ_KG_M2);
    logFile.printf(",%u,%u,%u,%u,%lu,%.6f,%.10g,%u,%u,%u,%u",
                   unsigned(enableRollControl), unsigned(enablePitchControl), unsigned(enableYawControl),
                   Imu::benchGyroFullScaleDps, (unsigned long)cfg::CONTROL_PERIOD_US,
                   cfg::MASS_KG, cfg::THRUST_N_PER_RAW_DSHOT_SQ, unsigned(cfg::MOTOR_IDLE_COMMAND),
                   unsigned(cfg::FLIGHT_MAX_COMMAND), unsigned(cfg::THROTTLE_LOW_US), unsigned(throttleHighUs));
    logFile.printf(",%.4f,%.4f,%.4f,%.4f,%s,%.4f,%.4f\n", target.rollDeg, target.pitchDeg, target.yawDps,
                   r.relativeHeadingTarget, useYawRate ? "rate" : (enableYawControl ? "heading" : "off"),
                   r.yawRateDps, useYawRate ? target.yawDps : 0.0);
  }
  const bool ok = !logFile.getWriteError() && logFile.sync();
  const bool closed = logFile.close();
  return ok && closed;
}

void captureRow(uint32_t elapsed, bool imuFresh, const RcState& rc,
                const MotorStatus& guard, const ControlFrame& frame,
                const FlightEffort& requested, const FlightEffort& allocated,
                const char* event) {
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
  r.controlEngaged = controlEngaged;
  for (unsigned axis = 0; axis < 3; ++axis) r.gyroClipCount[axis] = gyroClipCount[axis];
  r.requestedCollectiveWeight = float(requested.collectiveWeight);
  r.allocatedCollectiveWeight = float(allocated.collectiveWeight);
}

void setup() {
  Serial.begin(cfg::USB_BAUD);
  motors.begin();
  configured = imu.begin(true, cfg::IMU_SPI_HZ, true) && radio.begin()
      && (!enableRollControl || roll.configure(makeADRC_D(cfg::TILT_ADRC_WC, cfg::TILT_ADRC_KESO, cfg::ROLL_ADRC_B0, dt)))
      && (!enablePitchControl || pitch.configure(makeADRC_D(cfg::TILT_ADRC_WC, cfg::TILT_ADRC_KESO, cfg::PITCH_ADRC_B0, dt)))
      && (!enableYawControl || yaw.configure(yawTuning))
      && allocateFlightEffort(FlightEffort{}, true).commands.valid
      && (!ITC_BENCH_SD_LOGGING || (card.begin(SdioConfig(FIFO_SDIO)) && openLog()));
  Serial.println(configured ? "Ready: arm at low throttle." : "Check configuration, IMU, receiver and SD.");
  tickUs = micros();
}

void loop() {
  if (!configured) return;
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
  ControlFrame frame{};
  frame.heartbeatUs = now;
  frame.ready = !finished && count < capacity && !imuTimedOut
      && haveSample && attitude.valid && rc.valid
      && now - lastFreshUs < cfg::CONTROL_TIMEOUT_US && elapsed < cfg::CONTROL_TIMEOUT_US;
  const bool run = frame.ready && status.armed && rc.armUs >= cfg::ARM_HIGH_US;

  const char* stopReason = nullptr;
  bool resetOk = true;
  bool recordSample = false;
  FlightEffort effort;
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
    if (rc.throttleUs > cfg::THROTTLE_LOW_US) {
      const double yawMeasurement = useYawRate ? attitude.filtered.gyroDps[2] : heading;
      if (!controlEngaged) {
        resetOk = (!enableRollControl || roll.reset(attitude.rollDeg, 0))
            && (!enablePitchControl || pitch.reset(attitude.pitchDeg, 0))
            && (!enableYawControl || yaw.reset(yawMeasurement, 0));
      }
      const Setpoints target = mapCommands(rc);
      if (yawMode == BenchYawMode::Heading) headingTarget += target.yawDps * (elapsed * 1e-6);
      // Linear in thrust above the low-throttle threshold used for arming.
      const float throttle = clampValue(float(rc.throttleUs - cfg::THROTTLE_LOW_US)
          / (throttleHighUs - cfg::THROTTLE_LOW_US), 0.0f, 1.0f);
      effort.collectiveWeight = throttle * maxCollectiveWeight;
      frame.ready = resetOk && (!enableRollControl || roll.calculate(target.rollDeg, attitude.rollDeg, effort.rollNm))
          && (!enablePitchControl || pitch.calculate(target.pitchDeg, attitude.pitchDeg, effort.pitchNm))
          && (!enableYawControl || yaw.calculate(useYawRate ? target.yawDps : headingTarget, yawMeasurement, effort.yawNm));
      if (!frame.ready) {
        stopReason = resetOk ? "controller_calculate" : "controller_reset";
      } else {
        allocation = allocateFlightEffort(effort, true);
        frame.ready = allocation.commands.valid && (!enableRollControl || roll.commit(allocation.allocated.rollNm))
            && (!enablePitchControl || pitch.commit(allocation.allocated.pitchNm))
            && (!enableYawControl || yaw.commit(allocation.allocated.yawNm));
        if (!frame.ready) {
          stopReason = allocation.commands.valid ? "controller_commit" : "allocation";
        } else {
          frame.commands = allocation.commands;
        }
      }
    }
    controlEngaged = frame.ready && rc.throttleUs > cfg::THROTTLE_LOW_US;
    recordSample = frame.ready && (count == 0 || now - lastLogUs >= 10000);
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
      else if (!status.armed) stopReason = "guard_disarmed";
      else stopReason = "buffer_full";
    }
    finished = true;
    active = false;
    controlEngaged = false;
    frame.ready = false;
    frame.commands = MotorCommands{};
  }

  // The guard status is a snapshot from before publishing this cycle's proposal.
  motors.publishControl(frame);
  if (recordSample) {
    lastLogUs = now;
    captureRow(elapsed, imuFresh, rc, status, frame, effort, allocation.allocated, "sample");
  } else if (stopReason) {
    captureRow(elapsed, imuFresh, rc, status, frame, effort, FlightEffort{}, stopReason);
  }
  if (finished && !guardStopLogged) {
    const MotorStatus stopped = motors.status();
    if (!stopped.armed) {
      captureRow(elapsed, imuFresh, rc, stopped, frame, FlightEffort{}, FlightEffort{}, "guard_stop");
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
