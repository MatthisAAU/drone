// Standalone motors-off VL53L1X surface and distance test for Teensy 4.1.
#include <Sensors.h>
#include <Control.h>
#include <SdFat.h>

using namespace itc;
namespace cfg = itc::config;

Imu imu;
RangeSensor ranger;
AttitudeEstimator estimator;
Attitude attitude;
SdFs card;
constexpr uint32_t testBudgetUs = 33000; // Long mode; leave margin inside the 50 ms start interval.
uint32_t readbackBudgetUs;
constexpr uint32_t durationUs = 30000000;
constexpr uint16_t distancesMm[] = {300, 500, 750};
struct Reading {
  uint32_t elapsed, gap, acceptedAge;
  float slant, vertical, filtered, roll, pitch;
  uint8_t status, bus, timeout, accepted, attitudeOk;
  float peakSignalMCPS, ambientMCPS;
};
Reading readings[1024];
unsigned used, trial, accepted, signals, wraps, dropped;
uint32_t startUs, lastTick, lastImu, lastResult, lastAccepted, startPolls, startErrors;
bool running, ready;
char filename[16];
FsFile file;

void menu() {
  Serial.println("Choose 1/2/3 for floor at 300/500/750 mm; 4/5/6 for matte at the same distances. Each trial lasts 30 s.");
}

void startTrial(unsigned selection) {
  for (unsigned i = 0; ; ++i) {
    if (i == 1000) { Serial.println("All RNG filenames used."); return; }
    snprintf(filename, sizeof(filename), "RNG%03u.CSV", i);
    if (!card.exists(filename)) break;
  }
  if (!file.open(filename, O_CREAT | O_EXCL | O_WRITE)) {
    Serial.println("Could not create CSV."); return;
  }
  trial = selection;
  used = accepted = signals = wraps = dropped = 0;
  lastResult = lastAccepted = 0;
  startPolls = ranger.state().polls;
  startErrors = ranger.state().pollErrors;
  startUs = micros();
  running = true;
  Serial.printf("Recording %s. Live columns: slant_m,accepted\n", filename);
}

void finishTrial() {
  running = false;
  const char* surface = trial < 3 ? "floor" : "matte";
  unsigned mm = distancesMm[trial % 3];
  file.println("event,surface,reference_mm,elapsed_us,result_gap_us,accepted_age_us,slant_m,raw_vertical_m,filtered_m,roll_deg,pitch_deg,attitude_valid,status,bus_status,timeout,accepted,polls,poll_errors,total_results,total_accepted,signal_fail,wrap_fail,dropped_rows,budget_readback_us,start_period_ms,peak_signal_count_rate_MCPS,ambient_count_rate_MCPS");
  for (unsigned i = 0; i < used; ++i) {
    const auto& r = readings[i];
    file.printf("result,%s,%u,%lu,", surface, mm, (unsigned long)r.elapsed);
    if (i) file.print(r.gap);
    file.print(',');
    if (r.acceptedAge != UINT32_MAX) file.print(r.acceptedAge);
    file.printf(",%.4f,%.4f,%.4f,%.3f,%.3f,%u,%u,%u,%u,%u,,,,,,,,,,%.5f,%.5f\n",
                r.slant, r.vertical, r.filtered, r.roll, r.pitch, unsigned(r.attitudeOk),
                unsigned(r.status), unsigned(r.bus), unsigned(r.timeout), unsigned(r.accepted), r.peakSignalMCPS, r.ambientMCPS);
  }
  
  file.printf("summary,%s,%u,%lu,,,,,,,,,,,,,%lu,%lu,%u,%u,%u,%u,%u,%lu,%lu,,\n", surface, mm,
              (unsigned long)durationUs, (unsigned long)(ranger.state().polls - startPolls),
              (unsigned long)(ranger.state().pollErrors - startErrors), used + dropped,
              accepted, signals, wraps, dropped, (unsigned long)readbackBudgetUs, (unsigned long)cfg::RANGE_PERIOD_MS);
  bool ok = !file.getWriteError() && file.sync();
  ok = file.close() && ok;
  Serial.printf("%s: %u/%u accepted, SignalFail=%u WrapTargetFail=%u dropped=%u SD=%s\n",
                filename, accepted, used + dropped, signals, wraps, dropped, ok ? "OK" : "ERROR");
  menu();
}

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);
  if (!imu.begin(true, cfg::IMU_SPI_HZ, true)) { Serial.println("IMU initialization failed."); return; }
  if (!ranger.begin(cfg::MAX_SLANT_M, testBudgetUs)) { Serial.println("Range initialization failed."); return; }
  if (!card.begin(SdioConfig(FIFO_SDIO))) { Serial.println("SD initialization failed."); return; }
  readbackBudgetUs = ranger.timingBudgetUs();
  Serial.printf("Long mode: budget requested %lu us, read back %lu us, start interval %lu ms, poll interval %lu us\n",
                (unsigned long)testBudgetUs, (unsigned long)readbackBudgetUs,
                (unsigned long)cfg::RANGE_PERIOD_MS, (unsigned long)cfg::RANGE_POLL_US);
  ready = true;
  menu();
}

void loop() {
  if (!ready) return;
  while (Serial.available()) {
    int key = Serial.read();
    if (!running && key >= '1' && key <= '6') startTrial(key - '1');
  }
  uint32_t now = micros();
  if (running && now - startUs >= durationUs) { finishTrial(); return; }
  if (now - lastTick < cfg::CONTROL_PERIOD_US) return;
  lastTick = now;
  ImuSample sample;
  if (imu.readFresh(sample)) {
    uint32_t dt = lastImu ? now - lastImu : cfg::CONTROL_PERIOD_US;
    if (dt > cfg::CONTROL_TIMEOUT_US) dt = cfg::CONTROL_PERIOD_US;
    attitude = estimator.update(sample, dt * 1e-6f);
    lastImu = now;
  }
  if (!lastImu || now - lastImu >= cfg::CONTROL_TIMEOUT_US) attitude.valid = false;
  uint32_t before = ranger.state().results;
  const auto& v = ranger.update(attitude, now);
  if (!running || v.results == before) return;
  if (v.resultAccepted) { ++accepted; lastAccepted = now; }
  signals += v.status == 2;
  wraps += v.status == 7;
  if (used < sizeof(readings) / sizeof(readings[0])) {
    readings[used++] = {now - startUs, now - lastResult, lastAccepted ? now - lastAccepted : UINT32_MAX,
      v.slantM, v.rawHeightM, lastAccepted ? v.heightM : NAN, attitude.rollDeg, attitude.pitchDeg,
      v.status, v.resultBusStatus, v.resultTimedOut, v.resultAccepted, attitude.valid, ranger.peakSignalMCPS(), ranger.ambientMCPS()};
  } else ++dropped;
  lastResult = now;
  // Skip only the live line if USB is busy. The result is already logged above.
  if (Serial && Serial.availableForWrite() >= 32) {
    Serial.printf("%.4f,%u\n", v.slantM, unsigned(v.resultAccepted));
  }
}
