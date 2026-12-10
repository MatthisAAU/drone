// Secured motor-bench sweep. Throttle is an enable switch for the timed profile.
#include <Receiver.h>
#include <Motors.h>
#include <SdFat.h>

using namespace itc;
namespace cfg = itc::config;
extern "C" uint8_t external_psram_size; // Set by Teensy 4.1 core at boot.
enum class Profile { Staircase, Ramp };
constexpr Profile profile = Profile::Ramp;
constexpr Motor testMotor = Motor::RearLeft;
constexpr uint16_t minimumCommand = 48, maximumCommand = 2000;
constexpr uint32_t holdUs = 2000000;
// Staircase: 48, 100, 200, ... 2000. Ramp reaches 2000 at the same time.
constexpr uint32_t riseUs = 8 * holdUs, durationUs = riseUs + holdUs;
static_assert(ITC_OUTPUT_MODE == 1 || ITC_OUTPUT_MODE == 2, "Select a manual output mode.");
struct Sample {
  uint32_t elapsed, window, electrical[MOTOR_COUNT];
  uint16_t applied[MOTOR_COUNT], throttle, arm, request, adc;
  bool armed, link;
};
// Read after an ESC receive interrupt. Four-frame averaging fits the full sweep
// in internal RAM; external PSRAM, when available, stores every frame.
constexpr unsigned fallbackStride = 4;
constexpr size_t internalCapacity = durationUs / (TX_WAIT * fallbackStride) + 3;
DMAMEM Sample internalSamples[internalCapacity];
Sample* samples = internalSamples;
size_t capacity = internalCapacity;
unsigned frameStride = fallbackStride;
uint32_t lastRxFrame;
size_t count = 0;
Receiver radio;
Motors motors;
SdFs card;
FsFile file;
bool ready, running, pending;
uint32_t startUs, lastSampleUs;
const char* endReason;

uint16_t commandAt(uint32_t elapsed) {
  if (elapsed >= riseUs) return maximumCommand;
  if (profile == Profile::Ramp)
    return minimumCommand + uint64_t(maximumCommand - minimumCommand) * elapsed / riseUs;
  const uint32_t step = elapsed / holdUs;
  return step ? step * 100 : minimumCommand;
}

bool openLog() {
  char name[16];
  for (unsigned i = 0; i < 10000; ++i) {
    snprintf(name, sizeof(name), "SWP%04u.CSV", i);
    if (card.exists(name)) continue;
    if (!file.open(name, O_CREAT | O_EXCL | O_WRITE)) return false;
    Serial.println(name);
    file.println("profile,event,time_us,window_us,rc_valid,armed,arm_us,throttle_us,requested_dshot,FL_applied,FR_applied,RL_applied,RR_applied,FL_erpm,FR_erpm,RL_erpm,RR_erpm,FL_shaft_rpm,FR_shaft_rpm,RL_shaft_rpm,RR_shaft_rpm,esc_current_adc,esc_current_A");
    return !file.getWriteError() && file.sync();
  }
  return false;
}

bool saveLog() {
  for (size_t i = 0; i < count; ++i) {
    const Sample& s = samples[i];
    file.printf("%s,%s,%lu,%lu,%u,%u,%u,%u,%u",
                profile == Profile::Ramp ? "ramp" : "staircase",
                i + 1 == count ? endReason : "sample", s.elapsed, s.window,
                unsigned(s.link), unsigned(s.armed), unsigned(s.arm), unsigned(s.throttle), unsigned(s.request));
    for (auto v : s.applied) file.printf(",%u", unsigned(v));
    for (auto v : s.electrical) {
      file.print(',');
      if (v != UINT32_MAX) file.print(v);
    }
    for (auto v : s.electrical) {
      file.print(',');
      if (v != UINT32_MAX) file.print(double(v) / cfg::MOTOR_POLE_PAIRS, 1);
    }
    if (s.adc == UINT16_MAX) file.println(",,");
    else {
      const float mv = s.adc * (3300.0f / 4095.0f) * cfg::ESC_CURRENT_DIVIDER_RATIO;
      file.printf(",%u,%.3f\n", unsigned(s.adc), (mv - cfg::ESC_CURRENT_ZERO_MV) / cfg::ESC_CURRENT_MV_PER_AMP);
    }
  }
  const bool ok = !file.getWriteError() && file.sync();
  return file.close() && ok;
}

void setup() {
  Serial.begin(115200);
  if (external_psram_size > 0) {
    constexpr size_t fullCapacity = durationUs / TX_WAIT + 3;
    auto* storage = static_cast<Sample*>(extmem_malloc(fullCapacity * sizeof(Sample)));
    if (storage) {
      samples = storage;
      capacity = fullCapacity;
      frameStride = 1;
    }
  }
  Serial.printf("Target recording rate: %u Hz\n", unsigned(1000000 / TX_WAIT / frameStride));
  motors.begin();
  if (cfg::ESC_CURRENT_PIN >= 0) analogReadResolution(12);
  ready = radio.begin() && card.begin(SdioConfig(FIFO_SDIO)) && openLog();
  Serial.println(ready ? "Arm at low throttle; raising throttle starts timed sweep." : "Setup failed.");
}

void loop() {
  const RcState rc = radio.update();
  const MotorStatus status = motors.status();
  const uint32_t now = micros();
  const bool link = rc.valid && freshTimestamp(now, rc.receivedUs, cfg::RC_TIMEOUT_US);
  const bool enable = ready && !pending && link && status.armed && rc.armUs >= cfg::ARM_HIGH_US
                      && rc.throttleUs > cfg::THROTTLE_LOW_US;
  if (enable && !running) {
    uint32_t discarded[MOTOR_COUNT];
    motors.readElectricalRpm(discarded);
    startUs = lastSampleUs = now;
    lastRxFrame = dshotRxCount;
    running = true;
  }
  const uint32_t elapsed = now - startUs;
  const bool stop = running && (!enable || elapsed >= durationUs || count >= capacity - 1);
  ControlFrame frame{};
  frame.heartbeatUs = now;
  frame.ready = ready && link && !pending && !stop;
  uint16_t command = running && !stop ? commandAt(elapsed) : 0;
  frame.commands.value[static_cast<unsigned>(testMotor)] = command;
  motors.publishControl(frame);
  motors.publishReceiver(rc);
  const uint32_t rxFrame = dshotRxCount;
  if (running && (rxFrame - lastRxFrame >= frameStride || stop)) {
    lastRxFrame = rxFrame;
    Sample& s = samples[count++];
    s.elapsed = elapsed;
    s.window = now - lastSampleUs;
    lastSampleUs = now;
    motors.readElectricalRpm(s.electrical);
    for (unsigned i = 0; i < MOTOR_COUNT; ++i) s.applied[i] = status.applied[i];
    s.request = command;
    s.armed = status.armed;
    s.link = link;
    s.arm = rc.armUs;
    s.throttle = rc.throttleUs;
    s.adc = cfg::ESC_CURRENT_PIN < 0 ? UINT16_MAX : analogRead(cfg::ESC_CURRENT_PIN);
  }
  if (stop) {
    endReason = !link ? "rc_loss" : rc.armUs < cfg::ARM_HIGH_US ? "arm_switch" :
                rc.throttleUs <= cfg::THROTTLE_LOW_US ? "throttle_low" :
                !status.armed ? "guard_stop" : elapsed >= durationUs ? "complete" : "buffer_full";
    pending = true;
    running = false;
  }
  if (pending && !status.armed && link && rc.armUs <= cfg::ARM_LOW_US) {
    ready = saveLog() && openLog();
    Serial.println(ready ? "Sweep saved. Ready for next arm cycle." : "SD error. Reset required.");
    count = 0;
    pending = false;
  }
}
