#include "Servos.h"

namespace itc {

namespace {
// 15-bit PWM: one step = 20000 us / 32768 = 0.61 us at 50 Hz.
constexpr uint8_t PWM_BITS = 15;
constexpr float PWM_FULL_SCALE = float(1u << PWM_BITS);
constexpr float PWM_PERIOD_US = 1e6f / config::TILT_PWM_HZ;

// MCTRL of FlexPWM2 is shared with the DShot driver, which changes it in an
// interrupt. analogWrite() does a read-modify-write of MCTRL, so it must not be
// interrupted halfway.
void analogWriteAtomic(uint8_t pin, int value) {
  noInterrupts();
  analogWrite(pin, value);
  interrupts();
}
} // namespace

bool TiltServos::begin() {
  analogWriteResolution(PWM_BITS);   // global setting; nothing else uses analogWrite
  analogReadResolution(12);
  analogReadAveraging(16);
  for (unsigned i = 0; i < COUNT; ++i) {
    pinMode(config::TILT_FEEDBACK_PINS[i], INPUT);
    noInterrupts();
    analogWriteFrequency(config::TILT_SERVO_PINS[i], config::TILT_PWM_HZ);
    interrupts();
    targetUs_[i] = config::TILT_CENTRE_US;
    pulseUs_[i] = config::TILT_CENTRE_US;
    writtenDuty_[i] = -1;
  }
  enabled_ = true;
  for (unsigned i = 0; i < COUNT; ++i) write(i);
  previousUs_ = micros();
  return true;
}

void TiltServos::setTargetUs(unsigned servo, float pulseUs) {
  if (servo >= COUNT || !isfinite(pulseUs)) return;
  targetUs_[servo] = constrain(pulseUs, config::TILT_MIN_US, config::TILT_MAX_US);
}

void TiltServos::setAllUs(float pulseUs) {
  for (unsigned i = 0; i < COUNT; ++i) setTargetUs(i, pulseUs);
}

void TiltServos::update(uint32_t nowUs) {
  float dt = uint32_t(nowUs - previousUs_) * 1e-6f;
  previousUs_ = nowUs;
  if (!enabled_) return;
  if (dt > 0.1f) dt = 0.1f;  // after a stall, do not jump
  const float maxStep = config::TILT_RAMP_US_PER_S * dt;
  for (unsigned i = 0; i < COUNT; ++i) {
    pulseUs_[i] += constrain(targetUs_[i] - pulseUs_[i], -maxStep, maxStep);
    write(i);
  }
}

void TiltServos::disable() {
  enabled_ = false;
  for (unsigned i = 0; i < COUNT; ++i) {
    analogWriteAtomic(config::TILT_SERVO_PINS[i], 0);
    writtenDuty_[i] = 0;
  }
}

bool TiltServos::atTarget(unsigned servo) const {
  return servo < COUNT && fabsf(targetUs_[servo] - pulseUs_[servo]) < 1.0f;
}

int TiltServos::feedbackRaw(unsigned servo) const {
  return servo < COUNT ? analogRead(config::TILT_FEEDBACK_PINS[servo]) : -1;
}

void TiltServos::write(unsigned servo) {
  const int duty = int(pulseUs_[servo] / PWM_PERIOD_US * PWM_FULL_SCALE + 0.5f);
  if (duty == writtenDuty_[servo]) return;  // only touch the hardware on change
  analogWriteAtomic(config::TILT_SERVO_PINS[servo], duty);
  writtenDuty_[servo] = duty;
}

} // namespace itc
