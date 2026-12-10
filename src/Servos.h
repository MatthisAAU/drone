#pragma once

#include <Arduino.h>
#include "Config.h"

namespace itc {

// ============================================================================
// TILT SERVOS: two servos that tilt the motor holding axes
// ============================================================================
// Hardware PWM (FlexPWM2 submodule 3 on pins 36/37) at 50 Hz, NOT the Teensy
// Servo library. The Servo library generates pulses in a timer interrupt, which
// would compete with the bidirectional DShot interrupts. Hardware PWM needs no
// interrupt at all. DShot uses FlexPWM2 submodules 0..2, so submodule 3 is free;
// writes to the shared MCTRL register are done with interrupts briefly off.
//
// The pulse moves towards the target at most TILT_RAMP_US_PER_S, so the tilt
// mechanism is never hit by a sudden jump. Targets are clamped to
// TILT_MIN_US..TILT_MAX_US (Config.h, section 12).
//
// Feedback: each servo's position potentiometer is read on an analog pin
// (0..4095 for 0..3.3 V). Teensy analog pins accept at most 3.3 V.
//
// Use:  begin() once, setTargetUs() whenever, update(micros()) in every loop.

class TiltServos {
 public:
  static constexpr unsigned COUNT = 2;

  // Configures 50 Hz PWM and moves both servos to the centre pulse.
  bool begin();

  // Target pulse width in microseconds; clamped to the configured limits.
  void setTargetUs(unsigned servo, float pulseUs);
  void setAllUs(float pulseUs);
  void centre() { setAllUs(config::TILT_CENTRE_US); }

  // Moves the output pulse towards the target. Call in every loop.
  void update(uint32_t nowUs);

  // Outputs a constant low signal: most servos then stop holding position.
  void disable();

  float targetUs(unsigned servo) const { return servo < COUNT ? targetUs_[servo] : NAN; }
  float pulseUs(unsigned servo) const { return servo < COUNT ? pulseUs_[servo] : NAN; }
  bool atTarget(unsigned servo) const;
  bool enabled() const { return enabled_; }

  // Raw position feedback, 0..4095. Takes about 0.1 ms per call (averaging),
  // so read it for logging, not inside a fast control loop.
  int feedbackRaw(unsigned servo) const;

 private:
  float targetUs_[COUNT] = {config::TILT_CENTRE_US, config::TILT_CENTRE_US};
  float pulseUs_[COUNT] = {config::TILT_CENTRE_US, config::TILT_CENTRE_US};
  int writtenDuty_[COUNT] = {-1, -1};
  uint32_t previousUs_ = 0;
  bool enabled_ = false;

  void write(unsigned servo);
};

} // namespace itc
