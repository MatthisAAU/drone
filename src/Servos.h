#pragma once

#include <Arduino.h>
#include <Servo.h>

namespace itc {

class FeedbackServo {
 public:
  FeedbackServo(uint8_t outputPin, uint8_t feedbackPin);
  void begin(int initialDegrees = 0);
  void calibrate();
  void seek(int degrees);
  float degreesFromAdc(float adc) const;
  bool readPosition(int& degrees) const;

 private:
  ::Servo servo_;
  uint8_t outputPin_;
  uint8_t feedbackPin_;
  int feedbackAtZero_ = 0;
  int feedbackAt180_ = 0;
};

} // namespace itc
