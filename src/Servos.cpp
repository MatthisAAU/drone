#include "Servos.h"

namespace itc {

FeedbackServo::FeedbackServo(uint8_t outputPin, uint8_t feedbackPin)
    : outputPin_(outputPin), feedbackPin_(feedbackPin) {}

void FeedbackServo::begin(int initialDegrees) {
  servo_.attach(outputPin_, 500, 2500);
  seek(initialDegrees);
}

void FeedbackServo::calibrate() {
  seek(0);
  delay(2000);
  feedbackAtZero_ = analogRead(feedbackPin_);
  seek(180);
  delay(2000);
  feedbackAt180_ = analogRead(feedbackPin_);
  seek(0);
}

void FeedbackServo::seek(int degrees) {
  servo_.write(constrain(degrees, 0, 180));
}

bool FeedbackServo::readPosition(int& degrees) const {
  if (feedbackAtZero_ == feedbackAt180_) return false;
  const long position = map(analogRead(feedbackPin_), feedbackAtZero_,
                            feedbackAt180_, 0, 180);
  degrees = constrain(position, 0L, 180L);
  return true;
}

} // namespace itc
