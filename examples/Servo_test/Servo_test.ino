#include <Receiver.h>
#include <Servos.h>

itc::Receiver radio;
itc::FeedbackServo servo1(36, A14);
itc::FeedbackServo servo2(37, A15);

constexpr int position1 = itc::config::SERVO_POSITION_1_DEG;
constexpr int position2 = itc::config::SERVO_POSITION_2_DEG;
unsigned long lastReportMs = 0;

void setup() {
  Serial.begin(9600);
  servo1.begin();
  servo2.begin();
  servo1.calibrate();
  servo2.calibrate();
  if (!radio.begin()) Serial.println("Receiver failed to start");
}

void loop() {
  const itc::RcState rc = radio.update();
  const int target = rc.valid && rc.auxUs >= 1500 ? position2 : position1;
  servo1.seek(target);
  servo2.seek(target);

  if (millis() - lastReportMs < 250) return;
  lastReportMs = millis();
  if (rc.valid) {
    Serial.print("AUX us: ");
    Serial.print(rc.auxUs);
  } else {
    Serial.print("No valid receiver signal");
  }
  Serial.print("  Target deg: ");
  Serial.print(target);
  int degrees;
  Serial.print("  Servo 1 deg: ");
  if (servo1.readPosition(degrees)) Serial.print(degrees);
  else Serial.print("unavailable");
  Serial.print("  Servo 2 deg: ");
  if (servo2.readPosition(degrees)) Serial.println(degrees);
  else Serial.println("unavailable");
}
