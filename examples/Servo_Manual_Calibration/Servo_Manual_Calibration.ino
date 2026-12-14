#include <ServoFeedbackCalibration.h>
#include <algorithm>

SdFs card;
ServoFeedbackCalibration cal;
bool captured[3] = {};

void instructions() {
  Serial.println("Set BOTH geared output shafts using a physical angle gauge. Hold still during capture.");
  Serial.println("a = 0 deg; b = 45 deg; c = 90 deg; s = save; ? = help.");
}

void capture(int key) {
  constexpr unsigned count = 100;
  uint16_t samples[2][count];
  Serial.println("Sampling both servos for 0.5 s...");
  uint32_t due = micros();
  for (unsigned j = 0; j < count; ++j) {
    while (int32_t(micros() - due) < 0) {}
    samples[0][j] = analogRead(A14);
    samples[1][j] = analogRead(A15);
    due += 5000;
  }
  for (unsigned i = 0; i < 2; ++i) {
    std::sort(samples[i], samples[i] + count);
    int twiceMedian = samples[i][49] + samples[i][50];
    Serial.printf("Servo %u: median %.1f counts", i + 1, twiceMedian * 0.5);
    if (key == 'a') cal.low[i] = twiceMedian;
    if (key == 'b') cal.mid[i] = twiceMedian;
    if (key == 'c') cal.high[i] = twiceMedian;
    Serial.println();
  }
  captured[key - 'a'] = true;
}
void setup() {
  pinMode(36, INPUT);
  pinMode(37, INPUT);
  analogReadResolution(10);
  Serial.begin(9600);
  while (!Serial) {}
  instructions();
}

void loop() {
  if (!Serial.available()) return;
  int key = tolower(Serial.read());
  if (key == '\r' || key == '\n') return;
  if (key >= 'a' && key <= 'c') capture(key);
  else if (key == 's') {
    if (!captured[0] || !captured[1] || !captured[2]) Serial.println("Capture all three output positions first.");
    else if (!cal.valid()) Serial.println("Feedback must change monotonically for each shaft. Check and recapture.");
    else if (card.begin(SdioConfig(FIFO_SDIO)) && cal.save(card)) Serial.println("Saved SERVOCAL.CSV.");
    else Serial.println("SD save failed. Check the card and retry s.");
  } else instructions();
}
