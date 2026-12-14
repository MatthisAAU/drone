#include <Receiver.h>
#include <Servos.h>
#include <ServoFeedbackCalibration.h>
ServoFeedbackCalibration feedbackCal;

itc::Receiver radio;
itc::FeedbackServo servo1(36, A14);
itc::FeedbackServo servo2(37, A15);

constexpr int position1_1 = itc::config::SERVO1_POSITION_1_DEG;
constexpr int position1_2 = itc::config::SERVO1_POSITION_2_DEG;
constexpr int position2_1 = itc::config::SERVO2_POSITION_1_DEG;
constexpr int position2_2 = itc::config::SERVO2_POSITION_2_DEG;

unsigned long lastReportMs = 0;

constexpr uint8_t steps[] = {10, 90, 170, 90, 10};
constexpr unsigned stepCount = sizeof(steps) / sizeof(steps[0]);
constexpr uint32_t holdUs = 2000000;
constexpr uint32_t sampleUs = 5000;
constexpr float filterTauUs = 150000.0f;

struct ServoFeedback {
  uint16_t raw = 0, older = 0, previous = 0;
  float filtered = 0;
  bool initialized = false;

  void update(uint8_t pin, uint32_t elapsedUs) {
    raw = analogRead(pin);
    if (!initialized) {
      older = previous = raw;
      filtered = raw;
      initialized = true;
      return;
    }
    const int median = constrain(int(raw), min(older, previous), max(older, previous));
    older = previous;
    previous = raw;
    filtered += elapsedUs / (filterTauUs + elapsedUs) * (median - filtered);
  }
};
ServoFeedback feedback1, feedback2;
uint32_t lastReadUs, lastSampleUs;

bool sampleFeedback(uint32_t now) {
  if (now - lastSampleUs < sampleUs) return false;
  lastSampleUs += ((now - lastSampleUs) / sampleUs) * sampleUs;
  feedback1.update(A14, now - lastReadUs);
  feedback2.update(A15, now - lastReadUs);
  lastReadUs = now;
  return true;
}

struct Sample {
  uint32_t timeUs, commandUs;
  uint16_t adc1, adc2;
  int16_t angle1, angle2;
  float filtered1, filtered2;
  uint8_t step;
};
Sample samples[stepCount * (holdUs / sampleUs + 2)];
unsigned sampleCount = 0, stepIndex = 0;
uint32_t startUs, stepUs;
SdFs card;
FsFile file;
char fileName[16];
bool recording = false, pendingSave = false;

bool openNewLog() {
  if (!card.begin(SdioConfig(FIFO_SDIO))) return false;
  for (unsigned i = 0; i < 10000; ++i) {
    snprintf(fileName, sizeof(fileName), "SRV%04u.CSV", i);
    if (card.exists(fileName)) continue;
    return file.open(fileName, O_WRONLY | O_CREAT | O_EXCL);
  }
  return false;
}

void commandStep() {
  stepUs = micros();
  servo1.seek(steps[stepIndex]);
  servo2.seek(steps[stepIndex]);
}

void saveRun() {
  file.println("time_us,command_us,step,servo_command_deg,servo1_adc,servo2_adc,output1_deg,output2_deg,servo1_filtered_adc,servo2_filtered_adc,output1_filtered_deg,output2_filtered_deg");
  for (unsigned i = 0; i < sampleCount; ++i) {
    const Sample& row = samples[i];
    file.printf("%lu,%lu,%u,%u,%u,%u,%d,%d,%.3f,%.3f,%.2f,%.2f\n", (unsigned long)row.timeUs,
                (unsigned long)row.commandUs, unsigned(row.step + 1), unsigned(steps[row.step]),
                unsigned(row.adc1), unsigned(row.adc2), int(row.angle1), int(row.angle2),
                row.filtered1, row.filtered2, feedbackCal.angleFromCounts(0, row.filtered1),
                feedbackCal.angleFromCounts(1, row.filtered2));
  }
  const bool ok = !file.getWriteError() && file.sync();
  const bool closed = file.close();
  pendingSave = !(ok && closed);
  Serial.printf("%s %s (%u samples)\n", pendingSave ? "Save failed:" : "Saved", fileName, sampleCount);
  if (pendingSave) Serial.println("Fix the SD card and send s to retry saving the retained run.");
}

void startOrRetry() {
  if (!openNewLog()) {
    Serial.println("Cannot create SD log. Check card and send s again.");
    return;
  }
  if (pendingSave) { saveRun(); return; }
  sampleCount = 0;
  stepIndex = 0;
  startUs = micros();
  commandStep();
  feedback1.initialized = feedback2.initialized = false;
  lastSampleUs = stepUs - sampleUs;
  recording = true;
  Serial.printf("Recording %s\n", fileName);
}

void recordStep() {
  uint32_t now = micros();
  if (now - stepUs >= holdUs) {
    if (++stepIndex == stepCount) {
      recording = false;
      saveRun();
      return;
    }
    commandStep();
    now = micros();
  }
  if (!sampleFeedback(now)) return;
  Sample& row = samples[sampleCount++];
  row.timeUs = now - startUs;
  row.commandUs = stepUs - startUs;
  row.step = stepIndex;
  row.adc1 = feedback1.raw;
  row.adc2 = feedback2.raw;
  row.filtered1 = feedback1.filtered;
  row.filtered2 = feedback2.filtered;
  const float angle1 = feedbackCal.angleFromCounts(0, row.adc1);
  const float angle2 = feedbackCal.angleFromCounts(1, row.adc2);
  row.angle1 = isfinite(angle1) ? int(angle1) : -1;
  row.angle2 = isfinite(angle2) ? int(angle2) : -1;
}

void reportFeedback(int target1, int target2) {
  if (millis() - lastReportMs < 250) return;
  lastReportMs = millis();
  Serial.printf("Servo commands: %d / %d deg   Filtered output shafts: %.1f / %.1f deg\n", target1, target2,
                feedbackCal.angleFromCounts(0, feedback1.filtered), feedbackCal.angleFromCounts(1, feedback2.filtered));
}
void setup() {
  Serial.begin(9600);
  analogReadResolution(10);
  servo1.begin();
  servo2.begin();
  if (!card.begin(SdioConfig(FIFO_SDIO)) || !feedbackCal.load(card))
    Serial.println("No valid geared-output calibration in SERVOCAL.CSV. Raw counts available; angles unavailable.");
  Serial.println("Send s to record the two-servo step test. AUX selects positions between tests.");
  if (!radio.begin()) Serial.println("Receiver failed to start");
}

void loop() {
  const itc::RcState rc = radio.update();
  while (Serial.available()) {
    const int key = Serial.read();
    if (!recording && (key == 's' || key == 'S')) startOrRetry();
  }
  if (recording) {
    recordStep();
    if (recording) reportFeedback(steps[stepIndex], steps[stepIndex]);
    return;
  }
  const int target1 = rc.valid && rc.auxUs >= 1500 ? position1_2 : position1_1;
  const int target2 = rc.valid && rc.auxUs >= 1500 ? position2_2 : position2_1;

  servo1.seek(target1);
  servo2.seek(target2);

  sampleFeedback(micros());
  reportFeedback(target1, target2);
}
