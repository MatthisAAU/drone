#pragma once
#include <Arduino.h>
#include <Servo.h>
#include <ServoFeedbackCalibration.h>

namespace reach {
constexpr int minUs = 550, maxUs = 2400;
// Initial pulse estimates near the taught midpoint from the earlier step runs.
constexpr int initialUs[] = {1320, 1150};
constexpr uint8_t signalPin[] = {36, 37}, feedbackPin[] = {A14, A15};
constexpr int positions[] = {90, 0};
constexpr uint32_t stepMs = 50, settleMs = 600, progressMs = 1200, timeoutMs = 30000;
constexpr float toleranceDeg = 5.0f;

struct Axis {
  Servo drive;
  uint16_t raw = 0, previous = 0, older = 0;
  float filtered = 0, bestError = 0;
  int pulse = 0;
  bool seeded = false, inBand = false, reached = false;
  uint32_t bandSince = 0, progressSince = 0;
};
Axis axes[2];
ServoFeedbackCalibration calibration;
SdFs sd;
FsFile logFile;
char filename[16];
unsigned stage = 0;
bool session = false, moving = false;
uint32_t startedMs, stageMs, tickMs, lastSampleUs;

void sample(uint32_t now) {
  uint32_t dt = now - lastSampleUs;
  if (dt < 5000) return;
  lastSampleUs = now;
  for (unsigned i = 0; i < 2; ++i) {
    Axis& a = axes[i];
    a.raw = analogRead(feedbackPin[i]);
    if (!a.seeded) {
      a.filtered = a.previous = a.older = a.raw;
      a.seeded = true;
    }
    const int median = constrain(int(a.raw), min(a.previous,a.older), max(a.previous,a.older));
    a.filtered += dt / (150000.0f + dt) * (median - a.filtered);
    a.older = a.previous;
    a.previous = a.raw;
  }
}

float targetCounts(unsigned i) {
  if (stage == 0) return calibration.mid[i] * 0.5f;
  return (stage == 1 ? calibration.high[i] : calibration.low[i]) * 0.5f;
}

void row(unsigned i, const char* status) {
  Axis& a = axes[i];
  logFile.printf("%lu,%u,%d,%.1f,%u,%.2f,%.2f,%d,%s\n",
    (unsigned long)(millis()-startedMs), i+1, positions[stage], targetCounts(i),
    unsigned(a.raw), a.filtered, calibration.angleFromCounts(i,a.filtered), a.pulse, status);
}

void finish(const char* reason) {
  for (Axis& a : axes) a.drive.detach();
  for (unsigned i=0;i<2;++i) row(i,reason);
  const bool saved = !logFile.getWriteError() && logFile.sync();
  const bool closed = logFile.close();
  Serial.printf("%s. Signals detached. %s %s\n",reason,filename,saved && closed ? "saved" : "write failed");
  session = moving = false;
}

void beginStage() {
  stageMs = tickMs = millis();
  for (Axis& a : axes) {
    a.reached = a.inBand = false;
    a.bestError = INFINITY;
    a.progressSince = stageMs;
  }
  moving = true;
  Serial.printf("Approaching %d output degrees. x stops.\n",positions[stage]);
}

void start() {
  if (!sd.begin(SdioConfig(FIFO_SDIO)) || !calibration.load(sd)) {
    Serial.println("Valid geared SERVOCAL.CSV required."); return;
  }
  for (unsigned i=0;i<10000;++i) {
    snprintf(filename,sizeof(filename),"RCH%04u.CSV",i);
    if (!sd.exists(filename)) break;
  }
  if (!logFile.open(filename,O_CREAT|O_EXCL|O_WRONLY)) { Serial.println("Cannot create log."); return; }
  logFile.println("time_ms,servo,target_output_deg,target_adc,raw_adc,filtered_adc,output_deg,command_us,status");
  if (logFile.getWriteError() || !logFile.sync()) {logFile.close();Serial.println("SD write failed.");return;}
  startedMs = millis();
  stage = 0;
  session = true;
  for (unsigned i=0;i<2;++i) {
    Axis& a=axes[i];
    a.pulse=initialUs[i];
    a.drive.attach(signalPin[i],minUs,maxUs);
    a.drive.writeMicroseconds(a.pulse);
  }
  beginStage();
}

void update() {
  uint32_t now = millis();
  if (now-tickMs < stepMs) return;
  tickMs=now;
  for (unsigned i=0;i<2;++i) {
    Axis& a=axes[i];
    float error=positions[stage]-calibration.angleFromCounts(i,a.filtered);
    float magnitude=fabsf(error);
    if (magnitude <= toleranceDeg) {
      if (!a.inBand) a.bandSince=now;
      a.inBand=true;
      a.reached=now-a.bandSince >= settleMs;
      a.progressSince=now;
      a.bestError=magnitude;
    } else {
      if (a.inBand || magnitude < a.bestError-0.6f) {
        a.bestError=magnitude;
        a.progressSince=now;
      }
      a.reached=a.inBand=false;
      // SRV runs showed both ADC channels increase as the pulse increases.
      int direction=targetCounts(i)>a.filtered ? 1 : -1;
      int next=constrain(a.pulse+direction*4,minUs,maxUs);
      if (now-a.progressSince >= progressMs) {
        const char* reason= next==a.pulse ? "pulse_limit" : "no_progress";
        row(i,reason);Serial.printf("Servo %u: %s\n",i+1,reason);finish("unreached");return;
      }
      a.pulse=next;
      a.drive.writeMicroseconds(next);
    }
    row(i,a.reached ? "settled" : (a.inBand ? "settling" : "approach"));
  }
  if (logFile.getWriteError()) {finish("sd_error");return;}
  if (axes[0].reached && axes[1].reached) {
    Serial.printf("Reached %d deg: servo pulses %d / %d us.\n",positions[stage],axes[0].pulse,axes[1].pulse);
    if (stage==2) {finish("complete");return;}
    moving=false;
    if (!logFile.sync()) {finish("sd_error");return;}
    Serial.println("Holding. Send n for the next target or x to detach.");
  } else if (now-stageMs>=timeoutMs) finish("timeout");
}
} // namespace reach

void setup() {
  Serial.begin(9600);
  analogReadResolution(10);
  Serial.println("Position both outputs near 90 degrees. s=start, n=next, x=stop.");
}

void loop() {
  using namespace reach;
  sample(micros());
  if (Serial.available()) {
    int key=tolower(Serial.read());
    if (key=='x' && session) finish("operator_stop");
    else if (key=='s' && !session && axes[0].seeded) start();
    else if (key=='n' && session && !moving) {++stage;beginStage();}
  }
  if (session && moving) update();
}
