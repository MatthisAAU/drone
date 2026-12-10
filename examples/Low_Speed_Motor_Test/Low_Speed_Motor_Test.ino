// Props-off motor direction test for Teensy 4.1.
#include <Motors.h>
#include <Receiver.h>

using namespace itc;
namespace cfg = itc::config;

static_assert(ITC_OUTPUT_MODE == 1 || ITC_OUTPUT_MODE == 2,
              "Select ITC output mode 1 or 2 for this motor test.");
constexpr bool enabledMotors[MOTOR_COUNT] = {true, false, true, false};  // FL, FR, RL, RR
constexpr uint16_t lowDshotCommand = 150;

Receiver radio;
Motors motors;
bool receiverStarted = false;

void setup() {
  Serial.begin(cfg::USB_BAUD);
  motors.begin();
  receiverStarted = radio.begin();
  Serial.println(receiverStarted ? "Props off: arm at low throttle, then raise throttle to spin."
                                 : "Receiver failed. Motors stopped.");
}

void loop() {
  if (!receiverStarted) return;

  const RcState rc = radio.update();
  ControlFrame frame{};
  frame.heartbeatUs = micros();
  frame.ready = rc.valid;

  const bool run = rc.valid && rc.armUs >= cfg::ARM_HIGH_US
      && rc.throttleUs > cfg::THROTTLE_LOW_US && motors.status().armed;
  if (run) {
    for (unsigned motor = 0; motor < MOTOR_COUNT; ++motor) {
      frame.commands.value[motor] = enabledMotors[motor] ? lowDshotCommand : 0;
    }
    motors.publishReceiver(rc);
    motors.publishControl(frame);
  } else {
    // Clear the commands before handing a stopped or invalid receiver state to the guard.
    motors.publishControl(frame);
    motors.publishReceiver(rc);
  }
}
