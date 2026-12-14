#pragma once
#include <stdint.h>

// Motors directions : 
// FL ccw
// FR cw
// RL cw 
// RR ccw

// ============================================================================
// 1. CHOOSE WHAT THE FIRMWARE IS ALLOWED TO DO
// ============================================================================
// 0 = read sensors and preview control, but send ZERO to every motor (default).
// 1 = send the same manual throttle to all four motors, limited to a 10% command span.
// 2 = manual common throttle, with automatic roll/pitch/yaw stabilization.
// 3 = throttle stick requests 0..1 metre; height control calculates common throttle.
//
// These choices take effect when the sketch is compiled, not while it is running.
#ifndef ITC_OUTPUT_MODE
#define ITC_OUTPUT_MODE 2
#endif

#if ITC_OUTPUT_MODE < 0 || ITC_OUTPUT_MODE > 3
#error Select output mode 0, 1, 2 or 3.
#endif

// Set to 1 to enable IMU logging in Drone. May also be supplied as a build flag.
#ifndef ITC_SD_IMU_LOG_ENABLED
#define ITC_SD_IMU_LOG_ENABLED 0
#endif

// "itc::config" groups the project's settings under one name.
// "constexpr" means a value is fixed when the program is compiled.
namespace itc {
namespace config {


    // fl 3
    // fr 4
    // rl 2
    // rr 1
// ============================================================================
// 2. WIRING -- use FL, FR, RL, RR in EVERY motor array
// ============================================================================
constexpr uint8_t MOTOR_PINS[4] = {6, 8, 4, 5};

// ICM-20948 on SPI1. Keep these consistent with your actual wiring.
constexpr uint8_t IMU_CS = 0;
constexpr uint8_t IMU_MISO = 1;
constexpr uint8_t IMU_MOSI = 26;
constexpr uint8_t IMU_SCK = 27;
constexpr uint32_t IMU_SPI_HZ = 1000000; // Main application's SPI bit clock, not sample rate.

// I2C bus of the VL53L1X (ToF) and the BMP280. Change ONLY this number:
//   0 = Wire  (SCL 19, SDA 18)
//   1 = Wire1 (SCL 16, SDA 17)   (this vehicle)
//   2 = Wire2 (SCL 24, SDA 25)
// The pins follow automatically. The CRSF receiver uses Serial5, RX21/TX20.
constexpr uint8_t SENSOR_I2C_BUS = 1;
constexpr uint8_t RANGE_SCL = SENSOR_I2C_BUS == 0 ? 19 : (SENSOR_I2C_BUS == 2 ? 24 : 16);
constexpr uint8_t RANGE_SDA = SENSOR_I2C_BUS == 0 ? 18 : (SENSOR_I2C_BUS == 2 ? 25 : 17);
static_assert(SENSOR_I2C_BUS <= 2, "SENSOR_I2C_BUS must be 0, 1 or 2.");
constexpr uint32_t RANGE_I2C_HZ = 400000;
constexpr uint32_t USB_BAUD = 500000;
constexpr uint32_t MAV_BAUD = 115200;

// MAVLink diagnostics go to the air ESP32 on Serial8, separate from USB logs.
constexpr bool MAV_ENABLED = true;
constexpr uint8_t MAV_SYSTEM_ID = 1;
constexpr uint8_t MAV_COMPONENT_ID = 1; // MAV_COMP_ID_AUTOPILOT1
constexpr uint32_t MAV_HEARTBEAT_PERIOD_MS = 1000;
// A snapshot contains 56 named values, spread over successive control cycles.
// 4 snapshots/s use at most about 6.8 kB/s, below 115200-baud UART capacity.
constexpr uint32_t MAV_DIAGNOSTIC_PERIOD_MS = 250;

// Optional IMU recording. Enable, compile, then insert a card before power-on.
// SD operations run ONLY disarmed with the radio arm switch OFF. Armed samples
// remain in RAM until disarming; a full buffer drops logs rather than waiting.
constexpr bool SD_IMU_LOG_ENABLED = ITC_SD_IMU_LOG_ENABLED != 0;
constexpr uint32_t SD_IMU_SAMPLE_PERIOD_US = 10000; // 100 Hz, not control-loop rate.
constexpr unsigned SD_IMU_BUFFER_SAMPLES = 4096;   // 256 KiB RAM2, ~40.96 s at 100 Hz.
constexpr uint32_t SD_IMU_PARTIAL_WRITE_MS = 250;
constexpr uint32_t SD_IMU_SYNC_MS = 1000;          // Metadata sync only while disarmed.

// ============================================================================
// 3. RADIO CHANNELS AND SAFETY TIMEOUTS
// ============================================================================
// Arrays start at zero: 0 means transmitter CH1, 1 means CH2, and so on.
constexpr uint8_t RC_ROLL = 0;
constexpr uint8_t RC_PITCH = 1;
constexpr uint8_t RC_THROTTLE = 2;
constexpr uint8_t RC_YAW = 3;
constexpr uint8_t RC_ARM = 4;
constexpr uint8_t RC_AUX = 5;
constexpr int SERVO1_POSITION_1_DEG = 10;
constexpr int SERVO1_POSITION_2_DEG = 170;
constexpr int SERVO2_POSITION_1_DEG = 10;
constexpr int SERVO2_POSITION_2_DEG = 170;

static_assert(SERVO1_POSITION_1_DEG >= 0 && SERVO1_POSITION_1_DEG <= 180 &&
              SERVO1_POSITION_2_DEG >= 0 && SERVO1_POSITION_2_DEG <= 180 &&
              SERVO2_POSITION_1_DEG >= 0 && SERVO2_POSITION_1_DEG <= 180 &&
              SERVO2_POSITION_2_DEG >= 0 && SERVO2_POSITION_2_DEG <= 180,
              "Servo positions must be between 0 and 180 degrees.");


// Radio values are converted into a familiar 1000..2000 convention.
constexpr uint16_t ARM_HIGH_US = 1650;
constexpr uint16_t ARM_LOW_US = 1350;
constexpr uint16_t THROTTLE_LOW_US = 1050;

constexpr uint32_t RC_TIMEOUT_US = 100000;      // Stop after 0.10 s without valid radio data.
constexpr uint32_t CONTROL_TIMEOUT_US = 20000; // Stop if control work is 0.02 s old.
constexpr uint32_t RANGE_STALE_US = 200000;    // Height mode stops after 0.20 s without accepted height.

// ============================================================================
// 4. SCHEDULE -- Us means microseconds; Ms means milliseconds
// ============================================================================
constexpr uint32_t CONTROL_PERIOD_US = 1000; // Target: 1000 control updates per second.
constexpr uint32_t RANGE_POLL_US = 5000;      // Check for a new range reading 200 times/s.
constexpr uint32_t RANGE_PERIOD_MS = 50;     // Sensor produces 20 range readings/s.
constexpr uint32_t RPM_PERIOD_US = 10000;    // Collect RPM 100 times/s.
constexpr uint32_t PRINT_PERIOD_MS = 100;    // Print diagnostics 10 times/s.

// ============================================================================
// 5. IMU CONVERSION, CALIBRATION AND FILTERING
// ============================================================================
// The IMU driver is configured for +/-2 g and +/-250 degrees/s in Sensors.cpp.
// These conversion factors MUST agree with those hardware settings.
constexpr float ACCEL_LSB_PER_G = 16384.0f;
constexpr float GYRO_LSB_PER_DPS = 131.0f;

// Measured stationary offsets, in X/Y/Z order. Replace after calibration.
constexpr float GYRO_BIAS_DPS[3] = {0.86f, -0.81f, 0.89f};
constexpr float ACCEL_BIAS_G[3] = {0.03f, -0.02f, -0.05f};
constexpr bool CALIBRATE_IMU_ON_BOOT = false;

constexpr float ACCEL_FILTER = 0.2f;
constexpr float GYRO_FILTER = 0.19f;
constexpr float AHRS_BETA = 0.04f; // Strength of accelerometer correction in attitude estimation.

// ============================================================================
// 6. ATTITUDE CONTROL -- retained values; they still require physical tuning
// ============================================================================
constexpr float MAX_ROLL_DEG = 30;
constexpr float MAX_PITCH_DEG = 30;
constexpr float MAX_YAW_DPS = 160;
constexpr float ATTITUDE_I_LIMIT = 25;

constexpr float ROLL_KP = 0.2f;
constexpr float ROLL_KI = 0.3f;
constexpr float ROLL_KD = 0.05f;
constexpr float PITCH_KP = 0.2f;
constexpr float PITCH_KI = 0.3f;
constexpr float PITCH_KD = 0.05f;
constexpr float YAW_KP = 0.3f;
constexpr float YAW_KI = 0.05f;
constexpr float YAW_KD = 0.00015f;

// ============================================================================
// 7. MOTOR COMMANDS -- a command fraction is NOT a power or RPM fraction
// ============================================================================
constexpr float BENCH_MAX_COMMAND = 1.0f;
constexpr uint16_t MOTOR_IDLE_COMMAND = 100;
// Flight allocation: enter measured values before using the physical mixer.

// removed hulls
// constexpr double MASS_KG = 1.4;
// constexpr double IXX_KG_M2 = 0.006409;
// constexpr double IYY_KG_M2 = 0.009084;
// constexpr double IZZ_KG_M2 = 0.01438;

// with hulls
constexpr double MASS_KG = 2.2;
constexpr double IXX_KG_M2 = 0.0537;  // Roll
constexpr double IYY_KG_M2 = 0.0243;  // Pitch
constexpr double IZZ_KG_M2 = 0.0701;  // Yaw

constexpr double HEIGHT_ADRC_WC = 3.0;
constexpr double HEIGHT_ADRC_KESO = 2.0;
constexpr double HEIGHT_ADRC_B0 = 1.0;

constexpr double TILT_ADRC_WC = 8.5;
constexpr double TILT_ADRC_KESO = 3;

constexpr double YAW_ADRC_WC = 1.0;
constexpr double YAW_ADRC_KESO = 4;

constexpr double YAW_ADRC_RATE_WC = 5.0;
constexpr double YAW_ADRC_RATE_KESO = 2.5;

constexpr double HEIGHT_TD_R0 = 0.5;
constexpr double HEIGHT_TD_H0_S = RANGE_PERIOD_MS * 0.001;
constexpr bool USE_ANGLE_TD = true; // Roll and pitch only.
constexpr double ANGLE_TD_DREF_WEIGHT = 0.5; // Roll/pitch rate feedforward: 0 disables it, 1 uses the full TD rate.
constexpr double ANGLE_TD_R0 = 1000.0; // deg/s^2
constexpr double ANGLE_TD_H0_S = 0.01; // seconds

constexpr double MOTOR_X_M = 0.1175; // Centre of mass to shaft, fore-aft.
constexpr double MOTOR_Y_M = 0.1175; // Centre of mass to shaft, lateral.

constexpr double YAW_TORQUE_PER_THRUST_M = 2.3077e-8 / 1.5715e-6;
constexpr double THRUST_N_PER_RAW_DSHOT_SQ = 3.678e-6; // Assumes T = a * rawCommand^2.

constexpr uint16_t FLIGHT_MAX_COMMAND = 2000; // Upper end of calibrated range.

// Select the ADRC applied-effort estimate. Commands still use the calibrated DShot model.
constexpr bool USE_ERPM_EFFORT_FEEDBACK = true;
constexpr double ROTOR_THRUST_PER_RAD_S_SQ = 1.58e-6;
constexpr double ROTOR_TORQUE_PER_RAD_S_SQ = 2.27e-8;

// SpeedyBee BLS 60A CURR output. Set to the wired Teensy analog pin after verifying it.
constexpr int ESC_CURRENT_PIN = 24; // Disabled placeholder.
constexpr float ESC_CURRENT_MV_PER_AMP = 40.0f; // Betaflight scale 400.
constexpr float ESC_CURRENT_ZERO_MV = 0.0f;
constexpr float ESC_CURRENT_DIVIDER_RATIO = 1.0f; // CURR voltage / ADC pin voltage.

constexpr uint8_t MOTOR_POLE_PAIRS = 7; // Shaft RPM = electrical RPM / pole pairs.

constexpr double WEIGHT_N = MASS_KG * 9.81;

constexpr double ROLL_ADRC_B0 = (180.0 / 3.141592653589793) / IXX_KG_M2;
constexpr double PITCH_ADRC_B0 = (180.0 / 3.141592653589793) / IYY_KG_M2;
constexpr double YAW_ADRC_B0 = (180.0 / 3.141592653589793) / IZZ_KG_M2;
// ============================================================================
// 8. HEIGHT MEASUREMENT -- all distances are in metres
// ============================================================================
// Height refers to the SENSOR optical centre, not the lowest point of the hull.
constexpr float MIN_SLANT_M = 0.04f;
constexpr float MAX_SLANT_M = 3.0f;
constexpr float MAX_HEIGHT_M = 1.0f;
constexpr float MAX_TILT_DEG = 25.0f;
constexpr float HEIGHT_FILTER_TAU_S = 0.10f;

// ============================================================================
// 9. HEIGHT CONTROLLER -- provisional settings, NOT a measured flight tune
// ============================================================================
constexpr float HEIGHT_SETPOINT_MAX_M = 1.0f;
constexpr float HEIGHT_HOVER_THROTTLE = 0.35f; // Initial guess, not a measured hover value.

constexpr float HEIGHT_KP = 0.15f;  // Common-throttle correction per metre of error.
constexpr float HEIGHT_KI = 0.025f; // Common-throttle correction per metre-second of accumulated error.
constexpr float HEIGHT_KD = 0.15f;  // Damping per metre/second of vertical speed.
constexpr float HEIGHT_I_LIMIT = 0.12f;

constexpr float HEIGHT_THROTTLE_MAX = 0.65f;
constexpr float HEIGHT_THROTTLE_SLEW_PER_S = 0.8f; // Limit how fast throttle may change.
constexpr float HEIGHT_TARGET_SLEW_MPS = 0.20f;    // Limit how fast the target height may change.
constexpr float HEIGHT_VELOCITY_TAU_S = 0.15f;

// Arm while resting on the ground. The initial reading becomes the landing reference.
constexpr float HEIGHT_MAX_ARM_READING_M = 0.50f;
constexpr float HEIGHT_TAKEOFF_MARGIN_M = 0.05f;
constexpr float HEIGHT_LANDING_MARGIN_M = 0.03f;
constexpr float HEIGHT_LANDING_SPEED_MPS = 0.08f;
constexpr float HEIGHT_ZERO_REQUEST_M = 0.01f;
constexpr uint32_t HEIGHT_SETTLE_US = 500000; // Remain near resting height for 0.5 s before stop.

constexpr uint8_t BARO_I2C_ADDRESS = 0x76;    
constexpr uint32_t BARO_POLL_US = 40000;       // Read every 40 ms 
constexpr float BARO_SEA_LEVEL_HPA = 1013.25f; // sealevel pressure for the altitude formula.

constexpr bool ALT_FUSION_ENABLED = false;

// Single-outlier filter (stage 1). Fast real motion is NOT limited any more:
// the complementary filter (stage 2) checks it against the IMU.
// A reading more than ALT_JUMP_M away from the previous accepted reading is
// held back once. If the NEXT reading confirms it (within ALT_CONFIRM_TOL_M),
// it is a new surface/level and is accepted; otherwise it was a single wrong echo.
constexpr float ALT_JUMP_M = 0.25f;
constexpr float ALT_CONFIRM_TOL_M = 0.10f;

// "Steady": spread of the last 25 accepted readings (1 s) at most 5 cm.
// Only then is the barometer offset tracked.
constexpr unsigned ALT_STABLE_SAMPLES = 25;
constexpr float ALT_STABLE_RANGE_M = 0.05f;

// Range weight q: 1 while the range sensor delivers, 0 after a dropout.
// q changes at most from 0 to 1 within ALT_Q_RAMP_S (smooth hand-over to the barometer).
constexpr float ALT_Q_RAMP_S = 0.5f;

// The range sensor counts as active this long after its last accepted reading.
     // 25 readings/s (max in Long mode)
constexpr uint32_t RANGE_BUDGET_US = 33000;   // must be >= 4 ms shorter than the period
   
constexpr uint32_t ALT_RANGE_HOLD_US = 200000;

// Barometer low-pass and offset tracking.
constexpr float ALT_BARO_TAU_S = 0.5f;
constexpr float ALT_OFFSET_TAU_S = 3.0f;
constexpr float ALT_OFFSET_TRACK_MAX_M = 1.8f;

// Sigmoid hand-over by height: 50/50 at 2.4 m (VL53L1X Long mode is clean up to
// at least 2.1 m indoors, see log CF0001). Above it the barometer takes over.
constexpr float ALT_H0_M = 2.4f;
constexpr float ALT_K_PER_M = 8.0f;

// Maximum time the barometer may bridge a range dropout on its own.
constexpr uint32_t ALT_BRIDGE_MAX_US = 2000000;

// A mistake here should fail compilation rather than start motors during calibration.
static_assert(!CALIBRATE_IMU_ON_BOOT || ITC_OUTPUT_MODE == 0,
              "Calibrate only in sensor bench mode.");

} // namespace config
} // namespace itc
