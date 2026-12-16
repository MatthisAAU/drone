#pragma once
#include <stdint.h>
#include <ICM_20948.h>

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
//   0 = Wire  (SCL 19, SDA 18)   (this vehicle)
//   1 = Wire1 (SCL 16, SDA 17)
//   2 = Wire2 (SCL 24, SDA 25)
// The pins follow automatically. The CRSF receiver uses Serial5, RX21/TX20.
constexpr uint8_t SENSOR_I2C_BUS = 0;   // the drone: ToF + BMP280 on Wire (SCL 19, SDA 18)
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
// VL53L1X distance mode. Short: max ~1.3 m, but nearly independent of ambient
// light (datasheet: 1.36 m dark / 1.35 m strong light) and allows a 20 ms
// timing budget. Long: up to 3.6 m in the dark, only ~0.73 m in strong light.
constexpr bool RANGE_SHORT_MODE = true;
// Short: 20 ms budget + 33 ms period (~30 readings/s). 24 ms was too tight: close to the
// ground (strong signal) the sensor skipped periods and then stopped completely
// (tof_mode_test, 14.12.). 33 ms and 40 ms ran stable. Long: 40 ms (25/s).
constexpr uint32_t RANGE_PERIOD_MS = RANGE_SHORT_MODE ? 33 : 40;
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

// Magnetometer (AK09916 in the ICM-20948) hard/soft-iron calibration:
// magUt = (raw - MAG_BIAS_UT) * MAG_SCALE. Fit with test/calibmag.py on MAG0007.CSV
// (|m| spread 4.2 %, largest cross term 3.6 % -> diagonal form is enough).
// Only valid while the IMU and the electronics around it stay where they are.
constexpr bool MAG_CALIBRATION_ENABLED = true;
constexpr float MAG_BIAS_UT[3] = {0.058f, -18.799f, 4.74f};
constexpr float MAG_SCALE[3] = {1.39345f, 1.37093f, 1.56042f};

// Accelerometer range. +-2 g clipped 30-50 % of the samples in flight (logs NEW027/031):
// the vibration peaks were cut off and the average vertical acceleration read 0.6-0.7 g.
constexpr ICM_20948_ACCEL_CONFIG_FS_SEL_e IMU_ACCEL_FULL_SCALE = gpm8;
constexpr ICM_20948_ACCEL_CONFIG_DLPCFG_e IMU_ACCEL_DLPF = acc_d50bw4_n68bw8;  // ~50 Hz
constexpr ICM_20948_GYRO_CONFIG_1_DLPCFG_e IMU_GYRO_DLPF = gyr_d51bw2_n73bw3;  // ~51 Hz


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
// Height ADRC take-off and gravity feedforward. On the ground the observer learns the
// ground reaction and cancels any thrust increase, so the thrust only crept up
// (NEW074/075: ~2.3 N/s, no take-off after 5 s). Now the collective is first raised open
// loop (HEIGHT_THROTTLE_SLEW_PER_S) to this share of the weight, then the ADRC starts and
// its output is added on top. Hover in NEW069 (manual, with hulls): 0.87-0.97, median 0.91.
// Keep it below the hover value, so the drone does not jump at the end of the spool-up.
constexpr double HEIGHT_HOVER_WEIGHT = 0.85;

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
constexpr float MAX_SLANT_M = RANGE_SHORT_MODE ? 1.4f : 3.0f;   // Short ~1.36 m, Long ~3 m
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

// "Steady": spread of the last 40 accepted readings (~1 s at 42 Hz) at most 5 cm.
// Only then is the barometer offset tracked.
constexpr unsigned ALT_STABLE_SAMPLES = RANGE_SHORT_MODE ? 30 : 25;   // ~1 s of readings
constexpr float ALT_STABLE_RANGE_M = 0.05f;

// Range weight q: 1 while the range sensor delivers, 0 after a dropout.
// q changes at most from 0 to 1 within ALT_Q_RAMP_S (smooth hand-over to the barometer).
constexpr float ALT_Q_RAMP_S = 0.5f;

// The range sensor counts as active this long after its last accepted reading.
// Timing budget = measuring time of one reading. Minimum: 20 ms in Short mode,
// 33 ms in Long mode. Must be at least 4 ms shorter than RANGE_PERIOD_MS.
constexpr uint32_t RANGE_BUDGET_US = RANGE_SHORT_MODE ? 20000 : 33000;
// No new range result for this long -> the sensor is restarted (only where the program
// allows it, e.g. not while armed: a restart blocks the loop for a few ms).
constexpr uint32_t RANGE_RESTART_US = 500000;
// Height control above the range sensor's reach (barometer only, "degraded"):
// the target may rise at most this far above the last height the range sensor carried.
constexpr float HEIGHT_DEGRADED_CLIMB_M = 0.3f;
   
constexpr uint32_t ALT_RANGE_HOLD_US = 200000;

// Barometer low-pass and offset tracking.
constexpr float ALT_BARO_TAU_S = 0.5f;
constexpr float ALT_OFFSET_TAU_S = 3.0f;
constexpr float ALT_OFFSET_TRACK_MAX_M = 1.8f;

// Sigmoid hand-over by height: 50/50 at ALT_H0_M. Above it the barometer takes over.
// Short mode (range ends at ~1.3 m): h0 = 1.2 m, k = 25/m -> w = 0.99 at 1.0 m,
// 0.5 at 1.2 m, 0.08 at 1.3 m.  Long mode: h0 = 2.4 m, k = 8/m (log CF0001).
constexpr float ALT_H0_M = RANGE_SHORT_MODE ? 1.2f : 2.4f;
constexpr float ALT_K_PER_M = RANGE_SHORT_MODE ? 25.0f : 8.0f;

// Maximum time the barometer may bridge a range dropout on its own.
// 0 = unlimited: the barometer carries the height until the range sensor is
// back (above the range sensor's reach it is the only absolute height).
// It drifts (logs CF009/CF012: 10-30 cm within ~2 s), so see ALT_DEGRADED_AFTER_US.
constexpr uint32_t ALT_BRIDGE_MAX_US = 0;
// After this long without an accepted range reading the height is still valid,
// but flagged "degraded" (barometer only, less accurate). A controller should
// then not climb further, but hold or descend slowly until the range sensor is back.
constexpr uint32_t ALT_DEGRADED_AFTER_US = 500000;


// 10. CATAMARAN (water mode) -- values from matlab simulation file

// Convention as in the simulation (FRD): heading and yaw moment positive = turn RIGHT.
// Only the rear motors push: X = T_RL + T_RR, N = b*(T_RL - T_RR).
constexpr uint8_t RC_MODE = 6;               // CH7: low = manual, high = auto
constexpr uint8_t RC_MANEUVER = 7;           // CH8: heading maneuver test (auto only)
constexpr uint8_t RC_IDENT = 8;              // CH9: open-loop yaw thrust test (auto only)
constexpr uint16_t MODE_AUTO_US = 1650;
constexpr uint16_t TEST_SWITCH_ON_US = 1650; // CH8 / CH9 count as "on" above this


constexpr double CAT_M11_KG = 2.31;         // m - X_udot (m = 2.10 kg)
constexpr double CAT_J_KG_M2 = 0.11;      // I_z - N_rdot  //before 15/12 = 0.1463
constexpr double CAT_LEVER_ARM_M = 0.116;   // P.b, rear shaft to centre line
constexpr double CAT_XU_N_PER_MPS = -6.31;  // P.Xu, surge damping (MEASURE)
constexpr double CAT_THRUST_MAX_N = 4.0;    // per rear motor, about DShot 850; curve reaches 12 N
constexpr bool CAT_HEADING_PRIORITY = true; // auto: heading gets its yaw moment first, surge uses what is left
constexpr double CAT_AUTO_MIN_THROTTLE = 0.05; // auto: throttle below this = both rear motors off

constexpr double CAT_HEADING_WC = 1.5;
constexpr double CAT_HEADING_KESO = 5;     // as in the script; 6 has more margin (frequency analysis)
constexpr double CAT_HEADING_B0 = (180.0 / 3.141592653589793) / CAT_J_KG_M2; // heading in degrees, like YAW_ADRC_B0

constexpr double CAT_SPEED_WC = 1.0;        // script 0.5 is too slow
constexpr double CAT_SPEED_KESO = 6;
constexpr double CAT_SPEED_B0 = 1.0 / CAT_M11_KG;

constexpr double CAT_YAW_RATE_DPS = 40;     // full yaw stick: heading target rate (heading mode) or target turn rate (rate mode) [deg/s]; 20 before 16 Dec
// Heading ADRC: the target rate (from the yaw stick) is fed forward into the controller,
// u = (k1*(r - z1) + k2*(w*r_dot - z2) - z3)/b0. Without it (w = 0) a ramp of the target
// lags by 2/wc * r_dot (~27 deg at 20 deg/s, CAT059/060/062). 1 = full rate, 0 = off.
constexpr double CAT_HEADING_RATE_FF = 1.0;
// Yaw-rate mode (examples/CatamaranRate, env catamaran_rate): a 1st-order ADRC controls only
// the turn rate, there is no heading hold. Same b0 as the heading controller.
// Simulation (J 0.08-0.15, delay up to 100 ms): wc 2.5 / kESO 3 settles in ~1.2 s without
// overshoot; wc >= 4 oscillates at 100 ms delay.
constexpr double CAT_YAW_RATE_WC = 2.5;
constexpr double CAT_YAW_RATE_KESO = 3;
constexpr double CAT_SPEED_MAX_MPS = 0.6;   // full throttle in auto
constexpr double CAT_MANUAL_YAW_MIX = 0.5;  // manual: share of the stick used for steering

// Speed estimate from the IMU. CHECK THE SIGNS ON THE BENCH (see test steps).
constexpr unsigned CAT_FWD_AXIS = 0;        // accelerometer axis pointing forward
constexpr double CAT_FWD_SIGN = 1;          // push forward -> accel_forward > 0
constexpr double CAT_PITCH_SIGN = -1;       // logs CAT025/026: raw accel_x = -g*sin(pitch) -> -1 removes it
constexpr double CAT_HEADING_SIGN = -1;      // turn RIGHT by hand -> heading increases
constexpr double CAT_FUSION_W = 0.3;        // IMU <-> model crossover [rad/s]
constexpr double CAT_ZUPT_S = 2.0;          // no thrust this long -> speed = 0, re-measure bias
constexpr double CAT_MAG_TAU_S = 2.0;       // heading: gyro for fast changes, compass slower than this
constexpr double CAT_TILT_TAU_S = 0.5;      // low-pass of the accelerometer for the compass tilt correction
// Front ESC keep-alive: the BLHeli_S ESCs start beeping (beacon) after some time at zero
// throttle. While ARMED, the front motors get CAT_FRONT_KICK_CMD for CAT_FRONT_KICK_MS once
// at arming and then every CAT_FRONT_KICK_PERIOD_MS. That resets the ESC beacon timer.
// 0 = off. Find the smallest working values on land WITHOUT propellers (48 = zero throttle).
constexpr uint16_t CAT_FRONT_KICK_CMD = 100;
constexpr uint32_t CAT_FRONT_KICK_MS = 90;
constexpr uint32_t CAT_FRONT_KICK_PERIOD_MS = 30000;
// A mistake here should fail compilation rather than start motors during calibration.
constexpr float ESC_CURRENT_FILTER_TAU_S = 0.4f; // low-pass time constant for the current [s]
constexpr uint8_t ESC_CURRENT_ADC_AVERAGING = 8; // hardware averaging per analogRead (1, 4, 8, 16, 32)
static_assert(!CALIBRATE_IMU_ON_BOOT || ITC_OUTPUT_MODE == 0,
              "Calibrate only in sensor bench mode.");




} // namespace config
} // namespace itc
