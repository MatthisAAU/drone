# ITC quadrotor software

This Arduino library contains the Teensy 4.1 flight application, instrumented bench sketches and reusable estimation, control and communication modules. Begin with [Drone.ino](examples/Drone/Drone.ino). It selects features at compile time and includes the shared [application loop](src/AdrcAttitudeBench.h). For the report, see the [software reference and learning-goal map](SOFTWARE.md).

**Build status, 13 December 2026.** The installed working tree has a servo setting name mismatch in the Drone build. See the [build record](SOFTWARE.md#build-record) for the diagnostic, selected libraries and reproduction steps. The library version alone does not identify this working tree.

## Which application?

| Entry point | Purpose and configuration in this snapshot |
|---|---|
| [Drone](examples/Drone/Drone.ino) | Roll/pitch angle and body yaw-rate LADRC, manual collective, height preview, MAVLink, disarmed AUX servos, NEW logs |
| [ADRC_Attitude_Test](examples/ADRC_Attitude_Test/ADRC_Attitude_Test.ino) | Heading variant, manual collective and height preview, ATT logs |
| [ADRC_Yaw_Rate_Test](examples/ADRC_Yaw_Rate_Test/ADRC_Yaw_Rate_Test.ino) | Currently a pitch-only rig with fixed 0.20 collective above the low-throttle gate, YRT logs |
| [FlightApp](src/FlightApp.cpp) | Separate modular application with legacy attitude and height controllers and selectable fused height |
| [Servo_test](examples/Servo_test/Servo_test.ino) | Switchable open-loop and taught-position tests for the geared mechanism |
| [Motor_Sweep_Test](examples/Motor_Sweep_Test/Motor_Sweep_Test.ino) | Single-motor system identification |

**Hardware configuration matters.** The current order is FL/FR/RL/RR on pins **6/8/4/5**, with ICM-20948 on SPI1 and VL53L1X/BMP280 on Wire1. Output mode **2** permits motor operation. Read [Config.h](src/Config.h) and the selected sketch together before a hardware test. The older guides, including [src/README.md](src/README.md), describe a different entry point and pin map.

The [source provenance](THIRD_PARTY.md) and [license text](COPYING.txt) accompany the implementation. Use the source and build record for the current hardware and external library inventory.
