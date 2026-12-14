# Software design and evidence for the ITC quadrotor

Engineering reference for a report on **Cyber Physical Systems Design and Programming**, Aalborg University, 2026–27. Snapshot of the local Teensy library on 13 December 2026, based on Git revision `c22a121` plus tracked edits and untracked modules. The [module map](#learning-goals) gives a writing plan and the scope of the evidence. The [build record](#build-record) distinguishes the installed sources from a temporary build.

## System boundary and design rationale

The engineering problem is to stabilize a four-rotor vehicle with asynchronous radio, inertial and rotor measurements while keeping motor output responsive to disarm and stale data. The hybrid vehicle also has geared actuators and a height-sensing subsystem. Software evidence covers flight stabilization, estimation and separate mechanism tests. Autonomous transition, underwater operation and closed-loop altitude flight require their own experimental evidence.

The design separates continuous mechanics, sampled control, interrupt-driven actuation and lower-rate observation. The radio supplies pilot intent. Each enabled controller computes one requested effort. A shared allocator converts all requests into four bounded commands. An independent guard decides whether commands can reach the ESCs. The controller receives an estimate of realized effort, allowing its disturbance model to account for actuator limitations. Telemetry and persistent logs expose different parts of this chain.

[Drone.ino](examples/Drone/Drone.ino) selects the application. [AdrcAttitudeBench.h](src/AdrcAttitudeBench.h) contains setup, scheduling, logging and the active control path. [Types.h](src/Types.h) defines sensor, receiver and motor records. [Config.h](src/Config.h) sets gains, timing, pins and limits. [FlightApp.cpp](src/FlightApp.cpp) is an alternative application with a different controller and height selection. Arduino can compile library translation units that the chosen entry point never calls. Establish runtime use by following calls from the sketch.

```mermaid
flowchart LR
  RC["Pilot channels via CRSF"] --> R["Reference generation"]
  R --> C["Discrete LADRC per enabled axis"]
  RC --> M["Shared allocation and limits"]
  C --> M
  M --> G["Frame guard"]
  G --> A["ESCs and rotors"]
  A --> P["Rigid-body motion"]
  P --> S["Sensors and attitude estimator"]
  S --> C
  A --> E["Effort reconstruction"]
  M -. "table fallback" .-> E
  E --> C
  S --> H["Height preview and diagnostics"]
  E --> H
```

The direct RC-to-allocation arrow represents manual collective. In active height mode a normalized, limited force request replaces it. The feedback from effort reconstruction updates the controller state used at the next sample. The four physical actuators couple otherwise scalar channel controllers.

## Platform, timing and concurrency

Teensy 4.1 uses an NXP i.MX RT1062 with a 600 MHz ARM Cortex-M7. Tightly coupled instruction and data memory support fast foreground and interrupt code. The second RAM region holds the large flight log buffer through `DMAMEM`. Hardware timers and DMA generate precisely timed output pulses while the processor runs C++ calculations. The Arduino platform identifier includes `avr` for packaging. The target processor is ARM. [PJRC hardware and memory reference](https://www.pjrc.com/store/teensy41.html)

The application is a cooperative foreground loop plus interrupts. It has no application RTOS scheduler, task priorities or ROS executor. Elapsed-time checks release work. Unsigned time subtraction handles wraparound for the short intervals used here. The estimator uses elapsed IMU time. Discrete controller coefficients assume a nominal period. Timing jitter therefore changes the physical time represented by a controller update.

| Activity | Nominal cadence | Execution and consequence |
|---|---:|---|
| Attitude and control | 1 ms | Main loop checks readiness, services receiver, reads fresh IMU and computes a proposal |
| DShot frame guard and transmission | 1 ms | Timer callback can reject an expired proposal even when foreground code stalls |
| ToF ready poll / ranging | 5 ms / 50 ms | 33 ms measurement budget. Height ADRC advances on a new accepted timestamp |
| BMP280 read | 40 ms | Asynchronous with ToF. Fusion updates when new sensor data arrive |
| Flight log | 10 ms minimum spacing | RAM snapshots, up to 3,000 normal rows plus two stop records |
| MAVLink snapshot / heartbeat | 250 ms / 1 s | Queue drained opportunistically with heartbeat priority |

[Motors.cpp](src/Motors.cpp) copies a complete receiver or control record with interrupts masked, restoring the previous PRIMASK afterward. This prevents a frame interrupt from seeing a half-copied motor vector. Each record has its own timestamp. The callback avoids sensor I/O and file writes. Synchronous bus work, interrupt load and SD operations still affect foreground latency. A 1 ms target and a 20 ms stale-control cutoff describe different requirements. Logged loop intervals sample only a subset of iterations. To establish deadlines, instrument every cycle, report worst duration and overrun count, and measure interrupt timing with a logic analyzer.

### Arming and recording states

[ArmGate](src/SafetyLogic.h) is a state machine with memory of a deliberate disarm and the preceding switch state. [Motors::onFrame](src/Motors.cpp) evaluates it immediately before output.

| Condition | Effect |
|---|---|
| Invalid readiness, missing RC or expired heartbeat | Clear arming permission and require a fresh sequence |
| Valid arm channel ≤1350 µs | Disarm and remember the low state |
| New high edge ≥1650 µs after low, throttle ≤1050 µs | Permit arming |
| Intermediate arm position | Remove permission |
| Armed, manual throttle >1050 µs | Engage enabled attitude controllers |
| Manual throttle back at or below threshold | Disengage and request STOP |
| Invalid calculation, allocation or commit | Publish an unready frame. Guard commands zero |
| Log full | End regular sampling while control continues |
| Stop confirmed and fresh arm-low received | Save, reopen a new file, clear run state and require fresh IMU data |

Receiver age must be below 100 ms and control age below 20 ms. Output mode 0 suppresses commands. Mode 3 adds height-age checks inside the interrupt. The shared attitude sketch requires mode 2 and checks height readiness in foreground when height control is selected. Height preview can fault without commanding the motors. Removing power before saving loses the RAM recording. A failed SD save or reopen inhibits the next run.

## Communication and libraries

| Link | Physical and logical exchange | Ownership |
|---|---|---|
| Receiver → Teensy | Serial5, RX21/TX20. CRSF frames carry digital channel values. The installed library defaults to 416666 baud. Channel values in µs are converted equivalents | [Receiver.cpp](src/Receiver.cpp), CRSFforArduino |
| IMU ↔ Teensy | SPI1, CS0, MISO1, MOSI26, SCK27, configured 1 MHz. Chip select identifies the device, clocked register transfers read fresh samples | [Sensors.cpp](src/Sensors.cpp), SparkFun ICM-20948, SPI |
| ToF and pressure ↔ Teensy | Shared addressed two-wire bus, Wire1 SCL16/SDA17 at 400 kHz. VL53L1X readiness/status and BMP280 pressure at address 0x76 | [Sensors.h](src/Sensors.h), Wire, Pololu VL53L1X, Adafruit BMP280/BusIO |
| Teensy ↔ four ESCs | Bidirectional DShot300 on FL6, FR8, RL4, RR5. Pulse timing encodes a command frame. The line then receives the ESC reply | [DShot driver](src/BidirectionalDShot/bidirectional_dshot.cpp), FlexPWM, timer, DMA |
| Teensy → telemetry endpoint | Serial8 at 115200 baud. MAVLink common messages, system/component 1/1 | [Comms.cpp](src/Comms.cpp), [FlightTelemetry.cpp](src/FlightTelemetry.cpp), [bundled MAVLink](src/MAVLink/MAVLink.h) |
| ESC current → Teensy | Analog pin 24, 12-bit conversion in Drone. One shared current signal | [Flight logger](src/AdrcAttitudeBench.h) |
| Geared mechanism ↔ Teensy | Servo pulse outputs 36/37, analog feedback A14/A15. Calibration sketches use 10-bit ADC | [Servos.cpp](src/Servos.cpp), Teensy Servo |
| Teensy ↔ storage and host | Built-in SD via SDIO and SdFat. USB Serial carries human-readable status and test commands | Application-specific loggers and sketches |

**Receiver validation.** The library decodes complete channel frames and invokes a callback serviced by the foreground loop. The application rejects failsafe, raw values above 2047, or converted values outside 800–2200 µs. CH1–6 mean roll, pitch, throttle, yaw, arm and AUX. Stick values are limited to 1000–2000 µs. A stale frame produces an invalid default receiver state. Frame integrity, freshness and arming permission are distinct checks.

**Actuator communication.** A DShot frame packs 11 command bits, a telemetry bit and a four-bit inverted checksum for bidirectional operation. The driver decodes the returned pulse intervals and group-coded data, checks integrity and stores rotor speed. The 300 kbit/s signaling rate describes the bits within a frame. The 1 kHz cadence describes how often commands are sent. Latest valid electrical speeds and window-averaged diagnostic speeds have separate accessors.

**Telemetry.** HEARTBEAT carries arm, health and mode. NAMED_VALUE_FLOAT carries a timestamp and short field name. The sender checks UART space, prioritizes heartbeat and finishes a bounded snapshot before starting another. The compile-time budget assumes 8N1, 60 × 30 bytes × 4 Hz plus 21 bytes/s, about 72.2 kbit/s against 115.2 kbit/s capacity. Queuing a packet locally gives no delivery acknowledgment. Flight control uses CRSF independently of telemetry reception. The application implements outbound monitoring. The external radio transport, ground-station configuration, delivery loss and latency need separate evidence.

**Analog conversion.** Current in amperes is approximately (ADC × 3300/4095 × divider ratio − zero offset in mV) / 40. The configured ratio is 1 and offset is zero. This represents aggregate supply current subject to sensor calibration. Servo command pulse width, feedback voltage and mechanical angle are separate quantities. Teensy analog inputs are limited to 3.3 V. The command interfaces shown here use timed digital signals.

## Estimation and control

### Attitude measurement

[Imu::readFresh](src/Sensors.cpp) obtains acceleration in g and angular velocity in degrees/s, removes axis biases and records gyro clipping. The shared sketch selects ±1000°/s. [AttitudeEstimator](src/Control.cpp) applies first-order filters x_f[k] = (1−α)x_f[k−1] + αx[k], with α = 0.20 for acceleration and 0.19 for gyro. At regular 1 ms intervals the equivalent exponential time constants are approximately 4.48 and 4.75 ms. Actual sample spacing matters.

The six-axis Madgwick update uses mounting signs (gx, −gy, −gz) and (−ax, ay, az), quaternion integration and gravity correction with β = 0.04. Euler outputs are in degrees. Gravity constrains tilt, while heading can drift from gyro bias. Translational acceleration can disturb the gravity estimate. The body-Z gyro rate used by the yaw-rate loop differs from the Euler heading derivative during combined tilted motion.

### Channel definitions

| Channel | Reference and measurement | Effort | Nominal wc / observer multiplier |
|---|---|---|---|
| Roll, pitch | Stick angle ±30°, estimated Euler angle | Axis torque in N·m | 7 rad/s / 3 |
| Yaw rate, active in Drone | Reversed stick rate ±160°/s, filtered body-Z gyro | Yaw torque in N·m | 5 rad/s / 2.5 |
| Yaw heading, selectable | Integrated stick rate, unwrapped heading relative to arming | Yaw torque in N·m | 1 rad/s / 4 |
| Height, preview in Drone | Equivalent 0–2 m stick reference, accepted ToF height | Total force in N | 3 rad/s / 2 |

The heading channel accumulates wrapped yaw increments across ±180°. Its target stays fixed at centered stick. Rate mode requests zero body rate at center. Both yaw modes omit derivative feedforward. The current snapshot bypasses roll/pitch TD (`USE_ANGLE_TD=false`). When enabled, independent Han tracking differentiators start from the measured angle at engagement with zero rate. They integrate reference and rate with explicit Euler, acceleration parameter 1000°/s² and smoothing parameter 0.010 s. The controller receives the shaped angle and half its derivative. Bypass supplies the raw angle and zero derivative. [Reference generation](src/AdrcAttitudeBench.h)

### Continuous model and discrete implementation

For small rotations about a principal axis, I·θ̈ = τ + disturbance. In degrees the nominal input gain is b₀ = (180/π)/I. The active mass is 2.2 kg and inertias are 0.0537, 0.0243 and 0.0701 kg·m² about x, y and z. Rate control has relative degree one. For vertical motion, m·z̈ = T cos(φ) cos(θ) − mg + external force. Near level the physical gain from newtons is 1/m. The configured height gain is **1.0**, while 1/2.2 ≈ 0.455. Treat the configured gain as provisional and reconcile it with the force units before claiming model equivalence.

Linear active disturbance rejection control (LADRC) groups uncertainty and external loading into a total disturbance. A conceptual extended state observer (ESO) estimates motion and disturbance using the measured output and applied effort. The firmware implements an equivalent discrete feedback recurrence. Its stored delay states should be described as computational states unless an explicit coordinate transformation to physical observer states is provided.

[ADRC.cpp](src/ADRC.cpp) maps bandwidths to poles p = exp(−wc·Ts), q = exp(−kESO·wc·Ts). Second-order gains are k₁ = (1−p)²/Ts² and k₂ = [4−(1+p)²]/(2Ts). The [yaw-rate coefficient builder](src/BenchYawControl.h) implements the first-order variant. For a channel with measured output y, requested reference r and weighted rate v, the code evaluates

```text
f[k]     = x1[k] − β0 y[k]
u_req[k] = (k1 r[k] + k2 v[k])/b0 + f[k]
x1[k+1]  = x2[k] − β1 y[k] + γ0 û[k] − α1 f[k]
x2[k+1]  = x3[k] − β2 y[k] + γ1 û[k] − α2 f[k]
x3[k+1]  = γ2 û[k] − α3 f[k]
```

`calculate()` holds the measurement and feedback pending allocation. `commit()` accepts estimated applied effort û, checks finite next states and advances the recurrence. This ordering avoids an algebraic loop. Fresh RPM describes recent physical response and can lag the newly issued command. A conceptual ESO arrow can be labeled “estimated extended state” while a software diagram should show the one-sample update.

### Allocation and observer feedback

See [Control.cpp](src/Control.cpp), [Motors.cpp](src/Motors.cpp) and the request/commit sites in [AdrcAttitudeBench.h](src/AdrcAttitudeBench.h). For normalized collective C, total force F = Cmg. C = 1 requests one configured vehicle weight. It is neither kilograms nor a fraction of maximum throttle. Manual mode maps the clamped 1050–2000 µs stick interval to 0–4 times maximum single-motor force, then divides by mg. The pitch rig overrides this mapping.

With c = F/4, p = τpitch/(4X), r = τroll/(4Y), q = τyaw/(4a), the unconstrained motor requests in newtons are

| FL | FR | RL | RR |
|---|---|---|---|
| c+r−p−q | c−r−p+q | c+r+p+q | c−r+p−q |

X and Y are fore–aft and lateral lever arms from the center, each 0.1175 m. The diagonal radius is √(X²+Y²). The mixer uses a = 2.3077×10⁻⁸ / 1.5715×10⁻⁶ m. Summing the four requests cancels the differential terms. Independent actuator limits break that identity and can couple axes. Even a positive collective need not make every motor spin.

The selected model interpolates the measured thrust table in both directions. Example pairs (raw DShot, N) are (48, 0), (100, 0.05414), (1000, 5.1479) and (2000, 12.053). The upper endpoint uses ramp data. Nonpositive force maps to STOP. Positive commands are rounded and constrained to the configured idle and ceiling. The table is a static calibration for one powertrain and supply condition. It cannot represent motor lag or battery sag.

The reverse calculation estimates the inputs used by the observers. With RPM feedback enabled and all four readings fresh within 10 ms, convert electrical RPM to shaft rad/s using ω = (eRPM/7)2π/60. Compute fᵢ = 1.58×10⁻⁶ ωᵢ² N and reaction moment magnitude mᵢ = 2.27×10⁻⁸ ωᵢ² N m. Otherwise reconstruct all four forces from limited DShot commands and use mᵢ = afᵢ. In FL/FR/RL/RR order,

- Collective is Σfᵢ/(mg).
- Roll is Y(f₁−f₂+f₃−f₄).
- Pitch is X(−f₁−f₂+f₃+f₄).
- Yaw is −m₁+m₂+m₃−m₄.

The two yaw-to-thrust ratios differ slightly. Neither branch measures force directly. Command reconstruction precedes the asynchronous motor guard, so it cannot certify that an ESC received a command. Compare requested, allocated and guard-applied values separately.

### Vertical channel and fusion

[BenchHeightAdrc.h](src/BenchHeightAdrc.h) implements a selectable height controller. Drone currently runs it in preview alongside manual thrust. A preview is an open-loop evaluation of what the algorithm would request on the observed trajectory. The trajectory was produced by the pilot. Preview cannot demonstrate closed-loop stability.

1. Map the stick to 0–2 m. Capture a valid resting sensor height of 0.04–0.50 m. The reference uses sensor-to-floor height, with a floor at the captured value. Tracking starts above that value plus 0.05 m.
2. On new accepted range timestamps, advance the nominal 20 Hz controller. With TD enabled, use r₀ = 0.5 and h₀ = 0.05 s and the full reference derivative. Height gains are wc = 3, kESO = 2, b₀ = 1. Compare actual timestamp gaps with the fixed design period.
3. Divide requested newtons by configured weight, clamp to the available collective range and limit change to 0.8 times maximum collective per second. Convert allocated collective back to newtons for the observer. Check the landing logic for a near-zero request, target and reading within 3 cm of rest, speed within 0.08 m/s and 0.5 s settling.

[Sensors.cpp](src/Sensors.cpp) projects slant range by cos(roll)cos(pitch), assuming a horizontal target and aligned sensor. Status, tilt and distance gates precede low-pass filtering (τ = 0.10 s). A plausible numeric distance can accompany an invalid status. Replacing rejected readings with zero would invent a descent. Record ground clearance, surface, illumination and tilt.

[AltitudeEstimator.h](src/AltitudeEstimator.h) separately blends range and barometric height. It screens jumps, learns an offset from stable readings, tracks the offset near the ground and reduces range influence around 2.4 m. Barometer smoothing uses 0.5 s and offset tracking 3 s. Range hold and bridging have different time limits (0.2 s and 2 s). Inspect both source ages during dropouts, especially when an offset exists and barometer updates stop. MAVLink values hf_m, hf_ok, hf_w and hf_baro expose fusion diagnostics. Drone height preview uses range. ALT_FUSION_ENABLED selects a path in FlightApp and is currently false. The separate [VerticalFilter](src/VerticalFilter.h) should not be attributed to the Drone control path.

### Servo mechanism

[Servo_Manual_Calibration](examples/Servo_Manual_Calibration/Servo_Manual_Calibration.ino) records feedback at hand-taught output positions. Approximate 0°, 45°, 90° corresponded to median ADC counts 139, 390, 666 and 199, 350.5, 651 for the two mechanisms. [ServoFeedbackCalibration.h](src/ServoFeedbackCalibration.h) preserves half-count resolution. A gear output angle, servo command angle, pulse width and ADC count are four different quantities. Hand placement and backlash limit absolute accuracy.

[Servo_test](examples/Servo_test/Servo_test.ino) defaults to open-loop 10°, 90°, 170°, 90°, 10° commands with 200 Hz logging, a three-sample median and 150 ms low-pass filter. Compare settled spread and approach direction separately. **Keep the optional geared test disabled pending review.** [GearedReachTest.h](examples/Servo_test/GearedReachTest.h) lists two positions while target selection and termination assume three stages. This risks inconsistent targets and an out-of-bounds index.

## Reading the evidence

Use the CSV header emitted by the selected sketch as the schema. Examples and older logs differ. Preserve the original file, source snapshot, board settings, mass, inertia, propellers, battery voltage, rig constraints and operator interventions. Local datasets and MATLAB models below are external to this library.

| Question | Columns and recommended plot |
|---|---|
| Did the controller follow the stick? | Plot *_target_deg, *_ref_deg and measured *_deg together. Plot *_ref_dps and record angle_td_enabled and angle_td_dref_weight. Use yaw_rate_target_dps and yaw_rate_dps in rate mode. |
| Was the requested effort feasible? | Overlay *_req_Nm and *_alloc_Nm, then collective_req_weight and collective_alloc_weight. Mark idle, STOP, ceiling and erpm_feedback_used transitions. |
| Did the output follow the calculation? | Compare *_cmd and *_applied against *_erpm. Despite the historical name, these CSV speed fields contain averaged **shaft RPM**. Do not divide by pole pairs again. Missing readings remain missing. Squaring an average differs from averaging squared speeds. |
| Did the height loop receive new data? | Plot range_slant_m, range_raw_height_m, height_measured_m and height_target_m. Mark range_status and range_result_accepted. Deduplicate range_result_us, range_accepted_us and height_step_us independently. Compare height_effort_req_N with height_commit_N and inspect height_preview and height_fault. |
| Is the electrical model plausible? | Compare esc_current_adc and esc_current_A with the stand meter. The common shunt measures aggregate ESC current. Establish zero and scale before interpreting amperes. |

Use elapsed seconds from unwrapped us, split at resets, exclude disengaged and terminal STOP rows from tracking metrics and report the excluded intervals. Compute RMS of measured minus reference, peak error, saturation fraction and telemetry coverage over a declared window. For heading use the shortest signed angular difference. Preserve gaps when plotting. Do not infer native loop frequency from decimated CSV rows.

### Experiments suitable for the report

- **Flight.** NEW014.CSV, 8 ≤ t < 30 s, 2,200 rows. Time starts at the first row. Roll and pitch RMS relative to shaped references were 1.02° and 1.46°, versus 1.25° and 1.75° relative to raw targets. Mean requested and estimated collective were 0.986 and 0.900 vehicle weights. RPM feedback was used throughout this window and no motor commanded STOP. TD was enabled in this run. Recalculate against the chosen raw or shaped reference and label it explicitly. These observations concern one configuration and do not establish altitude regulation.
- **Pitch rig.** YRT001/002 involved hand support. The low collective and frequent STOP commands restrict differential authority. Compare both front/rear pairs against pitch effort. Exclude hand-assisted recoveries from stability claims. The current fixed 0.20 setting postdates these runs.
- **System identification.** Pair SWP0001 with log10_12 and SWP0005 with log10_12_2. Use align_tyto_sweep.m, remove the unloaded voltage offset, check polarity and use the approximate 1 mV/kg sensitivity and 9.81 N/kg. Align transition times and inspect residual lag before fitting settled plateaus. Plot force against ω² and DShot², residuals against voltage, and normalized step responses. Estimate delay separately from the time to 63.2% of the final change. The reported 60 ms thrust constant is an experimental approximation. Current sweep defaults and staircase spacing differ from historical runs.
- **Range and servos.** Compare RNG005–007 by surface using acceptance fraction per distance bin and peak/ambient rates. Hand sweeps lack an independent distance reference. Compare SRV0000–0002 distributions after settling and repeat with linkage load controlled. SERVOCAL defines desired positions only.
- **Simulation.** Archive efficient_discrete_ADRC.slx and quad_params.m with the exact gains, units, sample periods, limits and actuator model. Compare TD off, shaped angle alone and weighted derivative on the same axis and input. Report rise time, overshoot, settling and effort. A cross-axis comparison confounds shaping with inertia.

## Build record

Run from the library root with Arduino CLI on PATH. The explicit library argument and verbose resolution output help detect duplicate installations.

```powershell
git rev-parse HEAD
git status --short
arduino-cli core list
arduino-cli compile --verbose --fqbn teensy:avr:teensy41 --library "$PWD" examples/Drone
```

The installed Drone build **failed compilation**. AdrcAttitudeBench.h references SERVO_POSITION_1_DEG and SERVO_POSITION_2_DEG, while Config.h now defines per-servo constants. To isolate the error, a temporary Drone.ino copy prefixed the following aliases and used the same library and board.

```cpp
#define SERVO_POSITION_1_DEG SERVO1_POSITION_1_DEG
#define SERVO_POSITION_2_DEG SERVO1_POSITION_2_DEG
```

That copy compiled and linked with exit code 0. Flash code/data/headers were 119132/23048/8344 bytes. Free RAM1/RAM2 were 75104/7520 bytes. These are linker figures, with little RAM2 headroom. Runtime stack use, interrupt latency and peripheral behavior remain unverified. Both servos currently specify the same endpoints. A permanent correction should respect each servo's own settings. The installed firmware was unchanged and nothing was uploaded.

### Resolved dependencies

| Location | Selected copies |
|---|---|
| Teensy platform 1.62.0 | SPI 1.0, Wire 1.0, Servo 1.1.2, SdFat 2.1.2 |
| Arduino sketchbook libraries | Teensy Drone Firmware 0.0.1 (ITC5_drone_arduino), CRSFforArduino 2025.12.11, Pololu VL53L1X 1.3.1, SparkFun ICM-20948 1.3.2 |
| Arduino sketchbook libraries | Adafruit BMP280 3.0.0, Unified Sensor 1.1.15, BusIO 1.17.4 |

[library.properties](library.properties) declares only BMP280 as a dependency. Archive the resolved libraries and untracked source headers with the build log. A clean checkout of the base revision alone cannot reproduce this snapshot. Review [THIRD_PARTY.md](THIRD_PARTY.md), [COPYING.txt](COPYING.txt) and individual source notices before reuse or attribution.

## Learning goals

The following local identifiers paraphrase the [AAU module objectives for 2026–27](https://moduler.aau.dk/course/2026-2027/25E-AIE5-3?lang=en-GB). The last column indicates what a report author should demonstrate or qualify.

| Goal | Project evidence | Report task |
|---|---|---|
| K1 CPS concepts | Sensors, computation, actuators and physical feedback | Draw the boundary and explain how latency changes the plant seen by the controller. |
| K2 Design methods | Simulation, identification, component tests, rig and flight | Trace one requirement through a design decision, experiment and revision. |
| K3 ARM architecture | [Teensy 4.1](https://www.pjrc.com/store/teensy41.html), timers, interrupts and memory placement | Connect hardware resources to scheduling and buffer limits. |
| K4 OS, concurrency, state machines and protocols | Foreground loop, interrupt guard, arming and logger states | Show ownership and transitions. Discuss scheduling without assuming an RTOS. |
| K5 Intelligent sensors and actuators | Range status, IMU sampling, ESC speed telemetry | Explain device-side processing, host validation and stale data. |
| K6 Publish–subscribe and ROS | Periodic MAVLink streams and local state exchange | Discuss how a ROS bridge could publish timestamped topics. ROS middleware and subscriptions are outside the demonstrated implementation. |
| K7 Verification and validation | Build, runtime test sketches, CSV and stand measurements | Separate software correctness from physical performance. Include negative cases. |
| S1 Robotics/IoT implementation | Receiver-to-actuator path and telemetry | Trace one command through units, timing and failure handling. |
| S2 Control design | TD, LADRC, allocation and observer feedback | Compare tracking and saturation with matched settings. |
| S3 Continuous models | Inertia, force balance, motor lag and sampling | Derive the local model and identify where it fails. |
| C1 Independent development and evaluation | Test series and design revisions | Document individual contributions and evaluation criteria from project records. |
| C2 Domain analysis and CPS design | Flight, constrained rig and geared mechanism | Explain why their constraints require different test conditions. |
| C3 Fundamental techniques | Calibration, filtering, communication and real-time control | Quantify one trade-off and justify the selected implementation. |

## Handoff to a report writer

Organize the paper around requirements, physical model, embedded architecture, communication, control, experiments and limitations. Use the goal table to check coverage. Cite source symbols and the archived revision for implementation claims, primary references for theory and protocol specifications, and named datasets with windows for results. Credit borrowed drivers and algorithms separately from project integration. A source tree cannot establish authorship or individual competence.

Prioritize three figures. Show the timed sensor-to-actuator path with asynchronous guard and feedback branches. Show raw target, shaped reference, measured attitude and effort on a common flight timeline. Show range acceptance by surface with gaps and a separate height-preview trace. State units, sample counts, configuration and uncertainty in each caption.

Outstanding verification includes a clean build with independent servo targets, stage bounds in the geared test, worst-case timing under telemetry load, STOP latency under receiver loss and stale calculations, RPM fallback, and source freshness under range/barometer failure. Closed-loop fused altitude performance requires independent height truth and a separately identified active-control trial. Do not infer it from manual flight or preview logs.
