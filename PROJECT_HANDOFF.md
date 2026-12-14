# Kinetism ESP32 firmware development handoff

## Enclosed wearable power trials, 14 December 2026

The user kept the motion update rate at 25 Hz (40 ms). Both boards remained in their cases at the intended separation and obstruction. At the previous +20 dBm and 160 MHz settings, Main paired 851 consecutive samples in 34 seconds with the phone disconnected. The radio trials below used an 80 MHz CPU, the same sampling and phone intervals, and the existing clock and pairing checks.

| Default BLE TX power on both boards | On-device result |
|---|---|
| −15 dBm | Both IMUs maintained 25 Hz. Main submitted phone notifications successfully but received zero forearm packets in 130 seconds. The peer also failed to connect after a restart. |
| −12 dBm | Main continued scanning and received zero forearm packets across 40 one-second summaries. Its boot log confirmed an 80 MHz CPU. |
| 0 dBm | The forearm connected and delivered 211 packets. Main logged a peer disconnect at 13.5 seconds after boot. The phone remained subscribed. |
| +3 dBm | After startup, 10 of 2,203 Main samples lacked a forearm pair (0.45%). Main submitted 2,184 phone notifications with zero errors. |
| +6 dBm | After startup, one of 2,203 Main samples lacked a pair (0.045%). On a second flash and capture, 711 of 3,330 lacked a pair (21.4%). Main submitted all 3,297 attempted phone notifications in that window. The intermittent lapse ruled out selecting +6 dBm as stable. |
| +12 dBm | In 88 seconds after startup, Main paired all 2,203 samples and submitted 2,182 phone notifications with zero errors. The missing-packet counter stayed flat. |

Both boards were left at +6 dBm after the repeat test. The +9 dBm trial and a repeat at +12 dBm remain outstanding. No battery-side current measurement was available.

## Forearm stability bench comparison, 14 December 2026

With the phone subscribed, the earlier capture had 1,655 paired and 248 unpaired upper-arm samples between 5.3 and 43.3 seconds after boot. FE62 reception continued and the log recorded no peer disconnect. In the same window after the update, Main paired all 1,903 samples and submitted 1,894 successful phone notifications.

Main now gives the peer two sampling periods to deliver interpolation endpoints. This adds 20 ms of buffering at 50 Hz. The 50 ms local freshness gate, 5 ms clock uncertainty ceiling and sequence-gap checks still apply. Both boards suppress NimBLE per-notification INFO logging. The active-clock offset estimator budgets 250 ppm relative drift, with a synthetic regression at both extremes. This is a design assumption for the two crystal-referenced clocks and physical timing alignment remains unmeasured. [ESP32-C6 crystal specification](https://docs.espressif.com/projects/esp-hardware-design-guidelines/en/latest/esp32c6/schematic-checklist.html)

## Dual-link forearm pairing, 14 December 2026

Main received FE62 packets at roughly 50 Hz while the app was subscribed, but the original clock fit rejected the BLE round trips and discarded every peer sample. Both boards now run a matching FE66 update. Main requests a 7.5 ms peer connection interval at connection creation and sends a phase-3 probe about every 113 ms. A subscribed Sensor sends an independent phase-5 transmit timestamp about every 89 ms. Main bounds the remote clock offset using ordering of request, response and one-way arrival timestamps, expanding bounds for up to 2,000 ppm relative drift. Beacons can tighten a recent exchange but cannot renew its three-second lifetime. The original linear fit is available as a fallback. The 5 ms uncertainty gate, FE62 layout and phone CSV are preserved.

In the post-flash USB capture Main reported two nonzero orientations, SYNC=1, PAIR_FRESH=1 and PHONE_NOTIFY=1. At 44 seconds Main had paired 1,875 samples, counted 312 unpaired (including startup), and recorded 2,061 successful phone notification submissions with zero errors. Frames can still be upper-only when a fresh pair is unavailable. These counters establish on-device pairing and notification submission. Android rendering and physical timing accuracy require separate verification.

## Forearm Sensor bench capture, 14 December 2026

Flashed device 1 on COM4 and verified the written image hash. The BNO080 acknowledged a 20,000 microsecond interval. At 20 seconds Sensor measured 49.99 Hz, with 986 valid queued samples, zero drops, zero invalid samples, zero I2C/parser errors and zero timeouts. Main subscribed to the node stream and Sensor recorded 1,014 successful notification sends by 21 seconds. Only Sensor was on USB during this capture. Main-side clock convergence, paired frames and forearm motion in Android still need confirmation.

## Main bench capture, 14 December 2026

Flashed device 0 on COM3 with the ESP-IDF v6.1.1 build using 100 kHz I2C, a longer SCL stretch timeout, one write per outbound SH-2 packet and delayed feature readback. Feature 8 reported a 20,000 microsecond interval. At 15 seconds the monitor recorded 49.96 Hz, 736 valid queued samples, zero queue drops, zero invalid samples, zero I2C/parser errors and zero timeouts. By 16 seconds the phone-facing characteristic was subscribed and NimBLE had accepted all 644 notification attempts. The capture verifies upper-arm acquisition and transmission on Main. Android screen behavior and forearm pairing require separate confirmation. Only Main was flashed during this test.

## Android compatibility investigation, 12 December 2026

| Item | Native Android expects | Main before this fix | Compatible |
|---|---|---|---|
| Scan | Physio_A name prefix or Kinetism UUID | Physio_A and internal service advertised, Kinetism UUID in scan response | Yes |
| Service | 4fafc201-1fb5-459e-8fcc-c5c9c331914b | Same UUID in NimBLE little-endian order | Yes |
| Characteristic | beb5483e-36e1-4688-b7f5-ea07361b26a8 | Same UUID in NimBLE little-endian order | Yes |
| Properties and subscription | Notify, callback and CCCD enable, no start command | Notify-only, checks subscription per connection and characteristic value handle | Yes |
| MTU | Requests 247 | Checks actual ATT MTU minus three per recipient | Yes if negotiated payload fits |
| Encoding and length | One UTF-8 frame per notification, variable length | ASCII subset of UTF-8 | Yes |
| Field count, order and convention | Eight floats, upper XYZW followed by forearm XYZW | Reorders normalized signed WXYZ Q14 to XYZW | Yes |
| Delimiter and precision | Comma, finite decimal or exponent, surrounding whitespace accepted | Commas and three decimals, no newline or trailing NUL | Yes |
| Missing orientation | Four zeros decode as absent, both absent rejected | Suppressed all notifications until both sensors paired | **No** |

Android BleSource.kt discovers the characteristic, registers its callback and enables notifications. Each callback submits one payload to FrameParser.parse in SensorFrame.kt. SensorLink publishes accepted frames for the active source. There is no wire timestamp, freshness check or multi-frame delimiter on Android. A connection alone establishes neither CCCD success nor a usable MTU. The Rust desktop client also consumes Physio CSV. The Python client subscribes to binary FE61. Sensor-to-Main FE62 remains binary. No Flutter parser was present in this checkout for independent verification.

Both wearable profiles select common-anode GPIO levels. Red is GPIO18, green GPIO20 and blue GPIO19. The driver preloads HIGH before enabling the pins. Searching pulses red, connected pulses green and charging drives red continuously. Brightness is set by the existing timed pulses. There is no PWM or separate error mode. Confirm polarity and color order on the physical assembly.

The low-priority 1 Hz task snapshots the latest normalized local sample and synchronized peer history. At 50 Hz a timestamp aged 50 ms or more, or one in the future, prints as unavailable. Main reports GATT clients, phone subscription, NimBLE successes and errors, FE62 packets, clock validity and pairing counts. Sensor reports local production, subscription and sends. The setup result and local sequence distinguish failed setup, absent reports and advancing acquisition. The five-second report includes queue evictions and invalid samples. See DEVELOPMENT_SETUP.md for a Main-only test and Sensor disconnect/recovery procedure.

### Verified application images, 12 December 2026

| Profile | Application bytes | SHA-256 of the complete application file |
|---|---:|---|
| `build-main/esp32c6_imu_node.bin` | 702880 | `289a9957dd10fd36ce1f153181129d38b33c78d0d57cb373c364814deaeae02c` |
| `build-sensor/esp32c6_imu_node.bin` | 702864 | `348ff63c3e167492e48644a60bb7dc7b25b0505f268d20e391de653f0b2f1cba` |

ESP-IDF v6.1 generated both profiles. Their generated configurations select IDs 0 and 1 respectively, common-anode LEDs and USB Serial/JTAG. Esptool identified both images as ESP32-C6 and validated their checksums and embedded hashes. A Windows log-file lock interrupted the initial Sensor cleanup. The generated remnants were moved to temporary storage and Sensor was rebuilt from fresh configuration.

The native C suite passed, including signed quaternions, missing/stale data, the two-hour pairing simulation, subscription flags, LED GPIO levels and role-specific diagnostics. The real Android parser accepted paired, upper-only and recovered C-formatted frames. All three Python protocol tests passed. Serial enumeration returned no ports. Flashing, on-air CCCD and MTU negotiation, actual Android updates, IMU rate and LED color/polarity checks remain bench work.

### Source and file inventory for the compatibility fix

The Android sources below are relative to `apps/kinetism_android` in the Kinetism project.

| Stage | Source | Finding |
|---|---|---|
| Discovery, MTU and CCCD | `core/sensor/src/main/java/com/kinetism/sensor/BleSource.kt`, lines 41-54 and 221-249 | The Nordic manager requests MTU 247, installs the callback and queues notification enable. The app checks the name prefix or advertised service UUID. |
| Payload and missing data | `core/domain/src/main/kotlin/com/kinetism/domain/sensor/SensorFrame.kt`, lines 54-114 | The parser requires strict UTF-8 and exactly eight finite values. External whitespace, including a trailing newline, is tolerated. The encoder uses a zero group for an absent forearm. |
| Callback to UI | `BleSource.kt` line 194, `SensorLink.kt` line 135, `ConnectSensorScreen.kt` line 79 | The callback submits accepted frames to the Bluetooth source. Compose observes the hub snapshot. A NimBLE success counts local stack acceptance. A live callback and screen update require testing on Android. |
| Firmware transmission | `main/main.c`, `components/protocol/tracking.c`, `components/protocol/include/tracking.h` | A fresh local sample can trigger a CSV send without a pair. Only an explicitly absent forearm is zero-filled. A supplied invalid quaternion fails validation. |
| BLE observability | `components/ble/ble_network.c`, `components/ble/include/ble_network.h`, new `components/ble/include/stream_state.h` | Track current and previous subscriptions on each live connection, attempts, successes, error codes, MTU rejections and received peer packets. |
| Serial diagnostics | `main/main.c`, new `main/stream_diagnostics.h` | Role-specific 1 Hz snapshots run independently of acquisition. |
| LED and profiles | `components/led/rgb_led.c`, `components/led/include/rgb_led.h`, new `components/led/include/led_level.h`, `sdkconfig.main.defaults`, `sdkconfig.sensor.defaults`, `build_profile.py` | Active-low output and latch initialization, per-profile polarity verification and immediate OFF synchronized with the pulse timer. |
| Regression tests | `tests/tracking_test.c`, new `tests/PhoneParserTest.kt` | C decoder, pairing, formatter, role diagnostics, subscription state, LED levels and end-to-end C formatter to Kotlin parser. |
| Guides | `DEVELOPMENT_SETUP.md`, `PROJECT_HANDOFF.md`, workspace `AGENTS.md`, `documentation/hardware.md`, `documentation/ble_protocol.md` | Test commands, bench procedure, transport behavior and indicator wiring. |

## Context for Continuing with ChatGPT

Kinetism uses two battery-powered XIAO ESP32-C6 wearables with BNO080 IMUs to send upper-arm and forearm orientation to a rehabilitation app. Each board has a 350 mAh battery, maintained switch, status LED and battery divider. The production firmware is in `firmware/esp_idf`. Treat the Arduino tree as a separate demo. The native Kotlin/Compose app under `Kinetism-app-main/Kinetism-motion-telemetry-main/apps/kinetism_android` is the phone compatibility target. Its `BleSource.kt` requests MTU 247, and its `SensorFrame.kt` parses two XYZW quaternions. The Rust desktop client consumes the same CSV format. The Python desktop client under `python_app` consumes the internal binary protocol.

Device 0 is the upper-arm Main. It serves the phone and subscribes to device 1, the forearm Sensor. Both profiles compile the same source. They produce distinct binaries and maintain separate sdkconfigs. Open the ESP-IDF v6.1 environment, enter the production firmware directory and run `python build_profile.py main --clean` and `python build_profile.py sensor --clean`. The older sdkconfig and previous build directory are independent of this workflow. See [Development setup](DEVELOPMENT_SETUP.md) for tool versions, commands and bench procedures.

The firmware now requests 50 Hz game rotation vectors, timestamps acquisition, synchronizes the two monotonic clocks and sends a fresh upper-arm orientation with optional synchronized forearm orientation. The device-level IMU calibration commands remain on FE63. Phone-triggered anatomical neutral calibration, phone start/stop and phone-visible calibration status are deferred. Game rotation vector uses gyro and accelerometer fusion without magnetic heading correction, so yaw drift remains possible.

Software tests passed for report decoding, signed Q14 conversion, CSV ordering, clock drift, timestamp extension, pairing, queue overflow and packet layouts. A JVM check passed a firmware-generated CSV through the native Android parser. The Python protocol suite passed all three tests. Physical streaming, sleep, timing and battery behavior await measurement. The first bench task is to confirm each IMU acknowledges and delivers the requested report interval, then connect both boards and record peer MTU and sync convergence before connecting Android.

## Architecture and protocol

1. The acquisition task owns the I2C bus. GPIO16 interrupts wake it. It reads SHTP headers, consumes bounded chunks with repeated headers, handles multi-report payloads, and reconstructs per-report time using the interrupt clock, SH-2 base timestamp and report delay. Unknown or malformed reports produce no sample. Queue capacity is 64 samples. Producers overwrite the oldest sample and count the eviction. The transmitter receives a semaphore wakeup. Calibration requests and status messages use separate queues.
2. Sensor sends FE62 packets with a 9-byte header and three fixed 16-byte slots, 57 bytes total. Each new packet contains one valid sample. The on-wire base time is the low 32 bits of local acquisition microseconds. Main extends it around the most recent full-width sync observation. Sequence numbers are 16-bit. Packet samples contain signed little-endian WXYZ Q14 components, with 16384 representing 1.0. The current driver only enables orientation. Acceleration fields are zero and should be treated as unavailable.
3. Main discovers FE62 and FE66 descriptors and waits for both CCCD writes. A NimBLE host timer retries idle discovery and advertising and schedules the FE66 probes described above. The 36-byte format retains phases 1/2 for legacy exchanges. Phases 3/4 designate Main as initiator and Sensor as responder. Main fits a linear slope and offset over up to eight accepted midpoint observations. It rejects excessive round-trip time, checks residual plus half current RTT against the configurable 5 ms limit, and expires the model after three seconds. This uncertainty estimate depends on link symmetry. A peer reconnect clears pairing history and clock state.
4. In the paired build Main delays the local sample by two acquisition periods (40 ms at 50 Hz) to allow a forearm bracket. It chooses a close neighbor within 5 ms or interpolates with shortest-path SLERP between consecutive valid observations. Sequence gaps prevent interpolation. FE61 carries Main-local data even when no pair is available. When both samples are present, the earlier timestamp is the frame base and the offsets identify the two sample times. No quaternion multiplication or anatomical coordinate transformation occurs in the firmware.
5. Main advertises `Physio_A` with the internal service in the advertisement and Kinetism service in scan response. The phone service is `4fafc201-1fb5-459e-8fcc-c5c9c331914b`, with notify-only characteristic `beb5483e-36e1-4688-b7f5-ea07361b26a8`. A notification contains eight ASCII floats at three decimal places, ordered upper XYZW then forearm XYZW, with no newline. Sends check the characteristic subscription and actual MTU. Sensor advertises `PHYS_N1`. Use both upgraded images for synchronized pairs.
6. Internal UUIDs use the Bluetooth base UUID, starting at `0000fe60-0000-1000-8000-00805f9b34fb`. FE61 is the combined stream, FE62 node stream, FE63 control, FE64 status, FE65 calibration status and FE66 sync. The C and Python wire layouts remain compatible. FE64 has a pre-existing placeholder read handler. Legacy node-stream writes are still accepted and dropped. The paired path uses notifications. Outside paired mode the legacy election still lacks on-air candidate exchange.
7. GPIO0 LOW triggers debounced shutdown. The firmware first sets up HIGH-level wake, then stops transmission, requests IMU sleep, turns off the LED and shuts down BLE. GPIO1 supplies the calibrated ADC reading. A low-duty LED pulse indicates search or connection, and charging is solid red. USB Serial/JTAG leaves UART pins GPIO16 and GPIO17 available for IMU interrupt and reset. Board wiring and leakage remain bench items.

## Development log and file inventory

**11 December 2026, Malaysia time.** The original feature setup used the SH-2 command-request ID for Set Feature, read report fields at incorrect offsets, discarded acquisition time and reused a cached forearm reading. The project sdkconfig selected the UART console on IMU pins. Battery code sampled repeatedly and substituted 3700 mV on failure. The original hardware guide asserted a standby current without a measurement.

The following paths are relative to `firmware/esp_idf` unless indicated.

| Files | Change and verification |
|---|---|
| `build_profile.py`, `sdkconfig.main.defaults`, `sdkconfig.sensor.defaults` | New isolated build entrypoint and per-role defaults. Checks the generated target, role ID, paired mode and console before reporting success. |
| `components/device_config/CMakeLists.txt`, `components/device_config/device_config.c`, `components/device_config/include/device_config.h` | New compile-time role, peer ID and stream capabilities shared by application wiring and BLE. |
| `main/main.c`, `main/Kconfig.projbuild`, `main/CMakeLists.txt` | Acquisition, control/status queues, transmission, diagnostics and cooperative shutdown. New rate and maximum-error settings. |
| `components/imu/bno080.c`, `components/imu/include/bno080.h`, `components/imu/include/sh2_rotation.h` | Correct Set Feature, read interval response, decode bounded SH-2 reports, reconstruct acquisition time, handle sensor reset and request sleep. Production report decoder exercised with host fixtures. |
| `components/protocol/CMakeLists.txt`, `components/protocol/include/imu_protocol.h`, `components/protocol/include/tracking.h`, `components/protocol/tracking.c` | New host-testable queue, clock fit, history, quaternion normalization, interpolation and CSV formatter. Added packed-size assertions. |
| `components/ble/CMakeLists.txt`, `components/ble/ble_network.c`, `components/ble/include/ble_network.h` | Per-peer discovery, CCCD setup, MTU checks, synchronized packet processing and subscription-specific notifications. Phone UUID and CSV format preserved. Radio scheduling needs bench verification. |
| `components/battery/battery_mon.c`, `components/battery/include/battery_mon.h`, `components/power/power_mgmt.c`, `components/led/rgb_led.c` | Calibrated battery snapshots, invalid reading handling, debounced switch and reduced LED duty. Physical accuracy and current await measurement. |
| `tests/tracking_test.c` | New native C tests. Includes truncated input, signed data, CSV truncation, drift, delayed exchange rejection, rollover, stale samples, sequence gaps, SLERP, MTU limits and queue overflow. |
| `../../AGENTS.md`, `../../documentation/hardware.md`, `../../documentation/ble_protocol.md`, `../../documentation/packet_format.md`, `DEVELOPMENT_SETUP.md`, `PROJECT_HANDOFF.md` | Corrected GPIO0 wake and leakage information, added setup, bench procedures and continuing context. |

## Validation record

- **Environment verified.** Windows x64, ESP-IDF v6.1.0, RISC-V GCC 15.2.0, CMake 4.0.3, Ninja 1.12.1, Git 2.52.0 and IDF Python 3.14.3. The SDK includes ESP32-C6, the Python requirements check passed and the tool inventory passed with the EIM path adjustment in the setup guide. The target toolchain was already installed. A temporary Zig 0.14.1 installation provided an additional native host compiler.
- **Host tests passed.** Compiled production C and ran assertions natively. A two-hour synthetic 50 Hz stream exercised 360,000 Sensor samples with 100 ppm drift. All 359,949 eligible timestamps after warm-up paired across both wire-counter rollovers. This fixture uses a symmetric simulated link and constant orientation. The three existing Python protocol tests passed. Isolated JVM smoke test compiled the production Android `Math3d.kt` and `SensorFrame.kt` and correctly decoded an actual C-formatted negative-X upper quaternion and identity forearm. No Android source edits were required.
- **Build milestones.** The initial scratch build overlapped an acquisition API edit and cannot establish the state of the original checkout. The two isolated profile builds succeeded during development. Final artifact verification is recorded below.
- **Hardware pending.** Software-only validation was selected. Neither wearable was flashed. Live Android, Flutter, Python BLE, timing, remounting, power, sleep and reconnection tests await hardware. No clinical performance measurements were made.
- **Documentation destination.** Local Markdown only, per user selection. No Notion page was created or updated.

## Historical build artifacts from 11 December

Both paired profiles passed a clean build and the subsequent rebuild for the BLE discovery recovery change. The legacy compile check passed with `CONFIG_PHYSIO_COMPAT_ENABLE` disabled. The generated paired configurations selected esp32c6, 50 Hz, 20 ms CSV interval, 5,000 microsecond maximum pairing error, and USB Serial/JTAG. Inspection of each linked ELF confirmed its compiled role, peer ID and phone/central capabilities. Esptool verified the chip ID, checksum and embedded validation hash of both application images.

| Profile and app image | Device / peer | Bytes | File SHA-256 |
|---|---|---:|---|
| `build-main/esp32c6_imu_node.bin` | 0 / 1 | 699392 | `6a2dd0036382b053d5779f62aca0ca1b19f3fd35f72d2dbe4840ccadbed9bf9f` |
| `build-sensor/esp32c6_imu_node.bin` | 1 / 0 | 699376 | `859d88c0cfcd622a5966beb446333c122bc2f189161e7bd33da1fe406aa1f9ee` |

Use the profile-specific flash instructions in [Development setup](DEVELOPMENT_SETUP.md) so the bootloader and partition table are included. These hashes identify the earlier firmware revision.

## Prioritized bench work

1. Verify pinout and switch behavior on the actual assembly. Flash each identified board using its own build directory. Record reset reason, role, feature response, 50 Hz acquisition, jitter and drops.
2. Verify simultaneous phone and forearm links, CCCDs, actual MTUs and connection intervals. Test disconnect, reboot and recovery independently. Record synchronization uncertainty and compare physical timestamp alignment against a shared stimulus.
3. Run a sustained motion capture across timestamp rollover. Measure sample loss, end-to-end latency and yaw drift at different movement speeds and after remounting. Investigate the legacy FE64 status implementation separately if a consumer requires it.
4. Compare battery ADC with a meter at several voltages. Measure battery-side power in each mode, verify GPIO0 sleep/wake, and record the effect of external pull-ups and divider impedance.
5. Define anatomical calibration and streaming-control semantics with the app team before extending the phone GATT service.
