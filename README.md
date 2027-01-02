# Kinetism firmware development setup

## Firmware version warning — choose the folder for the board

This repository contains two separate ESP-IDF firmware projects. **Do not
flash a build made from one folder onto a board wired for the other version.**
Both target ESP32-C6 and use Main/Sensor roles, but their BNO080 and LED pins
differ.

| Version | Project folder | Hardware identifiers |
|---|---|---|
| **Original firmware / Version 1** | This repository root (`main/`, `components/`) | BNO080 SDA/SCL/INT/RST = GPIO22/23/16/17; I2C = 100 kHz; RGB LED = GPIO18/20/19; GPIO2 may be charger status. |
| **Wearable revision 2** | [`wearable_rev2/`](wearable_rev2/README.md) | BNO080 SDA/SCL/INT/RST = GPIO20/18/21/2; I2C = 400 kHz; red/green LEDs = GPIO19/17; GPIO2 is IMU reset, **not** charger status. |

Both use GPIO0 for the maintained power switch and GPIO1 for battery-voltage
measurement. Revision 2 does not configure a charger-status input.

Use [`DEVELOPMENT_SETUP.md`](DEVELOPMENT_SETUP.md) for Original firmware /
Version 1. Use [`wearable_rev2/README.md`](wearable_rev2/README.md) for
revision 2. Each folder has its own `build_profile.py`, profile defaults and
build directories; run build and flash commands from the matching folder. The
profiles in either project are Main (device ID 0) and Sensor (device ID 1).

Each Main can connect to a Sensor of either revision. Use one active pair at a time. See [mixed hardware setup and diagnostics](DEVELOPMENT_SETUP.md#mixing-hardware-revisions).

## BLE transmit power

V2 Main and Sensor now default to **+6 dBm**, down from **+20 dBm**.
Both V2 profiles replace `CONFIG_BT_LE_DFT_TX_POWER_LEVEL_P20=y` with
`CONFIG_BT_LE_DFT_TX_POWER_LEVEL_P6=y`. V1 uses **+20 dBm**.

| Hardware | Main | Sensor |
|---|---|---|
| V1 | [sdkconfig.main.defaults](sdkconfig.main.defaults#L7) | [sdkconfig.sensor.defaults](sdkconfig.sensor.defaults#L7) |
| V2 | [wearable_rev2/sdkconfig.main.defaults](wearable_rev2/sdkconfig.main.defaults#L7) | [wearable_rev2/sdkconfig.sensor.defaults](wearable_rev2/sdkconfig.sensor.defaults#L7) |

Existing build directories can retain the previous power setting. From the
folder for your hardware revision, run `python build_profile.py main --clean`
and `python build_profile.py sensor --clean` to regenerate both profiles.
The build helpers verify that `BT_LE_DFT_TX_POWER_LEVEL_DBM_EFF` is 20 for V1 and 6 for V2.
Flash each board with its matching image to apply the change.

## Original firmware / Version 1 development setup

For two boards wired to the Original pinout, use one checkout of this project
and build its two role profiles. Update both boards together when changing the
paired-stream firmware.

Both profiles use an 80 MHz CPU and a 40 ms orientation period (25 Hz). Main targets the same 40 ms interval for phone notifications.

## Environment

Verified on Windows x64 build 26300 with ESP-IDF v6.1.0, RISC-V GCC 15.2.0 (esp-15.2.0_20251204), CMake 4.0.3, Ninja 1.12.1, Git 2.52.0 and ESP-IDF Python 3.14.3. The desktop app uses its own Python environment. The Windows checks ran as a non-elevated user. The host had approximately 264 GiB free at inspection. The firmware depends on IDF components, including NimBLE and FreeRTOS, and local components. There are no third-party managed firmware packages to download. Espressif supports Windows, Linux and macOS. Linux and macOS builds await verification for this project.

Use Espressif Installation Manager to select v6.1.1 and the ESP32-C6 tools for the current profile build directories. On this workstation the v6.1 and v6.1.1 installations coexist. Open the v6.1.1 PowerShell terminal from EIM or dot-source its generated profile in a shell that permits local scripts. On Linux or macOS use the corresponding EIM activation shell. For a source installation with missing submodules, run `git submodule update --init --recursive` in the SDK checkout. In the original multi-project workspace this directory is named `firmware/esp_idf`; this GitHub repository is rooted at this firmware project, while the other applications remain separate. [Espressif installation guide](https://docs.espressif.com/projects/esp-idf/en/v6.1/esp32c6/get-started/index.html)

On this Windows installation the activation command in PowerShell uses the generated EIM profile.

```powershell
. 'C:/Espressif/tools/Microsoft.v6.1.1.PowerShell_profile.ps1'
```

If local script policy blocks activation, use EIM's v6.1.1 terminal, or start a separate PowerShell with `powershell -NoProfile -ExecutionPolicy Bypass` and dot-source the verified EIM profile there. In the activated shell run the following checks.

```powershell
idf.py --version
idf.py --list-targets
riscv32-esp-elf-gcc --version
cmake --version
ninja --version
python --version
python "$env:IDF_PATH/tools/idf_tools.py" check-python-dependencies
python "$env:IDF_PATH/tools/idf_tools.py" check
```

On this EIM installation the Python dependency check uses the generated profile as supplied. The tool inventory check expects the *parent* of the tools directory. If it reports a missing `esp-rom-elfs` while the C6 ELF exists in `ESP_ROM_ELF_DIR`, use this session-local workaround for the inventory check.

```powershell
$eimTools = $env:IDF_TOOLS_PATH
try {
    $env:IDF_TOOLS_PATH = Split-Path $eimTools
    python "$env:IDF_PATH/tools/idf_tools.py" check
} finally {
    $env:IDF_TOOLS_PATH = $eimTools
}
```

If `idf.py` fails with an unset `ESP_IDF_VERSION`, reopen the EIM terminal. If a compiler is genuinely missing, use EIM's installation or repair flow for this SDK version. If the console reports an encoding warning, set `$env:PYTHONUTF8='1'` for that session.

## Build and flash

Run from `firmware/esp_idf` in the activated shell.

```powershell
python build_profile.py main --clean
python build_profile.py sensor --clean
```

The helper targets esp32c6, applies shared defaults followed by the role overlay, and verifies the generated configuration. Each build uses its own `build-main/sdkconfig` or `build-sensor/sdkconfig`. The clean option regenerates only the selected profile and discards menuconfig changes in that profile. Omit it for incremental builds. Put reproducible profile changes in the overlay. The older `build/` directory and project-level sdkconfig belong to the previous workflow.

Use the same activated SDK for building, flashing and monitoring. CMake stores the absolute SDK path in each bootloader cache. If the bootloader reports that its source does not match the cached source, either reopen the terminal for the SDK that built the profile or regenerate the affected profile under the selected SDK. To preserve menuconfig changes across an SDK switch, rename the old profile build directory, recreate it, copy back only its `sdkconfig`, and run `python build_profile.py main` or `python build_profile.py sensor` in that terminal.

Flash one identified board at a time. Substitute its actual serial port, such as COM7, in these commands. The following are bench instructions.

```powershell
idf.py -B build-main -p COM_MAIN flash monitor
idf.py -B build-sensor -p COM_SENSOR flash monitor
```

Use Ctrl+] to leave the monitor. The paired builds use USB Serial/JTAG because UART0 shares GPIO16/17 with the IMU. Confirm boot role and device ID before attaching the board to the wearer. Phone discovery uses Main's `Physio_A`. Main looks for `PHYS_N1`.

The firmware also prints the latest local BNO080/BNO085-compatible orientation
to the USB Serial/JTAG console at 20 Hz. Each record is one CSV line:

```text
IMU20,<sample_time_us>,<sequence>,<qx>,<qy>,<qz>,<qw>
```

For example:

```text
IMU20,1250040,62,0.00120,-0.03410,0.70690,0.70650
```

The timestamp is the sample's monotonic microsecond time since boot, and the
quaternion values are normalized floats in x,y,z,w order. Normal ESP-IDF log
messages share the serial console; a computer-side reader should keep lines
starting with `IMU20,` and ignore diagnostic lines. The stream reports the
latest available sample every 50 ms; it skips a record if the IMU sample is
stale.

## Software tests

From the workspace root run the existing Python protocol suite.

```powershell
python_app\.venv\Scripts\python.exe -B python_app\protocol\test_protocol.py
```

From `firmware/esp_idf` use a native C compiler for the production tracking and SH-2 decoder tests. On Windows this command was exercised with Zig 0.14.1 as the host C compiler. Put its directory on the session PATH first. A temporary installation is sufficient. For example, install the pinned `ziglang==0.14.1` package into a disposable tools directory and use its `ziglang/zig.exe`. Zig is only needed for this particular host test command.

```powershell
zig cc -std=c11 -Wall -Wextra -Werror -Icomponents/protocol/include -Icomponents/imu/include -Icomponents/led/include -Icomponents/ble/include -Imain tests/tracking_test.c components/protocol/tracking.c -o "$env:TEMP/kin-tracking-test.exe"
& "$env:TEMP/kin-tracking-test.exe"
```

To pass the C formatter output through the native Android parser, run these commands in the same directory after building the host executable. Adjust the Android Studio installation path if needed.

```powershell
$android = '../../Kinetism-app-main/Kinetism-motion-telemetry-main/apps/kinetism_android/core/domain/src/main/kotlin/com/kinetism/domain'
$studio = 'C:/Program Files/Android/Android Studio'
$env:JAVA_HOME = "$studio/jbr"
$kotlin = "$studio/plugins/Kotlin/kotlinc"
$stdlib = "$kotlin/lib/kotlin-stdlib.jar"
$jar = "$env:TEMP/kin-phone-test.jar"
& "$kotlin/bin/kotlinc.bat" -no-stdlib -classpath $stdlib "$android/math/Math3d.kt" "$android/sensor/SensorFrame.kt" tests/PhoneParserTest.kt -d $jar
if ($LASTEXITCODE) { exit $LASTEXITCODE }
& "$env:TEMP/kin-tracking-test.exe" --csv | & "$env:JAVA_HOME/bin/java" -cp "$jar;$stdlib" PhoneParserTestKt
```

## Connected with zero IMU readings

Check the monitor on Main and Sensor separately. On Sensor, NODE_NOTIFY=1 and node_tx=0 with valid_queued=0 means Main subscribed but Sensor has no orientation to transmit. On Main, verify UPPER_XYZW first, then PHONE_NOTIFY and the phone send count. Main needs a valid upper-arm reading even when the forearm is absent.

The wearable profiles use a 100 kHz I2C clock. Set Feature sends the 25 Hz request as one SHTP packet. The driver services incoming packets for 250 ms before explicitly querying the interval. A zero interval in an actual feature-8 reply means the hub reports the orientation stream as disabled at that point. Compare Set Feature requested_us, its write result, the subsequent interval and the measured acquisition rate.

The acquisition task normally wakes on the falling edge of BNO080 H_INTN. If the edge is missed, it also attempts a bounded I2C read after one report period. A polled packet uses host read time when an interrupt timestamp is unavailable. Treat timing alignment in that mode as unverified. The driver reissues the orientation feature request after three seconds without a decoded orientation. The stall line includes the detected address, GPIO16 level, edge count, completed packets, bus errors and the most recently acknowledged report interval (feature_us). Compare successive lines. A zero feature_us means the current report interval has not been confirmed as nonzero.

If polled packets arrive with no IRQ edges, check continuity from IMU INT to D6 (GPIO16) and observe the active-low signal. If packets stay at zero and bus_errors rises, check SDA on D4 (GPIO22), SCL on D5 (GPIO23), reset on D7 (GPIO17), power, common ground and the breakout I2C mode. Record the boot probe address, feature response, and both role summaries after moving each board.

## Bench checks

1. Confirm GPIO0 switch levels, BNO080 INT/RST wiring, charger STAT wiring, divider ratio and the voltage on D1 against a meter. The configured divider multiplier is 2.0. Compare readings at several battery voltages to assess ADC settling. A failed reading is 0 mV and battery percentage 255 means unknown.
2. Log both device summaries over USB. Check SH-2 feature interval 40,000 microseconds and measured acquisition rate near 25 Hz. Record peak interval jitter and sequence gaps. Correlate with logic-analyzer captures of INT and I2C if jitter exceeds 1 ms.
3. Connect the native Android app while the forearm streams. Verify MTU, subscriptions, eight-field CSV and FE61 decoding with the Python client. Capture the phone's actual notification count. Observe several minutes of fast and slow movements, reconnect each peer, restart Sensor and repeat after remounting.
4. For a long run, cross at least one 32-bit microsecond rollover (about 72 minutes). Compare produced samples, sequence gaps, queue drops, notification failures and accepted pairs. Target below 0.1% sample loss in controlled conditions. Measure timestamp alignment on a common physical stimulus and end-to-end latency using a shared reference or synchronized capture. The alignment target is below 5 ms. At 25 Hz Main buffers two periods (80 ms) before transmission, which exceeds the original 50 ms end-to-end target. Synchronization estimates alone cannot establish either measurement.
5. Measure whole-board current from the battery supply with USB detached for acquisition, dual-link streaming and switch-off sleep. Include the external BNO080, pull-ups, divider, LEDs and XIAO charger. Exercise low battery, debounce and repeated wake cycles. Record measured current before estimating runtime for the 350 mAh cell.

Start with Main alone. Verify changing UPPER_XYZW, then connect Android and confirm GATT_CLIENTS increases, PHONE_NOTIFY becomes 1 and ok advances. SENT means NimBLE accepted a notification during the last interval. Verify callback delivery separately on the phone. PHONE_CONNECTED and MAIN_CONNECTED identify a connected client after its first subscription to the corresponding stream. Before subscription its identity is unknown. Check CCCD, negotiated MTU, mtu_errors and last_rc if attempts increase without successes. Each frame needs its payload length plus three bytes of ATT overhead.

Power on Sensor and verify LOCAL_XYZW, PRODUCING, NODE_NOTIFY and node_tx. On Main verify node_rx increases, SYNC becomes 1 and paired increases. A current synchronized peer observation may still fall outside the pairing tolerance. Interrupt the Sensor link and verify upper-arm data continues with four zero forearm fields, then verify paired updates resume after reconnection. A missing or stale local sample is printed as unavailable. Compare the 5-second valid_queued, invalid, drops, I2C/parser and timeout counters if the local reading is unavailable. Capture both peer connection intervals and exchange delays if synchronization fails to converge.

[SH-2 protocol reference](https://www.ceva-ip.com/wp-content/uploads/2019/10/SH-2-Reference-Manual.pdf) | [Seeed XIAO hardware and schematic](https://wiki.seeedstudio.com/xiao_esp32c6_getting_started/) | [ESP32-C6 sleep modes](https://docs.espressif.com/projects/esp-idf/en/release-v6.1/esp32c6/api-reference/system/sleep_modes.html)
