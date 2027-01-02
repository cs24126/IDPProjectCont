# Wearable revision 2 (separate ESP-IDF project)

Both V2 roles compile the [shared BLE implementation](../components/ble/ble_network.c) from the parent project. See [mixed hardware setup and diagnostics](../DEVELOPMENT_SETUP.md#mixing-hardware-revisions).

> **FLASHING WARNING:** This directory is firmware **Version 2**. The Original
> firmware / Version 1 is at the repository root. Do not use the root build
> profile or Version 1 binary on a revision 2 board, or vice versa. The board
> pinouts differ. Most critically, **GPIO2 is BNO080 reset on revision 2**;
> the Version 1 build may use GPIO2 for charger status.

Revision 2 keeps the paired ESP32-C6 Main/Sensor BLE design and `Physio_A`
phone-facing service, but targets the wearable revision 2 wiring. Its profiles
select 25 Hz orientation reports, a 40 ms phone notification interval, 80 MHz
CPU, +20 dBm BLE transmit power, common-anode LEDs, and USB Serial/JTAG.

The BLE default increased from +6 dBm to +20 dBm in
[`sdkconfig.main.defaults`](sdkconfig.main.defaults#L7) and
[`sdkconfig.sensor.defaults`](sdkconfig.sensor.defaults#L7).
Use the [clean rebuild instructions](../README.md#ble-transmit-power) from this directory.

For the Original firmware / Version 1, use the repository-root
[`DEVELOPMENT_SETUP.md`](../DEVELOPMENT_SETUP.md). That guide's build commands
and pin information are for Version 1 only; the revision 2 commands are below.

The build helper reports the application size in bytes. See [image size and older build settings](../DEVELOPMENT_SETUP.md#image-size) if a profile needs to be regenerated.

## Revision 2 hardware pinout

| Function | ESP32-C6 GPIO | XIAO header |
|---|---:|---|
| BNO080 SCL (400 kHz I2C) | 18 | D10 |
| BNO080 SDA | 20 | D9 |
| BNO080 INT (active low) | 21 | D3 |
| BNO080 RST (active low) | 2 | D2 |
| Red LED (active low) | 19 | D8 |
| Green LED (active low) | 17 | D7 |
| Battery divider (ADC1 channel 1) | 1 | D1 |
| Maintained power switch (LOW sleeps, HIGH wakes) | 0 | D0 |
| RF switch enable (LOW) | 3 | Onboard |
| Ceramic antenna selection (LOW) | 14 | Onboard |

Both V2 roles drive GPIO3 and GPIO14 low before BLE starts to select the
[XIAO onboard antenna](https://wiki.seeedstudio.com/xiao_esp32c6_getting_started/).
The boot log reports the configured BLE transmit power. During movement,
compare the once-per-second RSSI readings on Main (`link=forearm` and
`link=client`) with Sensor's `link=main`. The client handle identifies the
receiver when more than one client is connected.

If `node_rx` slows and then catches up while `unpaired` increases, check for
late forearm packets. A BLE disconnect has its own log entry with a reason
code. A fresh boot banner or a decreasing uptime indicates a restart.

Before flashing, verify the revision 2 wiring with USB and battery disconnected:

- D3 must reach BNO080 pin 14 (H_INTN); D2 must reach pin 11 (NRST).
- **Isolate D2/GPIO2 from charger STAT.** Firmware drives the reset line high.
- Verify the green LED wire is on D7/GPIO17.
- Both I2C lines require the specified external 2.2 kOhm pull-ups. The driver
  probes addresses 0x4A and 0x4B.
- Blue LED and CS are unconnected; the breakout ADDR strap sets the I2C address.

See the [Seeed XIAO ESP32-C6 pin map](https://wiki.seeedstudio.com/xiao_esp32c6_getting_started/).
Do not flash until the physical board has been confirmed to use this pinout.

## Build, flash and monitor revision 2

Activate ESP-IDF v6.1.1 as described in the environment section of the root
development guide, then run these commands from the `wearable_rev2` directory.
The clean build regenerates that profile's configuration from the checked-in
defaults; it does not touch the Version 1 build directories.

```powershell
python build_profile.py main --clean
python build_profile.py sensor --clean
idf.py -B build-main -p COM_MAIN flash monitor
idf.py -B build-sensor -p COM_SENSOR flash monitor
```

Replace each COM placeholder with the correct board's port. Device ID 0 is the
upper-arm Main; device ID 1 is the forearm Sensor. Exit each monitor with
Ctrl+]. Confirm the reported role and the 40,000 microsecond orientation
interval. Main advertises as `Physio_A`; it looks for `PHYS_N1`.

The monitor also prints local orientation at 20 Hz. Filter for records shaped
like:

```text
IMU20,<sample_time_us>,<sequence>,<qx>,<qy>,<qz>,<qw>
```

Other ESP-IDF diagnostics share the USB Serial/JTAG console. The stream omits
records when the latest IMU sample is stale.

## Power-switch check

Revision 2 enables the D0/GPIO0 switch in both build profiles. At startup, look
for `Power switch monitor active on GPIO 0`. Move SW2 to OFF and confirm the
graceful-shutdown message and BLE disconnect; move it ON and confirm a fresh
boot. The battery still powers the board during deep sleep. Measure standby
current with USB disconnected if runtime is being characterized; no measured
battery-runtime results are included here.
