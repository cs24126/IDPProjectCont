"""Build and verify one Kinetism profile in the activated ESP-IDF environment."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

root = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("role", choices=("main", "sensor"))
parser.add_argument("--clean", action="store_true", help="Regenerate this profile from its defaults")
args = parser.parse_args()
folder = root / f"build-{args.role}"
config = folder / "sdkconfig"
idf = Path(os.environ["IDF_PATH"]) / "tools" / "idf.py"
cmd = [sys.executable, str(idf), "-B", str(folder), "-D", "IDF_TARGET=esp32c6",
       "-D", f"SDKCONFIG={config}", "-D",
       f"SDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.{args.role}.defaults"]
if args.clean and (folder / "CMakeCache.txt").exists():
    subprocess.run(cmd + ["fullclean"], cwd=root, check=True)
if args.clean:
    config.unlink(missing_ok=True)
subprocess.run(cmd + ["reconfigure", "build"], cwd=root, check=True)
values = json.loads((folder / "config" / "sdkconfig.json").read_text())
expected = {"IMU_DEVICE_ID": int(args.role == "sensor"), "IDF_TARGET": "esp32c6",
            "IMU_RATE_HZ": 25, "PHYSIO_STREAM_INTERVAL_MS": 40, "PHYSIO_FOREARM_DEVICE_ID": 1,
            "PAIR_ERROR_US": 5000, "BT_NIMBLE_ROLE_PERIPHERAL": True, "BT_NIMBLE_GATT_SERVER": True,
            "BT_NIMBLE_ROLE_CENTRAL": args.role == "main", "BT_NIMBLE_ROLE_OBSERVER": args.role == "main",
            "COMPILER_OPTIMIZATION_SIZE": True, "COMPILER_SAVE_RESTORE_LIBCALLS": True,
            "BT_LE_DFT_TX_POWER_LEVEL_DBM_EFF": 20,
            "BT_NIMBLE_LOG_LEVEL_WARNING": True,
            "WEARABLE_POWER_SWITCH": True,
            "LED_COMMON_ANODE": True, "PHYSIO_COMPAT_ENABLE": True, "ESP_CONSOLE_USB_SERIAL_JTAG": True}
for key, value in expected.items():
    if values.get(key) != value:
        sys.exit(f"{key} mismatch. Regenerate with --clean before flashing.")
image = folder / "esp32c6_imu_node.bin"
print(f"Verified V2 {args.role} image: {image} ({image.stat().st_size:,} bytes)")
