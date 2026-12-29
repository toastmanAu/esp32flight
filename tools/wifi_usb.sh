#!/bin/bash
# Set the Wi-Fi network over USB, for boards whose touch screen cannot be
# used for it. Usage: tools/wifi_usb.sh [port]   (ESP-IDF environment loaded)
# Rewrites the settings partition: other settings go back to defaults.
set -euo pipefail
port=${1:-/dev/ttyACM0}
: "${IDF_PATH:?load the ESP-IDF environment first (. export.sh)}"
umask 077
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
read -rp "Wi-Fi name (2.4 GHz): " SSID
read -rsp "Password (hidden): " PASS; echo
[ -n "$SSID" ] || { echo "no name given"; exit 1; }
export SSID PASS
python - "$tmp/nvs.csv" <<'PY'
import csv, os, sys
with open(sys.argv[1], "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["key", "type", "encoding", "value"])
    w.writerow(["canflight", "namespace", "", ""])
    w.writerow(["ssid", "data", "string", os.environ["SSID"]])
    w.writerow(["pass", "data", "string", os.environ["PASS"]])
PY
python "$IDF_PATH/components/nvs_flash/nvs_partition_generator/nvs_partition_gen.py" \
    generate "$tmp/nvs.csv" "$tmp/nvs.bin" 0x6000 >/dev/null
[ -n "${DRY_RUN:-}" ] && { cp "$tmp/nvs.bin" "$DRY_RUN"; echo "dry run"; exit 0; }
python -m esptool --chip esp32s3 -p "$port" write_flash 0x9000 "$tmp/nvs.bin" | tail -4
echo "Done. The board restarts and joins \"$SSID\"."
