#!/bin/zsh
set -eu

dashboard_dir=${0:A:h}
balancebot_dir=${dashboard_dir:h}
py="$HOME/miniconda3/envs/py313/bin/python"
flasher="${py:h}/esptool"
arduino='/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli'
build="$dashboard_dir/.firmware-build"
firmware="$build/MiniP5Lqr.ino.bin"
sketch="$balancebot_dir/05 - Firmware/MiniP5Lqr"
dashboard='http://127.0.0.1:8765'

read -r 'ready?Keep the motor battery OFF and connect the Nano by USB. Press Return when ready. '
ports=(/dev/cu.usbmodem*(N))
if (( ${#ports[@]} != 1 )); then
  print -u2 'Connect exactly one USB serial device before installing.'
  exit 1
fi
port=${ports[1]}
if [[ ! -f "$firmware" ]] || [[ -n "$(find "$sketch" -type f -newer "$firmware" -print -quit)" ]]; then
  "$arduino" compile --fqbn espressif:esp32:nano_nora:PinNumbers=byGPIONumber,USBMode=hwcdc,PartitionScheme=spiffs \
    --build-path "$build" "$sketch"
fi

action() {
  curl -fsS -H "Origin: $dashboard" -H 'Content-Type: application/json' -d "$1" "$dashboard/api/control" >/dev/null
}
dashboard_running=0
if curl -fsS --max-time 1 "$dashboard/api/state" >/dev/null 2>&1; then
  action '{"action":"disconnect"}'
  dashboard_running=1
  trap 'action "{\"action\":\"connect\"}"' EXIT
fi
for attempt in {1..12}; do
  if ! lsof "$port" >/dev/null; then break; fi
  sleep .25
done

"$flasher" --chip esp32s3 --port "$port" --before usb-reset --after watchdog-reset write-flash 0x10000 "$firmware"
for attempt in {1..20}; do
  if [[ -c "$port" ]]; then break; fi
  sleep .25
done
sleep 1
"$py" -B "$balancebot_dir/03 - Bench Tests/Balance Tuning/mini_p5_usb.py" --port "$port" --verify
if (( dashboard_running )); then
  action '{"action":"connect"}'
  trap - EXIT
fi
print 'Update verified. Open the dashboard and choose Connection → Show pairing PIN before unplugging USB.'
open "$dashboard_dir/Open BalanceBot Dashboard.command"
