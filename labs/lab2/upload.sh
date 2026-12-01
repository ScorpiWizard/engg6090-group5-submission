#!/bin/zsh
# Upload one Lab 2 sketch to the Arduino.
# Usage: ./upload.sh <sketch> [mega|uno]
#   sketch: task1 | encoder | openloop | task2  (or the folder name)
# Board is auto-detected for genuine boards; otherwise defaults to mega.
set -e
cd "${0:A:h}"

case "$1" in
  task1|task1_ultrasonic)        S=task1_ultrasonic ;;
  encoder|encoder_check)         S=encoder_check ;;
  openloop|motor_open_loop)      S=motor_open_loop ;;
  task2|task2_speed_control)     S=task2_speed_control ;;
  *) echo "Usage: ./upload.sh task1|encoder|openloop|task2 [mega|uno]"; exit 1 ;;
esac

LIST=$(arduino-cli board list)
PORT=$(echo "$LIST" | awk '/usbmodem|usbserial|wchusbserial/ {print $1; exit}')
[[ -z "$PORT" ]] && { echo "No Arduino found. Check the USB cable."; exit 2; }

if [[ -n "$2" ]]; then FQBN="arduino:avr:$2"
else
  FQBN=$(echo "$LIST" | awk -v p="$PORT" '$1==p {for(i=1;i<=NF;i++) if($i ~ /^arduino:avr:/) print $i}')
  [[ -z "$FQBN" ]] && FQBN="arduino:avr:mega"
fi

if lsof "$PORT" >/dev/null 2>&1; then
  echo "Port is busy. Close Serial Monitor (or any other program using the port), then rerun."
  exit 3
fi

echo "Uploading $S to $FQBN on $PORT ..."
arduino-cli compile --fqbn "$FQBN" --upload --port "$PORT" "$S"
echo "Done. Open Serial Monitor at the baud rate the sketch uses."
