#!/usr/bin/env bash
# Donanım testini (BTS7960, V5 pinout, düşük PWM) Mega'ya yükler ve çıktısını gösterir.
# Bitince AGV kodunu geri yüklemek için:
#   bash tools/arduino-yukle.sh
set -euo pipefail
DIR="$(cd "$(dirname "$0")/.." && pwd)"
export PATH="$HOME/.local/bin:$PATH"
FQBN="arduino:avr:mega:cpu=atmega2560"
PORT=""
for p in /dev/rover-arduino /dev/serial/by-id/*rduino* /dev/ttyACM*; do
  [ -z "$PORT" ] && [ -e "$p" ] && PORT="$p"
done
[ -z "$PORT" ] && { echo "!! Arduino bulunamadı"; exit 1; }
command -v arduino-cli >/dev/null || { echo "!! Önce bir kez: bash tools/arduino-yukle.sh"; exit 1; }
sudo systemctl stop agv 2>/dev/null || true
read -p "Tekerler yerden kalktı mı, acil stop hazır mı? Enter (iptal: Ctrl+C) " _
arduino-cli compile --fqbn "$FQBN" "$DIR/arduino/donanim_testi"
arduino-cli upload -p "$PORT" --fqbn "$FQBN" "$DIR/arduino/donanim_testi"
echo "==> Test çalışıyor (yaklaşık 30 sn). Her adımda tekerleri izle."
python3 - "$PORT" <<'PY'
import sys, time, serial
s = serial.Serial(sys.argv[1], 115200, timeout=0.5)
t = time.time()
while time.time() - t < 40:
    l = s.readline().decode(errors="ignore").rstrip()
    if l: print(l, flush=True)
    if "TEST BITTI" in l: break
PY
echo
echo "AGV koduna dönmek için:  bash ~/agv-pi/tools/arduino-yukle.sh && sudo systemctl start agv"
