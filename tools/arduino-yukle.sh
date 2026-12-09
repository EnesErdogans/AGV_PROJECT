#!/usr/bin/env bash
# AGV Mega kodunu (agv_mega.ino, enkoderli v3) Arduino Mega'ya yükler.
#   bash tools/arduino-yukle.sh             (port otomatik bulunur)
#   bash tools/arduino-yukle.sh /dev/ttyUSB0
#
# Yol 1: arduino-cli kuruluysa kaynak koddan derleyip yükler (Arduino'nun resmi derleyicisi).
# Yol 2: değilse projeyle gelen hazır agv_mega.hex dosyasını avrdude ile yükler (internet gerekmez).
# Sonunda Mega'nın "AGV_MEGA,3" dediği doğrulanır.
set -euo pipefail
DIR="$(cd "$(dirname "$0")/.." && pwd)"
SKETCH="$DIR/arduino/agv_mega"
HEX="$SKETCH/agv_mega.hex"
FQBN="arduino:avr:mega:cpu=atmega2560"
export PATH="$HOME/.local/bin:$PATH"

# ---- 1) port: LiDAR'ı (CP210x) asla seçme
LIDAR_REAL=""
[ -e /dev/rover-lidar ] && LIDAR_REAL=$(readlink -f /dev/rover-lidar)
pick_port() {
  local c real
  for c in /dev/rover-arduino /dev/serial/by-id/*rduino* /dev/serial/by-id/*1a86* /dev/serial/by-id/*CH34* \
           /dev/serial/by-id/*wch* /dev/ttyACM* /dev/ttyUSB*; do
    [ -e "$c" ] || continue
    case "$c" in *cp210*|*CP210*|*Silicon_Labs*) continue;; esac
    real=$(readlink -f "$c")
    [ -n "$LIDAR_REAL" ] && [ "$real" = "$LIDAR_REAL" ] && continue
    for id in /dev/serial/by-id/*; do      # by-id adı CP210x olan gerçek cihazı da atla
      [ -e "$id" ] || continue
      case "$id" in *cp210*|*CP210*|*Silicon_Labs*) [ "$(readlink -f "$id")" = "$real" ] && continue 2;; esac
    done
    echo "$c"; return 0
  done
  return 1
}
PORT="${1:-}"
[ -z "$PORT" ] && PORT=$(pick_port || true)
if [ -z "$PORT" ]; then
  echo "!! Arduino Mega bulunamadı. USB kablosunu kontrol et. Görünen seri portlar:"
  ls -l /dev/serial/by-id/ 2>/dev/null || ls /dev/ttyACM* /dev/ttyUSB* 2>/dev/null || echo "   (hiç yok)"
  exit 1
fi
echo "==> Mega portu: $PORT ($(readlink -f "$PORT"))"

# ---- 2) agv servisi portu bıraksın; bitince geri başlat
WAS_ACTIVE=0
if systemctl is-active --quiet agv 2>/dev/null || systemctl is-enabled --quiet agv 2>/dev/null; then
  WAS_ACTIVE=1; sudo systemctl stop agv
fi
trap '[ $WAS_ACTIVE = 1 ] && sudo systemctl start agv' EXIT
sleep 1

# ---- 3) yükle
UPLOADED=0
if command -v arduino-cli >/dev/null && arduino-cli core list 2>/dev/null | grep -q "^arduino:avr"; then
  echo "==> arduino-cli ile kaynaktan derleniyor"
  if arduino-cli compile --fqbn "$FQBN" "$SKETCH" && arduino-cli upload -p "$PORT" --fqbn "$FQBN" "$SKETCH"; then
    UPLOADED=1
  else
    echo "!! arduino-cli başarısız, hazır hex ile denenecek"
  fi
fi
if [ "$UPLOADED" = 0 ]; then
  [ -f "$HEX" ] || { echo "!! $HEX yok"; exit 1; }
  if ! command -v avrdude >/dev/null; then
    echo "==> avrdude kuruluyor"
    sudo apt-get install -y avrdude >/dev/null
  fi
  echo "==> Hazır hex avrdude ile yükleniyor ($(basename "$HEX"))"
  avrdude -p atmega2560 -c wiring -P "$PORT" -b 115200 -D -U "flash:w:$HEX:i"
  UPLOADED=1
fi
echo "==> Yüklendi."

# ---- 4) doğrula: Mega enkoderli AGV kodunu (v3) söylüyor mu?
sleep 2
set +e
python3 - "$PORT" <<'EOF'
import sys, time, serial
s = serial.Serial(sys.argv[1], 115200, timeout=0.2)
time.sleep(2.5)                      # port açılınca Mega resetlenir, bootloader'ı bekle
s.write(b"$Q*51\n")
t = time.time(); ident = ""; enc = False
while time.time() - t < 4:
    l = s.readline().decode(errors="ignore").strip()
    if l.startswith("$H,AGV_MEGA"):
        ident = l.split("*")[0]
    if l.startswith("$C,"):
        enc = True
    if ident and enc:
        break
if ident.startswith("$H,AGV_MEGA,3") and enc:
    print("✔ Mega enkoderli AGV koduyla (v3) çalışıyor, enkoder mesajları geliyor.")
    sys.exit(0)
print("✘ Beklenen cevap gelmedi. Kimlik:", ident or "yok", "· enkoder mesajı:", "var" if enc else "yok")
print("  Bu çıktıyı Claude'a gönder.")
sys.exit(1)
EOF
RC=$?
set -e
if [ $RC = 0 ] && [ -f "$HEX" ]; then sha256sum "$HEX" | cut -d' ' -f1 > "$HOME/.agv-mega-hex.sha"; fi
exit $RC
