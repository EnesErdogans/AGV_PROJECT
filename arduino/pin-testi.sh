#!/usr/bin/env bash
# Pin testini Pi üzerinden Mega'ya yükler ve Seri Monitörü SSH penceresinde açar.
# Bitince (Ctrl+]) AGV kodunu (agv_mega.ino) Mega'ya GERİ yükler ve servisi başlatır.
#   bash tools/pin-testi.sh
# ⚠ TEKERLER HAVADA, ACİL STOP ELİNİN ALTINDA.
set -euo pipefail
DIR="$(cd "$(dirname "$0")/.." && pwd)"
FQBN="arduino:avr:mega:cpu=atmega2560"
export PATH="$HOME/.local/bin:$PATH"

# arduino-cli + AVR çekirdeği (ilk seferde ~150 MB indirir)
if ! command -v arduino-cli >/dev/null; then
  echo "==> arduino-cli kuruluyor"
  mkdir -p "$HOME/.local/bin"
  curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh | BINDIR="$HOME/.local/bin" sh
fi
if ! arduino-cli core list 2>/dev/null | grep -q "^arduino:avr"; then
  echo "==> Arduino AVR çekirdeği indiriliyor (bir kereye mahsus)"
  arduino-cli core update-index
  arduino-cli core install arduino:avr
fi

PORT=""
for p in /dev/rover-arduino /dev/serial/by-id/*rduino* /dev/ttyACM* /dev/ttyUSB*; do
  [ -z "$PORT" ] && [ -e "$p" ] && PORT="$p"
done
[ -z "$PORT" ] && { echo "!! Arduino bulunamadı. Mega'nın USB'si Pi'ye takılı mı?"; exit 1; }
echo "==> Port: $PORT"

sudo systemctl stop agv 2>/dev/null || true

geri_yukle() {
  echo
  echo "==> AGV kodu (agv_mega.ino) Mega'ya geri yükleniyor"
  arduino-cli compile --fqbn "$FQBN" "$DIR/arduino/agv_mega" >/dev/null
  arduino-cli upload -p "$PORT" --fqbn "$FQBN" "$DIR/arduino/agv_mega" \
    && echo "==> Geri yüklendi." || echo "!! Geri yükleme başarısız: bash tools/arduino-yukle.sh çalıştır"
  sudo systemctl start agv
  echo "==> agv servisi başlatıldı."
}
trap geri_yukle EXIT

echo "==> Pin testi derleniyor ve yükleniyor"
arduino-cli compile --fqbn "$FQBN" "$DIR/arduino/pin_testi"
arduino-cli upload -p "$PORT" --fqbn "$FQBN" "$DIR/arduino/pin_testi"
sleep 1

cat <<'TXT'

=====================================================================
 SERİ MONİTÖR AÇILIYOR
   Enter      → sonraki adım (motor 3 sn döner, sonra durur)
   r + Enter  → aynı adımı tekrarla      b + Enter → bir önceki adım
   p120+Enter → PWM'i 120 yap            0 + Enter → başa dön
   ÇIKIŞ: Ctrl + ]   (çıkınca AGV kodu otomatik geri yüklenir)
 Yazdığın harfler ekranda görünmeyebilir, normal.
=====================================================================
TXT
read -p "Tekerler havada, acil stop hazır mı? Enter ile başla (iptal: Ctrl+C) " _
python3 -m serial.tools.miniterm --eol LF --raw --exit-char 29 "$PORT" 115200 || true
