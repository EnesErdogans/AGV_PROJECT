#!/usr/bin/env bash
# AGV Mega kodunu (agv_mega, enkoderli v3) Arduino Mega 2560'a yükler — orijinal (16U2, ttyACM) ve klon (CH340, ttyUSB).
#
#   bash ~/agv-pi/tools/arduino-yukle.sh              port otomatik
#   bash ~/agv-pi/tools/arduino-yukle.sh /dev/ttyACM0
#   bash ~/agv-pi/tools/arduino-yukle.sh --elle       otomatik reset çalışmazsa: RESET düğmesiyle yükle
#
# Yüklemeyi engelleyen bilinen sebepleri kendisi düzeltir:
#   • agv servisi portu tutuyor           → servis durdurulur, bitince geri başlar
#   • ModemManager ttyACM'i "modem" sanıp yokluyor (Ubuntu'da orijinal Mega'yı bozar) → durdurulur + kalıcı udev kuralı
#   • brltty CH340'ı kapıyor              → kaldırılır
#   • başka bir program portu açık tutuyor → kapatılır
#   • kullanıcı dialout grubunda değil    → sudo ile yüklenir, gruba eklenir
#   • avrdude / pyserial yok              → kurulur
# 3 deneme yapar (her biri temiz bir DTR reset ile), olmazsa ne yapılacağını Türkçe söyler.
# Ayrıntılı kayıt: /tmp/mega-yukle.log
set -uo pipefail
DIR="$(cd "$(dirname "$0")/.." && pwd)"
SKETCH="$DIR/arduino/agv_mega"
HEX="$SKETCH/agv_mega.hex"
LOG=/tmp/mega-yukle.log
FQBN="arduino:avr:mega:cpu=atmega2560"
export PATH="$HOME/.local/bin:$PATH"
: > "$LOG"

R=$'\e[31m'; G=$'\e[32m'; Y=$'\e[33m'; B=$'\e[1m'; N=$'\e[0m'
say()  { echo "${B}==>${N} $*"; }
ok()   { echo "${G}✔${N} $*"; }
warn() { echo "${Y}!${N} $*"; }
die()  { echo "${R}✘ $*${N}"; echo "   Ayrıntılı kayıt: $LOG  (bu dosyayı Claude'a gönder)"; exit 1; }

ELLE=0; PORT=""
for a in "$@"; do
  case "$a" in
    --elle|--manual) ELLE=1 ;;
    /dev/*) PORT="$a" ;;
    *) warn "bilinmeyen argüman: $a" ;;
  esac
done

SUDO=""; [ "$(id -u)" -ne 0 ] && SUDO="sudo"

# ---------------------------------------------------------------- 0) araçlar
[ -f "$HEX" ] || die "$HEX bulunamadı (agv-pi klasörü eksik gönderilmiş olabilir)"
if ! command -v avrdude >/dev/null; then
  say "avrdude kuruluyor"
  $SUDO apt-get update -qq >>"$LOG" 2>&1; $SUDO apt-get install -y avrdude >>"$LOG" 2>&1 || die "avrdude kurulamadı (internet var mı?)"
fi
if ! python3 -c "import serial" 2>/dev/null; then
  say "python3-serial kuruluyor"
  $SUDO apt-get install -y python3-serial >>"$LOG" 2>&1 || warn "python3-serial kurulamadı (doğrulama adımı atlanır)"
fi
echo "avrdude: $(avrdude -? 2>&1 | grep -i version | head -1)" >>"$LOG"

# ---------------------------------------------------------------- 1) port
usb_info() {   # <tty> → "vid:pid ürün"
  local p; p=$(readlink -f "$1")
  udevadm info -q property -n "$p" 2>/dev/null | awk -F= '/^ID_VENDOR_ID=/{v=$2}/^ID_MODEL_ID=/{m=$2}/^ID_MODEL=/{n=$2}END{print v":"m" "n}'
}
is_lidar() {   # CP210x = RPLIDAR, asla dokunma
  local p; p=$(readlink -f "$1")
  [ -e /dev/rover-lidar ] && [ "$(readlink -f /dev/rover-lidar)" = "$p" ] && return 0
  usb_info "$1" | grep -qi "^10c4:" && return 0
  return 1
}
pick_port() {
  local c best=""
  for c in /dev/rover-arduino /dev/serial/by-id/*rduino* /dev/ttyACM* /dev/ttyUSB*; do
    [ -e "$c" ] || continue
    is_lidar "$c" && continue
    case "$(usb_info "$c")" in
      2341:*|2a03:*|1a86:*) echo "$c"; return 0 ;;     # Arduino orijinal / Arduino.org / CH340 klon
    esac
    [ -z "$best" ] && best="$c"
  done
  [ -n "$best" ] && { echo "$best"; return 0; }
  return 1
}
say "Seri portlar:"
for c in /dev/ttyACM* /dev/ttyUSB*; do [ -e "$c" ] && echo "     $c  →  $(usb_info "$c")"; done | tee -a "$LOG"
[ -z "$PORT" ] && PORT=$(pick_port || true)
if [ -z "$PORT" ]; then
  echo "   lsusb:"; lsusb | sed 's/^/     /'
  die "Arduino Mega bulunamadı. USB kablosu VERİ kablosu mu (sadece şarj kablosu olmasın)? Başka bir USB girişi dene."
fi
REAL=$(readlink -f "$PORT")
case "$REAL" in
  /dev/ttyACM*|/dev/ttyUSB*|/dev/ttyAMA*|/dev/ttyS*) ;;
  *) [ "${AGV_YUKLE_TEST:-0}" = 1 ] || die "$PORT seri port değil" ;;
esac
ok "Mega portu: $PORT ($REAL, $(usb_info "$PORT"))"

# ---------------------------------------------------------------- 2) portu serbest bırak
WAS_ACTIVE=0
if systemctl is-active --quiet agv 2>/dev/null; then
  WAS_ACTIVE=1; say "agv servisi durduruluyor (bitince geri açılacak)"; $SUDO systemctl stop agv
fi
MM_WAS=0
if systemctl is-active --quiet ModemManager 2>/dev/null; then
  MM_WAS=1; say "ModemManager geçici olarak durduruluyor (ttyACM'i yokluyordu)"; $SUDO systemctl stop ModemManager
fi
cleanup() {
  [ $MM_WAS = 1 ] && $SUDO systemctl start ModemManager 2>/dev/null
  if [ $WAS_ACTIVE = 1 ]; then echo "==> agv servisi yeniden başlatılıyor"; $SUDO systemctl start agv; fi
}
trap cleanup EXIT

# ModemManager / brltty Arduino'ya bir daha dokunmasın (kalıcı)
RULE=/etc/udev/rules.d/99-rover.rules
if [ -f "$DIR/tools/99-rover.rules" ] && ! cmp -s "$DIR/tools/99-rover.rules" "$RULE" 2>/dev/null; then
  say "udev kuralı kuruluyor (/dev/rover-arduino, ModemManager hariç tutma)"
  $SUDO cp "$DIR/tools/99-rover.rules" "$RULE" && $SUDO udevadm control --reload && $SUDO udevadm trigger --subsystem-match=tty
  sleep 1
fi
if dpkg -s brltty >/dev/null 2>&1; then
  say "brltty kaldırılıyor (CH340 portunu kapıyordu)"; $SUDO apt-get remove -y brltty >>"$LOG" 2>&1
fi

if [ "${AGV_YUKLE_TEST:-0}" != 1 ] && command -v fuser >/dev/null && fuser "$REAL" >/dev/null 2>&1; then
  warn "Portu tutan program var: $(fuser -v "$REAL" 2>&1 | tail -n +2 | awk '{print $NF}' | tr '\n' ' ') → kapatılıyor"
  $SUDO fuser -k "$REAL" >>"$LOG" 2>&1; sleep 1
fi

AVR="avrdude"
if [ ! -w "$REAL" ]; then
  warn "$USER kullanıcısının porta yazma izni yok → sudo ile yüklenecek; dialout grubuna ekleniyor (sonraki oturumda geçerli)"
  $SUDO usermod -aG dialout "$USER" 2>/dev/null
  AVR="$SUDO avrdude"
fi
sleep 1

# ---------------------------------------------------------------- 3) yükle
dtr_reset() {   # bootloader'ı taze başlat: DTR'yi düşür/kaldır
  python3 - "$REAL" <<'EOF' 2>>"$LOG" || true
import sys, time
try:
    import serial
    s = serial.Serial(sys.argv[1], 115200); s.dtr = False; time.sleep(0.25); s.dtr = True; s.close()
except Exception as e:
    print("dtr reset:", e)
EOF
}
hint() {
  if   grep -qiE "permission denied" "$LOG"; then echo "   → İzin hatası: 'sudo usermod -aG dialout $USER' sonrası Pi'yi yeniden başlat."
  elif grep -qiE "busy|resource" "$LOG"; then echo "   → Port meşgul: başka program açık. 'sudo fuser -v $REAL' ile bak."
  elif grep -qiE "not in sync|timeout|stk500v2_ReceiveMessage|getsync" "$LOG"; then
       echo "   → Bootloader cevap vermiyor: kart USB'den resetlenmiyor ya da kablo/port sorunlu."
  elif grep -qiE "signature|Expected signature" "$LOG"; then echo "   → Bu kart ATmega2560 değil (Mega değil mi? Uno/Nano bağlı olabilir)."
  elif grep -qiE "verification error|mismatch" "$LOG"; then echo "   → Yazma doğrulanamadı: USB kablosunu kısa/kaliteli olanla değiştir."
  fi
}
run_avr() {   # <programcı>
  echo "---- avrdude -c $1 ----" >>"$LOG"
  $AVR -p atmega2560 -c "$1" -P "$REAL" -b 115200 -D -U "flash:w:$HEX:i" >>"$LOG" 2>&1
}

UPLOADED=0
if command -v arduino-cli >/dev/null && arduino-cli core list 2>/dev/null | grep -q "^arduino:avr"; then
  say "arduino-cli ile kaynaktan derleniyor"
  if arduino-cli compile --fqbn "$FQBN" "$SKETCH" >>"$LOG" 2>&1 && arduino-cli upload -p "$REAL" --fqbn "$FQBN" "$SKETCH" >>"$LOG" 2>&1; then
    UPLOADED=1
  else
    warn "arduino-cli olmadı, hazır hex ile denenecek"
  fi
fi

if [ $UPLOADED = 0 ] && [ $ELLE = 0 ]; then
  for i in 1 2 3; do
    say "Yükleniyor ($i/3): $(basename "$HEX") → $REAL"
    dtr_reset; sleep 0.1
    if run_avr wiring || run_avr stk500v2; then UPLOADED=1; break; fi
    warn "Deneme $i olmadı."; hint; sleep 2
  done
fi

if [ $UPLOADED = 0 ]; then
  echo
  echo "${B}Elle reset ile deneyelim:${N}"
  echo "  1) Mega'nın üstündeki RESET düğmesine ${B}basılı tut${N}."
  echo "  2) Enter'a bas ve ${B}hemen${N} (yarım saniye içinde) RESET'i bırak."
  for i in 1 2; do
    read -r -p "  Hazır olunca Enter ($i/2)… " _ </dev/tty || true
    if run_avr wiring; then UPLOADED=1; break; fi
    warn "Olmadı."; hint
  done
fi

if [ $UPLOADED = 0 ]; then
  echo; tail -n 15 "$LOG" | sed 's/^/   | /'
  echo
  echo "   Kontrol listesi:"
  echo "   • Mega'yı Pi'den söküp başka USB girişine tak (mavi USB3 yerine siyah USB2 dene)."
  echo "   • USB kablosunu değiştir (birçok kablo sadece şarj içindir)."
  echo "   • Mega'nın 'L' LED'i taktığında 3 kez hızlı yanıp sönüyor mu? Sönmüyorsa bootloader bozuk olabilir."
  echo "   • Pin 0/1'e (RX0/TX0) kablo takılıysa yükleme sırasında çıkar."
  die "Mega'ya kod yüklenemedi."
fi
ok "Kod yüklendi."

# ---------------------------------------------------------------- 4) doğrula
sleep 2
python3 - "$REAL" <<'EOF'
import sys, time
try:
    import serial
except Exception:
    print("! pyserial yok, doğrulama atlandı"); sys.exit(0)
try:
    s = serial.Serial(sys.argv[1], 115200, timeout=0.2)
except Exception as e:
    print("\u2718 Doğrulama için port açılamadı:", e); sys.exit(1)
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
    print("✔ Mega AGV koduyla (v3) çalışıyor, enkoder mesajları geliyor.")
    sys.exit(0)
if ident:
    print("✔ Mega AGV kodunu çalıştırıyor (" + ident + ") ama enkoder mesajı gelmedi — enkoder kablolarını kontrol et.")
    sys.exit(0)
print("✘ Yükleme bitti ama Mega cevap vermedi. Bu çıktıyı Claude'a gönder.")
sys.exit(1)
EOF
RC=$?
[ $RC = 0 ] && sha256sum "$HEX" | cut -d' ' -f1 > "$HOME/.agv-mega-hex.sha"
exit $RC
