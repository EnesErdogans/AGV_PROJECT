#!/usr/bin/env bash
# Pi tarafı: pi-gonder.ps1 / pi-gonder.sh tarafından çağrılır. Elle çalıştırman gerekmez.
#   bash uzak-guncelle.sh <yeni_kod_klasoru> [--kur] [--arduino] [--test]
# Yaptıkları: eski ~/agv-pi'yi yedekler → yenisini koyar → (gerekirse) Mega'yı yükler → servisi yeniden başlatır.
set -euo pipefail
SRC="$1"; shift
KUR=0; ARD=0; TEST=0
for a in "$@"; do
  case "$a" in --kur) KUR=1;; --arduino) ARD=1;; --test) TEST=1;; esac
done
DEST="$HOME/agv-pi"
YEDEK="$HOME/agv-yedek/$(date +%Y%m%d_%H%M%S)"
INO="arduino/agv_mega/agv_mega.ino"

[ -f "$SRC/rover/app.py" ] || { echo "!! Gelen paket bozuk ($SRC)"; exit 1; }

# İlk kurulum mu?
[ -d "$DEST" ] || KUR=1

# Mega kodu değişti mi? (değiştiyse kendiliğinden yükle)
if [ -f "$DEST/$INO" ] && ! cmp -s "$DEST/$INO" "$SRC/$INO"; then
  echo "==> Mega kodu (agv_mega.ino) değişmiş → Mega'ya yüklenecek"
  ARD=1
fi
[ -f "$DEST/$INO" ] || ARD=1
# Mega'ya en son yüklenen hex ile bu paketteki aynı mı? (kayıt yoksa Mega hiç güncellenmemiş say)
NEWSHA=$(sha256sum "$SRC/arduino/agv_mega/agv_mega.hex" 2>/dev/null | cut -d' ' -f1 || true)
if [ -n "$NEWSHA" ] && [ "$(cat "$HOME/.agv-mega-hex.sha" 2>/dev/null || true)" != "$NEWSHA" ]; then
  echo "==> Mega'daki kod bu paketle aynı değil (ya da hiç kaydedilmemiş) → Mega'ya yüklenecek"
  ARD=1
fi

if [ -d "$DEST" ]; then
  echo "==> Eski kod yedekleniyor: $YEDEK"
  mkdir -p "$(dirname "$YEDEK")"
  mv "$DEST" "$YEDEK"
  # yalnızca son 5 yedeği tut
  ls -1dt "$HOME"/agv-yedek/*/ 2>/dev/null | tail -n +6 | xargs -r rm -rf
fi
mv "$SRC" "$DEST"
find "$DEST" -name "*.sh" -exec chmod +x {} +
cd "$DEST"

if [ "$TEST" = 1 ]; then
  echo "==> Testler (donanımsız)"
  python3 tests/test_core.py | tail -3
fi

if [ "$KUR" = 1 ]; then
  echo "==> İlk kurulum / yeniden kurulum (install.sh)"
  bash install.sh
fi

if [ "$ARD" = 1 ]; then
  if ls /dev/rover-arduino /dev/ttyACM* /dev/ttyUSB* >/dev/null 2>&1; then
    echo "==> Mega'ya yükleniyor"
    if bash tools/arduino-yukle.sh; then
      [ -n "$NEWSHA" ] && echo "$NEWSHA" > "$HOME/.agv-mega-hex.sha"
    else
      echo "!! Mega yüklenemedi. Pi'de: bash ~/agv-pi/tools/arduino-yukle.sh  (çıktıyı Claude'a gönder)"
    fi
  else
    echo "!! Mega takılı değil, yükleme atlandı. Takınca: bash ~/agv-pi/tools/arduino-yukle.sh"
  fi
fi

echo "==> Servis yeniden başlatılıyor"
sudo systemctl restart agv
sleep 3
if systemctl is-active --quiet agv; then
  echo "✔ agv servisi çalışıyor"
else
  echo "✘ agv servisi çalışmıyor! Son loglar:"
fi
journalctl -u agv -n 15 --no-pager -o cat || true
echo
[ -d "$YEDEK" ] && echo "Geri almak için (Pi'de):  rm -rf ~/agv-pi && mv $YEDEK ~/agv-pi && sudo systemctl restart agv"
exit 0
