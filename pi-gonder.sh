#!/usr/bin/env bash
# AGV kodunu Linux / macOS / WSL / Git Bash'ten Raspberry Pi'ye gönderir (SSH).
#   bash pi-gonder.sh                     kodu gönder + servisi yeniden başlat
#   bash pi-gonder.sh --kur               ilk sefer: install.sh de çalışsın
#   bash pi-gonder.sh --arduino           Mega kodunu her durumda yeniden yükle
#   bash pi-gonder.sh --test              Pi'de testleri de çalıştır
#   bash pi-gonder.sh --anahtar           bir kez: şifresiz SSH anahtarı kur
#   PI=agv@192.168.1.50 bash pi-gonder.sh   agv.local çözülmezse IP ver
set -euo pipefail
PI="${PI:-agv@agv.local}"
SRC="$(cd "$(dirname "$0")" && pwd)"

if [ "${1:-}" = "--anahtar" ]; then
  [ -f ~/.ssh/id_ed25519.pub ] || ssh-keygen -t ed25519 -N "" -f ~/.ssh/id_ed25519
  ssh-copy-id -i ~/.ssh/id_ed25519.pub "$PI"
  echo "✔ Anahtar kuruldu. Artık şifre sorulmayacak."
  exit 0
fi

REMOTE="/tmp/agv-pi_$(date +%Y%m%d_%H%M%S)"
echo "==> Paketlenip gönderiliyor: $SRC → $PI"
tar -czf - --exclude=__pycache__ --exclude=.git --exclude='*.pyc' --exclude=.vscode -C "$SRC" . \
  | ssh "$PI" "rm -rf $REMOTE && mkdir -p $REMOTE && tar -xzf - -C $REMOTE" \
  || { echo "!! Pi'ye ulaşılamadı. Pi açık mı, aynı ağda mısın? PI=agv@<IP> bash pi-gonder.sh"; exit 1; }
ssh -t "$PI" "bash $REMOTE/tools/uzak-guncelle.sh $REMOTE $*"
echo
echo "Arayüz: http://agv.local:8080"
