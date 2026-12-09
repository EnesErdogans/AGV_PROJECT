#!/usr/bin/env bash
# Pi her ağa bağlandığında IP adresini telefonuna bildirim olarak gönderir (ntfy.sh).
#
#   bash tools/ip-bildirimi.sh kur      → kurar, sana özel bir "konu" adı üretir
#   bash tools/ip-bildirimi.sh test     → hemen bir bildirim gönderir
#   bash tools/ip-bildirimi.sh kaldir   → kaldırır
#
# Telefonda: "ntfy" uygulamasını kur (Play Store / App Store) → "+" → kurulumda yazan
# konu adına abone ol. Pi her ağ değiştirdiğinde "Rover çevrimiçi: http://IP:8080" gelir.
# Not: ntfy.sh herkese açık bir servistir; konu adı rastgele ve uzun olduğu için başkası
# tahmin edemez. Gönderilen tek bilgi Pi'nin yerel IP'si ve bağlı olduğu ağın adıdır.
set -e
TOPIC_FILE=/etc/rover-ntfy-topic
HOOK=/etc/NetworkManager/dispatcher.d/90-rover-ip

case "${1:-}" in
  kur)
    if [ ! -s "$TOPIC_FILE" ]; then
      echo "rover-$(hostname)-$(head -c 6 /dev/urandom | od -An -tx1 | tr -d ' \n')" | sudo tee "$TOPIC_FILE" >/dev/null
    fi
    sudo tee "$HOOK" >/dev/null <<'EOF'
#!/bin/sh
# NetworkManager bir arayüzü açtığında (açılışta da) çalışır
IFACE="$1"; ACTION="$2"
case "$ACTION" in up|dhcp4-change) ;; *) exit 0 ;; esac
case "$IFACE" in wlan*|eth*|end*|usb*) ;; *) exit 0 ;; esac
TOPIC=$(cat /etc/rover-ntfy-topic 2>/dev/null) || exit 0
(
  sleep 5
  IP=$(ip -4 -o addr show "$IFACE" | awk '{print $4}' | cut -d/ -f1 | head -n1)
  [ -z "$IP" ] && exit 0
  NET=$(nmcli -t -f GENERAL.CONNECTION device show "$IFACE" 2>/dev/null | cut -d: -f2)
  for i in 1 2 3 4 5 6; do   # internet hemen gelmeyebilir (kurum ağı girişi vb.)
    curl -fsS -m 10 -H "Title: Rover çevrimiçi" -H "Tags: robot" -H "Click: http://$IP:8080" \
      -d "http://$IP:8080   (ağ: $NET, $IFACE)" "https://ntfy.sh/$TOPIC" >/dev/null && exit 0
    sleep 10
  done
) &
exit 0
EOF
    sudo chmod 755 "$HOOK"
    echo "Kuruldu."
    echo "Telefonda ntfy uygulamasında şu konuya abone ol:  $(cat $TOPIC_FILE)"
    ;;
  test)
    [ -s "$TOPIC_FILE" ] || { echo "Önce kur: bash tools/ip-bildirimi.sh kur"; exit 1; }
    IP=$(ip -4 route get 1.1.1.1 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i=="src") print $(i+1)}')
    curl -fsS -H "Title: Rover test" -d "http://$IP:8080" "https://ntfy.sh/$(cat $TOPIC_FILE)" >/dev/null \
      && echo "Gönderildi → konu: $(cat $TOPIC_FILE)" ;;
  kaldir)
    sudo rm -f "$HOOK" "$TOPIC_FILE"; echo "Kaldırıldı." ;;
  *) sed -n '2,11p' "$0" ;;
esac
