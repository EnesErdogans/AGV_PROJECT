#!/usr/bin/env bash
# Rover Wi-Fi erişim noktası (hotspot) — NetworkManager ile.
#
#   bash tools/hotspot.sh kur <SSID> <şifre>   → otomatik mod: açılışta 45 sn içinde bir Wi-Fi'a
#                                                bağlanamazsa hotspot açılır
#   bash tools/hotspot.sh ac                    → hotspot'u hemen aç (sahada)
#   bash tools/hotspot.sh kapat                 → hotspot'u kapat, bilinen Wi-Fi'a dön
#   bash tools/hotspot.sh sadece-hotspot        → her açılışta hep hotspot (ev Wi-Fi'ı denenmez)
#   bash tools/hotspot.sh otomatik              → sadece-hotspot'u geri al
#   bash tools/hotspot.sh durum                 → şu an hangi ağdayım
#
# Hotspot açıkken arayüz:  http://10.42.0.1:8080
# DİKKAT: Bu komutları Wi-Fi üzerinden SSH ile değil, Pi'nin kendi ekranında ya da
# kabloyla bağlıyken çalıştır; ağ değişince SSH bağlantısı kopar.
set -e
CON=rover-ap

case "${1:-}" in
  kur)
    SSID="${2:-}"; PASS="${3:-}"
    if [ -z "$SSID" ] || [ ${#PASS} -lt 8 ]; then
      echo "Kullanım: bash tools/hotspot.sh kur <SSID> <şifre (en az 8 karakter)>"; exit 1
    fi
    sudo nmcli connection delete "$CON" 2>/dev/null || true
    sudo nmcli connection add type wifi ifname wlan0 con-name "$CON" ssid "$SSID" \
      802-11-wireless.mode ap 802-11-wireless.band bg 802-11-wireless.channel 6 \
      802-11-wireless.powersave 2 \
      ipv4.method shared ipv4.addresses 10.42.0.1/24 ipv6.method disabled \
      wifi-sec.key-mgmt wpa-psk wifi-sec.psk "$PASS" \
      wifi-sec.proto rsn wifi-sec.pairwise ccmp wifi-sec.group ccmp wifi-sec.pmf disable \
      connection.autoconnect no
    # Yedek: AP profili NetworkManager için her zaman "uygun" sayıldığından autoconnect ile
    # yedek yapılamaz (ev Wi-Fi'ı bir an kopunca AP'ye geçip orada kalırdı). Bunun yerine
    # açılışta 45 sn bekleyen küçük bir servis: o ana kadar bağlanılmadıysa hotspot'u açar.
    sudo tee /etc/systemd/system/rover-wifi-yedek.service >/dev/null <<'UNIT'
[Unit]
Description=Rover: Wi-Fi yoksa hotspot ac
After=NetworkManager.service
Wants=NetworkManager.service

[Service]
Type=simple
ExecStart=/bin/sh -c 'sleep 45; nmcli -t -f STATE general | grep -q "^connected" || nmcli connection up rover-ap'

[Install]
WantedBy=multi-user.target
UNIT
    sudo systemctl daemon-reload
    sudo systemctl enable rover-wifi-yedek.service
    # bilinen Wi-Fi ağlarında güç tasarrufunu kapat (görüntü gecikmesini azaltır)
    nmcli -t -f NAME,TYPE connection show | while IFS=: read -r n t; do   # boşluklu adlar da çalışır
      n="${n//\\:/:}"
      [ "$t" = "802-11-wireless" ] && [ "$n" != "$CON" ] && sudo nmcli connection modify "$n" 802-11-wireless.powersave 2 || true
    done
    echo "Kuruldu. Pi açılışta bildiği Wi-Fi'a bağlanmayı dener; 45 sn içinde olmazsa \"$SSID\" ağını açar."
    echo "Sahada:  telefonu \"$SSID\" ağına bağla → http://10.42.0.1:8080"
    ;;
  ac)
    sudo nmcli connection up "$CON" && echo "Hotspot açık → http://10.42.0.1:8080" ;;
  kapat)
    sudo nmcli connection down "$CON" || true
    sudo nmcli device wifi rescan 2>/dev/null || true
    sleep 3; nmcli -t -f GENERAL.CONNECTION device show wlan0 ;;
  sadece-hotspot)
    sudo nmcli connection modify "$CON" connection.autoconnect yes connection.autoconnect-priority 100
    echo "Artık her açılışta hotspot açılır. Geri almak için: bash tools/hotspot.sh otomatik" ;;
  otomatik)
    sudo nmcli connection modify "$CON" connection.autoconnect no
    echo "Otomatik moda dönüldü: Wi-Fi bulunamazsa 45 sn sonra hotspot açılır." ;;
  durum)
    echo "Bağlantı: $(nmcli -t -f GENERAL.CONNECTION device show wlan0 | cut -d: -f2)"
    echo "IP:       $(hostname -I)"
    ;;
  *)
    sed -n '2,14p' "$0" ;;
esac
