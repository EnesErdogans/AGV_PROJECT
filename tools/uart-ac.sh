#!/usr/bin/env bash
# Pi'nin GPIO seri portunu (pin 8 TX / pin 10 RX → /dev/serial0) Arduino için açar.
# Seri konsolu kapatır (yoksa Linux bu porta login ekranı basar ve Arduino'yu boğar).
# Çalıştırdıktan sonra: sudo reboot
set -e
sudo raspi-config nonint do_serial_cons 1   # seri konsol: KAPALI
sudo raspi-config nonint do_serial_hw 0     # seri donanım: AÇIK
echo "Tamam. 'sudo reboot' yap; açılınca 'ls -l /dev/serial0' çıktısı görünmeli."
