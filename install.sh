#!/usr/bin/env bash
# BÜYÜK AGV kurulumu — Ubuntu (22.04 / 24.04, ROS 2 Humble / Jazzy) ya da Raspberry Pi OS, 64-bit
#   cd ~/agv-pi && bash install.sh
# Yaptıkları: paketler · BreezySLAM (projeyle birlikte gelir, internet gerekmez) · I2C ·
#             izinler · udev · 'agv' servisi · ROS varsa slam_toolbox + 'agv-slam' servisi
set -euo pipefail
DIR="$(cd "$(dirname "$0")" && pwd)"
case "$DIR" in *" "*) echo "!! Klasör yolunda boşluk var: $DIR"; echo "   Klasörü boşluksuz bir adla (ör. ~/agv-pi) taşı ve tekrar çalıştır."; exit 1;; esac
USER_NAME="${SUDO_USER:-${USER:-$(id -un)}}"
. /etc/os-release 2>/dev/null || true
echo "==> Sistem: ${PRETTY_NAME:-bilinmiyor}"

apt_try() {   # paket yoksa kurulumu durdurma (Ubuntu'da Pi OS'a özel paketler yok)
  for p in "$@"; do sudo apt-get install -y --no-install-recommends "$p" >/dev/null 2>&1 \
    && echo "   ✔ $p" || echo "   – $p kurulamadı (bu sistemde yok, atlanıyor)"; done
}
pip_install() {   # Ubuntu 24.04 / Pi OS Bookworm: --break-system-packages gerekir; 22.04'te bu seçenek yok
  sudo pip3 install --break-system-packages "$@" 2>/dev/null || sudo pip3 install "$@"
}

echo "==> Temel paketler"
sudo apt-get update
sudo apt-get install -y --no-install-recommends python3-aiohttp python3-yaml python3-serial python3-evdev \
     python3-numpy python3-pip python3-dev build-essential i2c-tools git curl
echo "==> İsteğe bağlı paketler"
apt_try avrdude python3-smbus2 python3-smbus python3-picamera2 python3-opencv imx500-all
python3 -c "import smbus2" 2>/dev/null || python3 -c "import smbus" 2>/dev/null || pip_install smbus2

echo "==> BreezySLAM (web arayüzündeki SLAM haritası) derleniyor"
if python3 -c "import breezyslam" 2>/dev/null; then
  echo "   ✔ zaten kurulu"
else
  TMP=$(mktemp -d)
  cp -r "$DIR/vendor/BreezySLAM/python" "$DIR/vendor/BreezySLAM/c" "$TMP/"
  (cd "$TMP/python" && pip_install .) && echo "   ✔ BreezySLAM kuruldu" || echo "!! BreezySLAM kurulamadı (harita yalnızca anlık nokta gösterir)"
  rm -rf "$TMP"
fi

echo "==> I2C (IMU: pin 3 SDA, pin 5 SCL)"
if command -v raspi-config >/dev/null; then
  sudo raspi-config nonint do_i2c 0 || true
fi
for CFGTXT in /boot/firmware/config.txt /boot/config.txt; do
  if [ -f "$CFGTXT" ]; then
    if ! grep -q "^dtparam=i2c_arm=on" "$CFGTXT"; then
      echo "dtparam=i2c_arm=on" | sudo tee -a "$CFGTXT" >/dev/null
      echo "   I2C $CFGTXT içinde açıldı — bir kez 'sudo reboot' gerekir"
    else
      echo "   ✔ I2C açık ($CFGTXT)"
    fi
    break
  fi
done
echo "i2c-dev" | sudo tee /etc/modules-load.d/agv-i2c.conf >/dev/null
sudo modprobe i2c-dev 2>/dev/null || true

echo "==> Kullanıcı izinleri ($USER_NAME → input, dialout, video, i2c)"
getent group i2c >/dev/null || sudo groupadd i2c
sudo usermod -aG input,dialout,video,i2c "$USER_NAME"
# Ubuntu'da /dev/i2c-* bazen yalnızca root'a açık: i2c grubuna ver
echo 'KERNEL=="i2c-[0-9]*", GROUP="i2c", MODE="0660"' | sudo tee /etc/udev/rules.d/98-agv-i2c.rules >/dev/null

echo "==> udev kuralları (/dev/rover-arduino, /dev/rover-lidar)"
sudo cp "$DIR/tools/99-rover.rules" /etc/udev/rules.d/99-rover.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
# Ubuntu: brltty, CH340/CP210x USB-seri cihazları "braille ekranı" sanıp kapar → LiDAR/Mega görünmez
if dpkg -l brltty >/dev/null 2>&1; then
  echo "==> brltty kaldırılıyor (USB-seri cihazları kapıyordu)"
  sudo apt-get remove -y brltty >/dev/null 2>&1 || true
fi

# ---- ROS 2 -------------------------------------------------------------
ROS_SETUP=$(ls /opt/ros/*/setup.bash 2>/dev/null | head -n1 || true)
if [ -n "$ROS_SETUP" ]; then
  ROS_DISTRO_NAME=$(basename "$(dirname "$ROS_SETUP")")
  echo "==> ROS 2 bulundu: $ROS_DISTRO_NAME → slam_toolbox, robot_state_publisher, map_server"
  apt_try "ros-$ROS_DISTRO_NAME-slam-toolbox" "ros-$ROS_DISTRO_NAME-robot-state-publisher" \
          "ros-$ROS_DISTRO_NAME-nav2-map-server" "ros-$ROS_DISTRO_NAME-tf2-ros" "ros-$ROS_DISTRO_NAME-rviz2"
else
  echo "==> ROS 2 bulunamadı (/opt/ros boş). Web arayüzü ve BreezySLAM haritası yine çalışır."
  echo "   RViz + slam_toolbox için önce ROS 2'yi kur (Ubuntu 22.04 → Humble, 24.04 → Jazzy), sonra install.sh'ı tekrar çalıştır."
fi

# Aynı Pi'de eski paletli rover servisi varsa kapat: ikisi aynı anda Mega'yı ve 8080 portunu kapışır.
if systemctl list-unit-files rover.service 2>/dev/null | grep -q rover.service; then
  echo "==> Eski 'rover' servisi bulundu → durduruluyor ve devre dışı bırakılıyor (silinmiyor)"
  sudo systemctl disable --now rover.service || true
fi

echo "==> systemd servisleri"
[ -f /etc/default/agv ] || printf '# AGV servis ayarları\n# auto: web sihirbazıyla kalibre edildiyse slam_toolbox enkoderi kullanır · true · false\nAGV_ENKODER=auto\n# Birden çok ROS bilgisayarı aynı ağdaysa ayır:\nROS_DOMAIN_ID=0\n' | sudo tee /etc/default/agv >/dev/null
sudo sed -i 's/^AGV_ENKODER=false$/AGV_ENKODER=auto/' /etc/default/agv   # eski sürümün varsayılanını güncelle
for svc in agv agv-slam; do
  sed -e "s|__USER__|$USER_NAME|g" -e "s|__DIR__|$DIR|g" "$DIR/systemd/$svc.service.template" \
    | sudo tee /etc/systemd/system/$svc.service >/dev/null
done
sudo systemctl daemon-reload
sudo systemctl enable agv.service
sudo systemctl restart agv.service
if [ -n "$ROS_SETUP" ] && [ -d "/opt/ros/$ROS_DISTRO_NAME/share/slam_toolbox" ]; then
  sudo systemctl enable agv-slam.service
  sudo systemctl restart agv-slam.service
  echo "   ✔ agv-slam servisi açık (slam_toolbox haritası /map konusunda)"
else
  sudo systemctl disable agv-slam.service >/dev/null 2>&1 || true
fi

IP=$(ip -4 route get 1.1.1.1 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i=="src") print $(i+1)}' || true)
[ -z "$IP" ] && IP=$(hostname -I 2>/dev/null | awk '{print $1}' || true)
echo
echo "Kurulum bitti.  Arayüz:  http://$IP:8080   (ya da http://$(hostname).local:8080)"
echo "Loglar:          journalctl -u agv -f        (SLAM: journalctl -u agv-slam -f)"
echo "Mega kodu:       bash tools/arduino-yukle.sh   (Mega USB ile takılıyken)"
echo "IMU testi:       i2cdetect -y 1   (0x68 ya da 0x69 görünmeli)"
echo "RViz (PC'de):    rviz2 -d agv.rviz   (dosya: $DIR/ros/agv.rviz)"
echo "İlk kurulumdan sonra bir kez 'sudo reboot' yap (I2C ve grup izinleri)."
