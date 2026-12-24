# Büyük AGV — Raspberry Pi 4B + Arduino Mega (ESP32'siz) · Ubuntu / Raspberry Pi OS · ROS 2

Paletli rover yazılımı (`rover-pi`) büyük AGV'ye uyarlandı. **ESP32 kullanılmıyor.** Kol (Logitech F710) Raspberry Pi'ye takılı. Pi sürüş komutlarını hesaplıyor, Arduino Mega da iki BTS7960 sürücüyü sürüyor. **Motor pinout'u `AGV_F710_ESP_NOW_FINAL_V5` ile birebir aynı, hiçbir pin değişmedi.**

```
 Logitech F710 (USB alıcı) ──┐
 (isteğe bağlı) Kamera ──────┤                         ┌── Web arayüzü (telefon / PC)
 (isteğe bağlı) LiDAR ───────┼── Raspberry Pi 4B ──────┤   http://agv.local:8080
                             │   (python, systemd)     └──
 Arduino Mega 2560 (USB) ◄───┘
      │  $M,sol,sağ (25 Hz)      ▲ $T telemetri (10 Hz)
      ▼
   2 × BTS7960 ──► 2 × DC motor
```

Önceki sistemden farkı: `PC → USB → ESP32-S3 → ESP-NOW → ESP32 → Mega` zinciri yerine artık `Pi → USB → Mega` var. Kablosuz kısım yalnızca F710'un kendi 2.4 GHz alıcısı, o da Pi'ye takılı.

---

## 0. PC'den Pi'ye kod gönderme (uzaktan)

Kodu PC'de düzenle, tek komutla Pi'ye gönder. Pi eski kodu yedekler, yenisini koyar. **Mega kodu değiştiyse Mega'yı kendisi yükler**, sonra servisi yeniden başlatır.

**Windows (PowerShell, `agv-pi` klasörünün içinde):**
```powershell
.\pi-gonder.ps1 -AnahtarKur     # yalnızca bir kez: şifresiz giriş
.\pi-gonder.ps1 -Kur            # ilk sefer (paketleri de kurar)
.\pi-gonder.ps1                 # sonraki her güncelleme
.\pi-gonder.ps1 -Pi agv@192.168.1.50   # agv.local çalışmazsa IP ile
```
İlk seferde "betik çalıştırma devre dışı" hatası alırsan bir kez şunu çalıştır: `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned`.

**Linux / macOS / WSL:** `bash pi-gonder.sh --anahtar` (bir kez), sonra `bash pi-gonder.sh` (ilk sefer `--kur`).

- **Ayarların kaynağı PC'deki `config.yaml` dosyasıdır.** Her gönderimde Pi'deki dosyanın üzerine yazılır, eskisi `~/agv-yedek/` içinde kalır (son 5 yedek tutulur). Kalibrasyon değerlerini PC'deki dosyaya gir.
- Haritalar `~/rover_maps` içinde durur, gönderim onlara dokunmaz.
- Bozuk bir sürümü geri almak için betik sonunda yazan komutu Pi'de çalıştır.
- **Pi'de doğrudan kod yazmak istersen:** VS Code + "Remote - SSH" eklentisiyle `agv@agv.local`'a bağlan, klasörü aç. Bu durumda `sudo systemctl restart agv` komutunu sen çalıştırırsın.
- **Farklı ağdan erişim (okul ağı vb.):** Pi'ye ve PC'ye Tailscale kur, `-Pi agv@agv` (Tailscale adı) ile aynı komut çalışır.

## 1. Kablolama

### Mega → BTS7960 (V5 ile AYNI, dokunma)

| BTS7960 | RPWM | LPWM | R_EN | L_EN |
|---|---:|---:|---:|---:|
| Motor 1 (sol) | D5 | D6 | D7 | D8 |
| Motor 2 (sağ) | D9 | D10 | D11 | D12 |

- Her iki BTS7960'ın **VCC** pini Mega **5V**'a, **GND** pini Mega **GND**'ye bağlanır. **R_IS / L_IS** pinleri boş kalır.
- Motor beslemesi BTS7960'ların **B+ / B−** klemenslerine gider. **B−, Mega GND ve Pi GND ortak olmalı.**
### Mega → Enkoderler (yeni, Mega kodu v3)

| Enkoder | A kanalı | B kanalı | VCC | GND |
|---|---:|---:|---|---|
| Enkoder 1 (Motor 1 / sol) | D2 | D4 | Mega 5V | Mega GND |
| Enkoder 2 (Motor 2 / sağ) | D3 | D24 | Mega 5V | Mega GND |

- Enkoderin A/B çıkışı **en fazla 5 V** olmalı. Enkoder 12 V ya da 24 V ile besleniyorsa çıkışını doğrudan bağlama, bölücü ya da optokuplör kullan.
- Enkoder kabloları motor kablolarından ayrı ve mümkünse ekranlı (blendajlı) gitsin. BTS7960'ın PWM gürültüsü sahte sayım üretir.
- D18-D19 (Serial1) ve D20-D21 (I2C, ileride IMU için) bilerek boş bırakıldı.

- **D13 (L LED):** hızlı yanıp sönüyorsa komut geliyor ve sürüşe hazır. Yavaş yanıp sönüyorsa çubuğun ortaya dönmesini bekliyor. Sönükse komut gelmiyor ve motorlar kapalı.

### Mega ↔ Raspberry Pi

**USB kablo (önerilen):** Mega'nın USB girişini Pi'nin USB portuna tak. **Hiçbir pin değişmez.** Eski ESP32'nin bağlı olduğu D19 ve GND kabloları sökülebilir. D18 V5'teki gibi boş kalır.

<details><summary>Alternatif: GPIO UART (USB kullanmak istemezsen)</summary>

| Raspberry Pi | Mega | Not |
|---|---|---|
| Pin 8 (GPIO14 / TX) | D19 (RX1) | Eski ESP32 GPIO1 kablosunun yeri |
| Pin 10 (GPIO15 / RX) | D18 (TX1), **1 kΩ + 2 kΩ bölücü** üzerinden | D18 → 1 kΩ → Pi pin 10; Pi pin 10 → 2 kΩ → GND |
| Pin 6 (GND) | GND | Ortak toprak şart |

⚠ Mega D18 5 V çıkış verir. Bölücü olmadan Pi'ye bağlarsan Pi'nin pini zarar görür. Pi'nin yazılımı Mega'nın cevabını (telemetri) beklediği için bu yolda D18 → Pi bağlantısı **gerekli**, yani V5'te boş olan D18'e bir kablo eklenir. Kurduktan sonra Pi'de `bash tools/uart-ac.sh` ve ardından `sudo reboot` çalıştır.
</details>

### Raspberry Pi → IMU (Waveshare 10 DOF, yeni)

| IMU pini | Raspberry Pi pini | Not |
|---|---|---|
| VCC | Pin 1 (3V3) | Modül 3,3–5 V kabul eder. **3,3 V ver**, böylece I2C hattı Pi'ye güvenli seviyede kalır |
| GND | Pin 9 (GND) | |
| SDA | Pin 3 (GPIO2) | |
| SCL | Pin 5 (GPIO3) | |
| INT, FSYNC | boş | |

- Kart **yatay** dursun, bileşen yüzü yukarı baksın (o zaman `yaw_axis: z`). Aracın dönme merkezine yakın, motor ve sürücülerden en az 10 cm uzak, titreşimsiz bir yere vida ya da çift taraflı köpük bantla sabitle.
- Kurulumdan sonra Pi'de `i2cdetect -y 1` çalıştır. Tabloda **68** ya da **69** görünmeli.
- Çip (ICM20948 ya da MPU6050/9250/9255) otomatik tanınır.

### Güç
- Pi 4'ü aracın bataryasından **5 V / en az 3 A (tercihen 5 A) buck dönüştürücüyle** besle. Arayüzde `PI ⚡DÜŞÜK V` görünürse besleme yetersiz demektir.
- **Donanımsal acil stop butonu şart.** Motor beslemesini kesmeli. Yazılımdaki E-STOP onun yerini tutmaz.

### Kol
- F710'un yanındaki anahtarı **X** konumuna getir (XInput). D modunda düğme eşlemesi farklı olur.
- USB alıcıyı Pi'ye tak.

---

## 2. Kurulum (ilk sefer)

```bash
# PC'den Pi'ye kopyala (ya da USB bellekle):
scp -r agv-pi agv@agv.local:~/

ssh agv@agv.local
cd ~/agv-pi
bash install.sh                 # paketler, izinler, udev, 'agv' servisi
bash tools/arduino-yukle.sh     # agv_mega.ino'yu derler ve Mega'ya yükler (Mega USB ile takılıyken)
sudo reboot                     # grup izinleri için bir kez
```

- `install.sh` aynı Pi'de eski **`rover`** (paletli tank) servisini bulursa **durdurup devre dışı bırakır**, silmez. İkisi aynı anda çalışırsa Mega'yı ve 8080 portunu kapışırlar. Tanka geri dönmek için: `sudo systemctl disable --now agv && sudo systemctl enable --now rover`.
- Mega'yı Arduino IDE ile de yükleyebilirsin: `arduino/agv_mega/agv_mega.ino`, kart **Arduino Mega or Mega 2560**. Yüklerken Pi'deki servisi durdur (`sudo systemctl stop agv`) ya da Mega'yı PC'ye tak.
- Pi yazılımı yalnızca `AGV_MEGA` kimliğini söyleyen Mega'ya komut gönderir. Tankın Mega'sı (`ROVER_MEGA`) yanlışlıkla takılırsa sürülmez.

Pi açılınca servis kendiliğinden başlar. Telefondan ya da PC'den **http://agv.local:8080** adresini aç (olmazsa `hostname -I` ile IP'yi bul).

---

## 3. İlk test (sırayla yap)

Tekerleri **yerden kaldır** (aracı takozlara koy), acil stop elinin altında olsun.

1. **Motor testi (Pi'den, arayüzsüz):** `bash tools/motor-test.sh`. Varsayılan PWM 80. Her motoru sırayla ileri ve geri döndürür.
   - Bir motor ters dönüyorsa: `config.yaml` içinde `motors.invert_left` / `invert_right: true`.
   - Sol ile sağ karışıksa: `swap_sides: true`. Mega'yı yeniden yüklemek gerekmez.
   - Bu ayarları yaptıktan sonra `sudo systemctl restart agv`.
2. **Kol ile:** A'yı basılı tut ve sol çubuğu hafifçe it. Hız varsayılan olarak %40 ile sınırlı (≈ PWM 130).
3. **Kol menzil testi:** Çubuğu itip tutarken kolu kapat (ya da pilini çıkar). Gaz göstergesi sıfıra dönmüyorsa `control.gamepad_frozen_timeout_s: 1.5` yap.

İstersen Pi'siz test de yapabilirsin: `bash tools/donanim-testi.sh`, Mega'ya düşük PWM'li bir test kodu yükler. Bitince AGV koduna dönmek için `bash tools/arduino-yukle.sh`.

---

## 4. Kullanım — Logitech F710 (X modu)

| Tuş | İşlev |
|---|---|
| **A basılı** | **Sürüş izni (ölü adam düğmesi).** Bırakınca araç durur, V5'teki gibi. |
| Sol çubuk ↕ | Gaz (Arcade modu) |
| Sağ çubuk ↔ | Direksiyon (sağ çubuk boştaysa sol çubuk ↔) |
| **B** | **E-STOP** (kilitli durdurma) |
| **Y** ya da START | Kilidi kaldır (çubuklar ortadayken), V5'teki gibi |
| LB basılı / RB basılı | Yavaş (%25) / Turbo (%80) |
| D-pad ↑ ↓ | Normal hız sınırını ±%10 değiştir |
| SELECT | Mod: Arcade → Tank → Tetik |
| X | Kamera hedef takibi (kamera varsa) |

**Web arayüzü:** Sanal joystick, WASD ya da ok tuşlarıyla sürülür. **Boşluk tuşu = DUR.** Gaz/PWM göstergeleri, Mega'nın uyguladığı PWM, kol eksenleri ve olay günlüğü burada görünür. Kol oynatılıyorsa kol önceliklidir.

### Güvenlik katmanları
| Katman | Davranış |
|---|---|
| Ölü adam (A) | Kolla sürerken A bırakılırsa durur |
| Nötr kilidi | Açılışta, kilit açılınca, kol ya da Mega yeniden bağlanınca: çubuk ortaya dönmeden hareket yok (Pi'de **ve** Mega'da ayrı ayrı) |
| Kol koptu | Araç durur, kol geri gelince kendiliğinden bağlanır |
| Web | 0,5 sn komut gelmezse durur |
| Pi yazılımı | Kontrol döngüsü takılırsa 0 gönderir; çökerse systemd 2 sn içinde yeniden başlatır |
| Mega | 400 ms geçerli komut gelmezse durur ve tekrar nötr ister; donanım watchdog'u var; checksum'sız ya da aralık dışı satırları yok sayar |
| Yön değişimi | Önce dur, 150 ms bekle, sonra ters yöne geç (V5'teki gibi) |

---

## 5. Ayarlar (`config.yaml`)

| Ayar | Varsayılan | Ne zaman değiştirilir |
|---|---|---|
| `control.deadman_button` | `A` | `""` yaparsan A şartı kalkar (önerilmez) |
| `control.speed_limit` | `0.40` | Normal en yüksek hız (1.0 = PWM 255) |
| `control.turbo_limit` | `0.80` | RB ile çıkılan hız. Testlerden sonra 1.0 yapılabilir |
| `control.accel_per_s` / `decel_per_s` | `1.5` / `4.0` | Kalkış ve duruş sertliği |
| `motors.min_pwm` | `30` | Araç düşük gazda vınlayıp gitmiyorsa artır |
| `motors.invert_left/right`, `swap_sides` | `false` | Motor yönleri |
| `control.mode` | `arcade` | `tank` ya da `trigger` |

Değişiklikten sonra: `sudo systemctl restart agv`

**Batarya voltajı:** V5 pinout'unda batarya ölçümü yok, bu yüzden arayüzde "—" görünür. İstersen bölücüyle A0'a bağlayıp `agv_mega.ino` içinde `VBAT_ENABLED 1` yap ve `VBAT_RATIO` değerini gir. A0 hiçbir zaman 5 V'u geçmemeli.

---

## 6. Sorun giderme

| Belirti | Çözüm |
|---|---|
| Arayüz açılmıyor | `systemctl status agv`, `journalctl -u agv -f` |
| ARDUINO YOK | `ls -l /dev/rover-arduino /dev/serial/by-id/`. Seri monitör açıksa kapat. Log'da "AGV_MEGA kodu değil" yazıyorsa `bash tools/arduino-yukle.sh` çalıştır |
| KOL YOK | `ls /dev/input/by-id/`. `groups` çıktısında `input` olmalı (kurulumdan sonra reboot gerekir) |
| Kol bağlı ama araç gitmiyor | A'yı basılı tutuyor musun? Arayüzdeki sarı uyarıyı oku. E-STOP açıksa Y ile kilidi kaldır |
| "Mega nötr bekliyor" uyarısı | Çubuğu bir kez ortaya bırak |
| Motorlar zorlanıyor / düşük gazda dönmüyor | `min_pwm`'i artır, besleme voltajını kontrol et |
| Canlı değerleri terminalde izlemek | `python3 tools/izle.py` |

**Testler (donanımsız):** `python3 tests/test_core.py` (36 test). Ölü adam düğmesini, nötr kilidini, E-STOP'u, web zaman aşımını, sanal seri port üzerinden sahte bir Mega ile bağlantıyı ve yanlış karta (ROVER_MEGA) komut gitmediğini dener.

## 7. Enkoderler ve düz gitme

### 7.1 Neden düz gitmiyor?
Şu an sistem **açık çevrim** çalışıyor: Pi iki motora aynı PWM'i gönderiyor ama iki motorun aynı PWM'de aynı hızda döneceğinin garantisi yok. Sebepler:
1. **Motorlar ve redüktörler birebir aynı değil.** Biri biraz daha hızlı döner ya da daha geç kalkar (`min_pwm` ikisi için aynı).
2. **Yük dengesiz.** 200 kg'lık yükün ağırlık merkezi ortada değilse bir teker daha fazla zorlanır.
3. **Mekanik.** Kaplinde boşluk ya da kaçıklık, teker çapı farkı, sürtünen bir rulman, yön değiştirirken aracı yana iten sarhoş tekerler (caster).
4. **Kaygan zemin.** Teker patinaj yapar. Bu durumda teker dönüyor ama araç o kadar ilerlemiyor.

### 7.2 Enkoder kalibrasyonu (web sihirbazı)
Arayüzde **Enkoder — canlı** kartında **Enkoder kalibrasyonu (sihirbaz)** bölümünü aç. Her adımda **Başlat** → aracı söylendiği gibi sür → **Bitir**. Ölçülen değerler kutulara dolar, **Kaydet ve uygula** ile Pi'ye yazılır ve hemen devreye girer.

| Adım | Araç | Ne yaparsın | Ne bulunur |
|---|---|---|---|
| 1 · Tur sayma | tekerler havada | tekere işaret koy, yavaşça İLERİ sür, tam N tur | her tekerin sayım/tur değeri, hangi enkoderin ters bağlı olduğu |
| 2 · Bilinen mesafe | yerde | şerit metreyle 3–5 m işaretle, düz ileri sür | her tekerin yük altındaki gerçek metre/sayım değeri (**en önemli adım**) |
| 3 · Yerinde dönüş | yerde | yerinde 1–2 tur dön | iki teker arası açıklık (açı IMU'dan) |

- Değerler `~/.config/agv/kalibrasyon.yaml` dosyasına yazılır. Bu dosya `config.yaml`'ı ezer; PC'den kod gönderince silinmez.
- Her teker kendi sayım/tur değerini alır (`counts_per_rev_left` / `_right`). Böylece yük altında farklı dönen tekerler düzeltilir.
- Kalibrasyondan sonra ROS haritası da enkoderi kullansın diye Pi'de `sudo systemctl restart agv-slam` çalıştır (`enkoder:=auto` dosyayı okur).
- Kontrol: aracı yerde 5 m düz sür. Kartta görünen yol, şerit metredeki mesafeye ±%3 yakın olmalı.

### 7.3 Düz gitme teşhisi
Kalibrasyondan sonra yerde düz sür ve ENKODER hapındaki **fark %** değerine bak:
- **Fark %5'ten büyük ve sabit** → motorlar farklı. Şimdilik `motors.trim` ile dengele (config'de açıklaması var). Kalıcı çözüm 2. adımdaki kapalı çevrim hız kontrolü.
- **Fark ≈ 0 ama araç yine de kayıyor** → sorun **zemin kayması**. Teker enkoderi patinajı göremez. Bunu IMU'nun jiroskobuyla düzeltiyoruz (§7.4).

### 7.4 IMU ile yön tutma (kaygan zemin)
- Açılışta araç **2 saniye kıpırdamadan** dursun. IMU bu sürede jiroskopun sıfır noktasını ölçer, arayüzde "KALİBRE…" yazar. Araç her durduğunda bu sıfır noktası kendiliğinden güncellenir.
- **Yön kontrolü:** aracı elle (ya da yavaşça) **sola** döndür. Arayüzdeki IMU yön açısı **artmalı**. Azalıyorsa `imu.invert_yaw: true` yap.
- **Nasıl çalışır:** Sen düz komut verdiğinde (direksiyon yaklaşık 0, gaz var) o anki yön kilitlenir ve arayüzde "YÖN KİLİTLİ" yazar. Araç saparsa yazılım küçük bir direksiyon düzeltmesi ekler. Direksiyona dokunduğunda kilit bırakılır, bıraktığında yeni yön kilitlenir. Gaz 0 iken hiçbir şey yapmaz, yani duran araç kendi kendine dönmez. IMU koparsa sistem eski (düzeltmesiz) sürüşe döner.
- **Ayar:** Araç düzeltirken sağa sola **salınıyorsa** `heading_kp`'yi azalt (ör. 0.02) ya da `heading_kd`'yi artır. Sapmayı **geç düzeltiyorsa** `heading_kp`'yi artır (ör. 0.05).
- Enkoder açıksa odometri de yön açısını artık IMU'dan alır. Böylece patinajda harita ve konum kaymaz.
- Arayüzdeki **Yön tutma** düğmesiyle özelliği açıp kapatabilirsin.

## 8. Haritalar ve ROS 2 (RViz)

### 8.0 Harita üst üste biniyorsa
**İleri giderken ön duvar tekrar tekrar çiziliyorsa** (yaylar, "ışının bittiği yer engel gibi"): Uzun ve düz koridorda yan duvarlar her konumda aynı göründüğü için tarama eşleştirme aracın ne kadar ilerlediğini **eksik** bulur. Simülasyonda 4,20 m'lik yolda 0,5–0,6 m geride kaldı. Ön duvar her taramada farklı bir mesafede çizilir ve üst üste biner. **Çözüm enkoderdir:** kalibre edilince SLAM'e ilerleme bilgisi verilir (simülasyonda 4,17 m bulundu, hayalet duvar kalmadı). Bu yüzden §7.2'deki kalibrasyonu yap.
Ayrıca LiDAR'ın dönüş alamadığı ışınlar (8 m'den uzak, cam, siyah yüzey) artık **"bilinmiyor"** sayılır. Eskiden SLAM kütüphanesi bu boşlukları komşu noktalar arasında enterpolasyonla doldurup sahte duvar çizebiliyordu (`map.no_return: skip`).

**Dönüşlerde yelpaze gibi dağılıyorsa:**
En sık sebep **LiDAR açı yönünün ters olması**dır (LiDAR baş aşağı takılı ya da model farklı). Simülasyonda bu, 5 cm'lik hatayı 220 cm'ye çıkarıyor. Program bunu **IMU ile kendisi ölçer** (`lidar.reverse: auto`):
1. IMU bağlı ve kalibre olsun (aracı açılışta 2 sn kıpırdatma).
2. Aracı yerinde birkaç kez **sağa-sola döndür** (her seferinde en az 10–20°). Arayüzde **Enkoder — canlı** kartındaki "LiDAR yönü" satırı `test 0/12` → `12/12` diye ilerler.
3. Yön ters çıkarsa düzeltilir, harita sıfırlanır ve olay günlüğüne yazılır. Sonuç `~/rover_maps/.lidar_yon.json` dosyasına kaydedilir, sonraki açılışlarda doğrudan kullanılır.
4. LiDAR'ı yeniden takarsan kartta **LiDAR yön testi** düğmesine bas.

Ayrıca araç dönerken taramanın başı ile sonu arasında oluşan bozulma IMU dönüş hızıyla düzeltilir (`lidar.deskew: true`). Bu düzeltmeler hem web haritasına hem ROS `/scan` konusuna uygulanır.

### 8.0.1 "ENKODER YOK" görünüyorsa
**Enkoder — canlı** kartı sebebi yazar. Mega'da eski kod (fw 2) varsa **Mega'yı güncelle (v3)** düğmesi çıkar. Bu düğme projeyle gelen hazır `agv_mega.hex` dosyasını `avrdude` ile yükler, internet gerekmez. Yükleme sırasında araç E-STOP'ta kalır.
Terminalden yapmak istersen Pi'de `bash ~/agv-pi/tools/arduino-yukle.sh` çalıştır. Betik CH340'lı klon Mega'yı da (`/dev/ttyUSB*`) bulur ve LiDAR'ın portunu asla seçmez. Ham `$C` enkoder satırları kartta canlı akar.

### 8.1 İki yol
| | Web arayüzü (BreezySLAM) | ROS 2 (slam_toolbox + RViz) |
|---|---|---|
| Nerede görünür | http://agv:8080 → LiDAR → **SLAM haritası** | RViz (Pi'de ya da aynı ağdaki PC'de) |
| Gereken | yalnızca `install.sh` | Ubuntu + ROS 2 Humble/Jazzy, sonra `install.sh` |
| Döngü kapatma (aynı yere dönünce haritayı düzeltme) | yok | var |
| Nav2 ile otonom sürüşe hazır | hayır | evet (`/cmd_vel`) |

İkisi aynı anda çalışabilir. `install.sh` ROS'u bulursa slam_toolbox'ı kurar ve **agv-slam** servisini açar; harita Pi açılır açılmaz `/map` konusunda yayınlanır.

### 8.2 Program ROS'a ne yayınlar
| Konu | Tür | Çerçeve | Hız |
|---|---|---|---|
| `/scan` | sensor_msgs/LaserScan (360 ışın, −π..π) | `laser` | her LiDAR turu (~5,5 Hz) |
| `/odom` + TF | nav_msgs/Odometry | `odom` → `base_link` | 30 Hz |
| `/imu/data` | sensor_msgs/Imu | `imu_link` | 50 Hz |
| `/robot_description` + TF | URDF (`ros/agv.urdf`) | `base_link` → `laser`, `imu_link` | robot_state_publisher |
| `/cmd_vel` (dinler) | geometry_msgs/Twist | — | yalnızca `ros.allow_cmd_vel: true` iken |

- Konum enkoderden, yön IMU'dan gelir. Enkoder kalibre değilse odom yalnızca IMU yönünü taşır, konumu slam_toolbox tarama eşleştirmeyle bulur.
- Enkoder kalibre edilince Pi'de `/etc/default/agv` içinde `AGV_ENKODER=true` yap ve `sudo systemctl restart agv-slam` çalıştır.
- **URDF ölçüleri örnektir.** `ros/agv.urdf` içinde gövde boyutunu ve LiDAR yüksekliğini kendi aracına göre düzelt.

### 8.3 RViz
- **Pi'de ekran varsa:** `ros2 launch ~/agv-pi/ros/agv_slam.launch.py rviz:=true`. Bunu yapmadan önce agv-slam servisini durdur: `sudo systemctl stop agv-slam`.
- **PC'de (aynı ağ, aynı ROS sürümü):** `ros/agv.rviz` dosyasını PC'ye kopyala ve `rviz2 -d agv.rviz` ile aç. `ROS_DOMAIN_ID` iki tarafta da aynı olmalı (varsayılan 0). Okul ya da misafir Wi-Fi'ları çoklu yayını (multicast) engelleyebilir. O durumda telefondan hotspot aç ya da `tools/hotspot.sh` kullan.
- **Haritayı kaydet:** `ros2 run nav2_map_server map_saver_cli -f ~/rover_maps/sinif`. Bu komut `sinif.pgm` ve `sinif.yaml` dosyalarını oluşturur, Nav2 bunları doğrudan okur.

### 8.4 Web arayüzündeki haritalar
- **SLAM haritası:** BreezySLAM. Enkoder kalibre edildiyse yol ve IMU yönü SLAM'e ön tahmin olarak verilir. Çok kaygan zeminde `map.slam_odometry: off` yap.
- **Enkoder haritası:** LiDAR noktaları **yalnızca** enkoder + IMU konumuna göre çizilir. SLAM haritasıyla karşılaştır: duvarlar burada kayıyor ya da çift görünüyorsa enkoder kalibrasyonu ya da patinaj sorunu var demektir.
- Kaydet düğmesi `.pgm` + `.yaml` (ROS uyumlu) + `_enkoder.pgm` dosyalarını yazar.

### 8.5 IMU 3B penceresi
Arayüzde **IMU 3B ↗** düğmesine bas ya da http://agv:8080/imu adresini aç. Pencerede şunlar var:
- aracın 3 boyutlu yönelimi,
- yatış, yunuslama ve yön açıları,
- ham jiroskop ve ivme değerleri,
- yön tutma durumu,
- son 10 saniyenin grafiği.

## 9. Otonom sürüş — haritada A ↔ B (fabrikada yük taşıma)

1. **Haritala:** LiDAR kartında *SLAM haritası* görünümünde aracı tüm alanda yavaşça gezdir.
   Haritalamaya başladığın yer haritanın başlangıç noktası (0,0) olur. Bu nokta bir "ev"
   istasyonuysa sonra işin kolaylaşır.
2. **Kaydet:** Harita adı yaz → *Kaydet*.
3. **Yükle:** *Kayıtlı haritalar* → *Yükle*. Harita **dondurulur**: SLAM artık haritayı bozmaz,
   yalnızca aracın bu haritadaki yerini bulur (araç simgesi yeşil olur).
   Araç haritalamaya başlanan yerde değilse *Konumu ayarla* → haritada aracın yerine tıkla ve
   baktığı yöne sürükle.
4. **Noktaları işaretle:** *A koy* / *B koy* → haritaya tıkla. Noktalar haritayla birlikte saklanır.
   Tıklayıp **sürüklersen** noktaya bir varış yönü verirsin (haritada ok). Araç noktaya varınca o yöne
   yerinde döner, böylece yükleme rampasına hep aynı yönde yanaşır.
5. **Git:** *A'ya git*, *B'ye git* ya da *A ↔ B mekik* (her noktada `shuttle_wait_s` bekler).
   *Buraya git*, tıkladığın herhangi bir yere gider.

Nasıl çalışır: harita ~8 cm hücrelere bölünür, engeller araç yarıçapı kadar şişirilir ve **A\*** ile en
kısa güvenli yol bulunur (yeşil kesikli çizgi). Araç bu yolu **pure pursuit + PID** ile takip eder.
Önde `stop_dist_m` içinde engel görürse durur, `blocked_replan_s` sonra engelin etrafından yeni yol arar.
Keskin virajdan önce yavaşlar (`corner_slow`), rotadan `off_path_m`'den fazla saparsa yeni yol
hesaplar, komuta rağmen `stuck_s` saniye ilerlemezse (sıkıştı / patinaj) durur.
Kol ya da web ile müdahale, E-STOP veya web sayfasının kapanması otonom sürüşü durdurur.

**⚙ Sürüş ayarları** (üst çubuk) penceresinde şunlar canlı ayarlanır:
- kalkış, fren, dönüşe giriş ve dönüşten çıkış ivmeleri (elle ve otonom sürüşte),
- yön tutma PID'i, rota PID'i, otonom hız, bakış mesafesi ve güvenlik mesafeleri.

Penceredeki grafik hedef ve gerçek komutu gösterir, rampanın etkisini oradan görürsün.
*Kaydet* ile Pi'ye yazılır (`~/.config/agv/surus_ayar.yaml`) ve PC'den kod gönderince silinmez.

İlk denemeler için öneriler:
- `speed` değerini 0,25 civarında tut, aracın yanında dur.
- Araç rotada salınıyorsa önce **Rota Kp**'yi düşür ya da **Bakış mesafesi**'ni artır, sonra Kd'yi biraz artır.
- Köşeleri geniş alıyorsa bakış mesafesini düşür.

## Dosyalar

```
arduino/agv_mega/agv_mega.ino   Mega kodu v3 — 2×BTS7960, V5 pinout, $M protokolü, watchdog, 2 enkoder (D2/D4, D3/D24)
arduino/donanim_testi/          Pi'siz düşük PWM motor testi
rover/app.py                    ana program + web sunucusu
rover/control.py                karıştırma, rampa, ölü adam, nötr kilidi, E-STOP
rover/gamepad.py                F710 / evdev kol okuyucu (otomatik yeniden bağlanma)
rover/arduino.py                seri bağlantı, otomatik port bulma, AGV_MEGA kimlik kontrolü, $C enkoder mesajı
rover/odometry.py               enkoder → teker hızı, yol, yön (diferansiyel sürüş; IMU varsa yön IMU'dan)
rover/imu.py                    Waveshare 10 DOF IMU (ICM20948 / MPU6050-9255), I2C, jiro kalibrasyonu
pi-gonder.ps1 / pi-gonder.sh    PC'den Pi'ye tek komutla kod gönderme (yedek + Mega yükleme + yeniden başlatma)
tools/uzak-guncelle.sh          gönderme betiğinin Pi tarafı
tools/imu-test.py               IMU canlı testi (yön, dönüş hızı, eğim)
rover/ros_bridge.py             ROS 2 köprüsü: /scan, /odom, TF, /imu/data, /cmd_vel
rover/scanfix.py                LiDAR açı yönü otomatik ölçümü (IMU) + dönme bozulması düzeltmesi
rover/calib.py                  enkoder kalibrasyon sihirbazı (tur, mesafe, yerinde dönüş)
arduino/agv_mega/agv_mega.hex   hazır derlenmiş Mega kodu (avrdude ile yüklenir)
rover/web/imu.html              IMU 3B penceresi (/imu)
ros/agv_slam.launch.py          slam_toolbox + robot modeli (RViz: rviz:=true)
ros/agv.urdf, agv.rviz, slam_toolbox.yaml   robot modeli, RViz düzeni, SLAM ayarları
vendor/BreezySLAM/              web SLAM kütüphanesi (LGPL-3.0), install.sh derler
systemd/agv-slam.service.template   ROS varsa slam_toolbox'ı açılışta başlatır
rover/camera.py, tracker.py, lidar.py, mapper.py   isteğe bağlı kamera / LiDAR (yoksa atlanır)
rover/web/                      arayüz (internet gerektirmez)
config.yaml                     ayarlar
install.sh, systemd/            kurulum ve 'agv' servisi
tools/arduino-yukle.sh          Mega kodunu Pi üzerinden derleyip yükler
tools/motor-test.sh             arayüzsüz motor testi (PWM 80)
tools/donanim-testi.sh          Pi'siz test kodunu yükler
tools/uart-ac.sh                GPIO UART'ı açar (USB yerine teller kullanırsan)
tools/hotspot.sh, ip-bildirimi.sh   sahada Wi-Fi / IP bildirimi
```

> Python paketinin adı `rover` olarak kaldı (iç ad). Servis adı, Mega kimliği ve arayüz AGV olarak değişti.
