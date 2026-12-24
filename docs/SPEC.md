# Geliştirilmiş proje tarifi (prompt)

Bu metni ileride bir yapay zekâya ya da bir takım arkadaşına verebilirsin. İlk istekteki eksikler burada tamamlandı: belirsiz noktalar netleştirildi, güvenlik kuralları ve kabul ölçütleri eklendi.

---

**Rol:** Gömülü sistemler ve robotik konusunda deneyimli bir yazılım mühendisisin.

**Donanım**
- Ana bilgisayar: Raspberry Pi 4B (Raspberry Pi OS Bookworm, 64-bit). Kullanıcı `agv`, erişim SSH ile.
- Motor kontrolcüsü: Arduino Mega 2560 + 2 × BTS7960. Pi'ye USB ile bağlı. Pinout AGV V5 ile aynı: sol RPWM5 LPWM6 R_EN7 L_EN8, sağ RPWM9 LPWM10 R_EN11 L_EN12, LED D13. ESP32 yok.
- Araç: büyük diferansiyel sürüşlü AGV (2 DC motor, her motorda A/B enkoder → Mega D2/D4 ve D3/D24).
- Girdi: Logitech F710 (X modu), USB alıcısı Pi'ye takılı. A basılı = sürüş izni (ölü adam).
- Kamera: Raspberry Pi AI Kamera (Sony IMX500, CSI).
- IMU: Waveshare 10 DOF (ICM20948), Pi I2C bus 1 (pin 1/3/5/9). Jiroskopla yön tutma.
- Sonradan eklenecek: RPLIDAR A1M8 (USB, CP2102).

**İstenen davranış**
1. Pi açılınca program **kendiliğinden** başlasın. Kullanıcı hiçbir şey yapmadan kolla sürmeye başlayabilsin. Program çökerse kendini yeniden başlatsın.
2. Pi bir web arayüzü sunsun (yerel ağ, internet gerekmesin; telefon ve PC'de çalışsın). Arayüzde şunlar olsun:
   - Canlı kamera görüntüsü ve AI tespit kutuları (etiket + güven oranı).
   - Sürüş: sanal joystick, klavye (WASD), mod seçimi, hız sınırı, büyük bir **E-STOP** butonu.
   - Gaz verileri: kol eksenleri, tetikler ve düğmeler; sol/sağ palet hedefi ve gerçek değeri (%), PWM; Arduino'nun uyguladığı PWM; batarya voltajı; gecikme.
   - LiDAR: canlı tarama ve en yakın engel. Harita: göster, sıfırla, duraklat, kaydet, indir, sil.
   - Durum: Arduino, kol, kamera, LiDAR, Pi sıcaklığı, düşük voltaj uyarısı, olay günlüğü.
3. **Eksik donanım programı durdurmasın:** Arduino, kol, kamera ya da LiDAR yoksa diğerleri çalışmaya devam etsin. Takıldıklarında **otomatik bağlansınlar**. Arduino yokken gaz değerleri hesaplanıp "simülasyon" olarak gösterilsin.
4. Sürüş modları:
   - Arcade: sol çubuk gaz, sağ çubuk direksiyon.
   - Tank: iki çubuk, her palete bir çubuk.
   - Tetik: RT ileri, LT geri, sol çubuk direksiyon.
   - Ölü bölge, expo eğrisi ve hızlanma/yavaşlama rampası olsun. Motor ölü bölgesi telafi edilsin (`min_pwm`).

**Güvenlik kuralları (zorunlu)**
- Arduino 400 ms geçerli komut almazsa motorları kendisi durdursun (watchdog).
- Web istemcisi 0,5 sn komut göndermezse, sekme gizlenirse ya da bağlantı koparsa araç dursun.
- Kol bağlantısı koparsa araç dursun.
- E-STOP hem koldan (B) hem web'den çalışsın; kaldırmak açık bir işlem gerektirsin (START ya da buton).
- Program kapanırken Arduino'ya "dur" gönderilsin.
- Seri protokolde satır başı (`$`) ve checksum olsun; bozuk satırlar yok sayılsın.

**Teknik kısıtlar**
- Python 3 (asyncio + aiohttp), mümkün olduğunca `apt` paketleri: picamera2, evdev, pyserial.
- Tespit kutuları sunucuda görüntüye çizilmesin; koordinatlar gönderilip tarayıcıda çizilsin (Pi 4 CPU tasarrufu).
- LiDAR haritalaması enkodersiz çalışmalı (tarama eşleştirmeli SLAM, ör. BreezySLAM RMHC).
- Cihaz adları değişmesin diye udev kuralları kullanılsın (`/dev/rover-arduino`, `/dev/rover-lidar`). ModemManager Arduino portunu meşgul etmesin.

**Teslim edilecekler**
- Pi yazılımı, Arduino sketch'i, `install.sh`, systemd servisi, `config.yaml`, Türkçe README.
- Donanımsız çalışan testler ve `--demo` modu.

**Kabul ölçütleri**
- [ ] Pi'nin fişi takıldıktan sonra ≤ 60 sn içinde kolla sürülebiliyor.
- [ ] Arduino takılı değilken arayüz açılıyor, kamera görünüyor, kolu oynatınca gaz göstergeleri hareket ediyor.
- [ ] Arduino takılınca ≤ 5 sn içinde "bağlı" oluyor ve motorlar komut alıyor.
- [ ] Wi-Fi koparsa ya da tarayıcı kapanırsa araç ≤ 0,5 sn içinde duruyor.
- [ ] Kol alıcısı çıkarılınca araç duruyor; tekrar takılınca kol kendiliğinden bağlanıyor.
- [ ] LiDAR takılınca canlı tarama görünüyor; harita kaydedilip indirilebiliyor.

**Sonraki adımlar (kapsam dışı, ileride)**
- Akım sensörü (ör. INA219) ile motor zorlanma uyarısı.
- IMU (ör. MPU6050) ekleyerek SLAM'de dönüş kestirimini iyileştirmek.
- Tespit edilen nesneyi takip etme ve haritada hedefe gitme (otonom mod).
- Engel yakınken otomatik yavaşlama (LiDAR'ın en yakın mesafe değeriyle).
