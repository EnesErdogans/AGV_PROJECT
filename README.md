# AGV — 200 kg Otonom Yük Taşıma Aracı

Fabrikada iki nokta arasında yük taşıyan otonom aracın (AGV) yazılımı ve elektronik tutucusu.
Araç LiDAR ile ortamın haritasını çıkarır. Haritada **A** ve **B** noktalarını işaretlersin,
araç ikisi arasında engellere çarpmadan en kısa yoldan gider gelir. Elle sürüş, ayarlar ve
harita, telefondan ya da bilgisayardan açılan bir web panelinden yönetilir.

![Web paneli: kayıtlı haritada B noktasına giden araç (yeşil kesikli çizgi = planlanan yol)](docs/img/web_otonom_surus.png)

> **Bu sayfa projeye yeni katılanlar için.** Robotik bilmen gerekmiyor. Önce aşağıdaki
> *Bilgisayarında 5 dakikada çalıştır* bölümünü yap. Gerçek araca dokunmadan her şeyi
> sahte (demo) donanımla deneyebilirsin. Aracı kurup kullanmanın bütün ayrıntıları
> [docs/KULLANIM_KILAVUZU.md](docs/KULLANIM_KILAVUZU.md) dosyasında.

---

## İçindekiler

1. [Ne yapıyor?](#1-ne-yapıyor)
2. [Bilgisayarında 5 dakikada çalıştır (demo)](#2-bilgisayarında-5-dakikada-çalıştır-demo)
3. [Donanım](#3-donanım)
4. [Yazılım nasıl çalışıyor?](#4-yazılım-nasıl-çalışıyor)
5. [Klasörler ve dosyalar](#5-klasörler-ve-dosyalar)
6. [Otonom sürüş adım adım](#6-otonom-sürüş-adım-adım)
7. [Sürüş ayarları (PID ve ivme)](#7-sürüş-ayarları-pid-ve-ivme)
8. [Gerçek araca kurulum ve kod gönderme](#8-gerçek-araca-kurulum-ve-kod-gönderme)
9. [Ekip olarak çalışma (Git)](#9-ekip-olarak-çalışma-git)
10. [Sürümler](#10-sürümler)
11. [Bilinen sorunlar ve yapılacaklar](#11-bilinen-sorunlar-ve-yapılacaklar)
12. [Sözlük](#12-sözlük)

---

## 1. Ne yapıyor?

| Özellik | Kısaca |
|---|---|
| **Elle sürüş** | Logitech F710 kol, web panelindeki sanal joystick ya da klavye (WASD). Büyük **E-STOP** düğmesi. |
| **Düz gitme** | Kaygan zeminde bile düz gider: IMU (jiroskop) ile yön tutma ve tekerlek enkoderleri. |
| **Haritalama (SLAM)** | LiDAR ile ortamın haritasını çıkarır ve aracın haritadaki yerini bulur. |
| **Otonom sürüş** | Kayıtlı haritada A ↔ B arası en kısa güvenli yol, engel görünce durma ve etrafından dolanma, sürekli gidip gelme (mekik). |
| **Ayar penceresi** | Kalkış, fren ve dönüş ivmesi ile PID katsayılarını canlı değiştir, grafikte etkisini gör, kaydet. |
| **ROS 2** | İsteğe bağlı: RViz'de harita, LiDAR ve IMU görüntüleme. |

## 2. Bilgisayarında 5 dakikada çalıştır (demo)

Demo modunda Arduino, LiDAR ve IMU **sahtedir**. Program 6 × 4 m'lik sanal bir oda canlandırır.
Kodu değiştirip denemenin en hızlı yolu budur.

**Gerekenler:** Python 3.10 veya üstü ve Git.

```bash
git clone https://github.com/EnesErdogans/AGV_PROJECT.git
cd AGV_PROJECT
pip install -r requirements-pc.txt
pip install ./vendor/BreezySLAM/python   # SLAM haritası + otonom sürüş için (aşağıdaki nota bak)
python -m rover --demo
```

Tarayıcıda **http://localhost:8080** adresini aç.

> **BreezySLAM kurulmazsa:** C derleyicisi ister. Linux'ta `sudo apt install build-essential python3-dev`,
> Windows'ta "Visual Studio Build Tools → C++ ile masaüstü geliştirme" gerekir. Kurulmasa da panel
> açılır ve elle sürüş çalışır. Yalnızca SLAM haritası ve otonom sürüş devre dışı kalır.

Demoda dene:

1. Biraz bekle. **LiDAR** kartında *SLAM haritası* görünümünde oda belirir.
2. Harita adı yaz → **Kaydet** → *Kayıtlı haritalar* → **Yükle**.
3. **A koy**, haritaya tıkla. **B koy**, başka bir yere tıkla.
4. **A ↔ B mekik**'e bas. Araç iki nokta arasında gidip gelir.
5. Üst çubuktaki **⚙ Sürüş ayarları**'nı aç ve ivmeyle oyna.

Testleri çalıştırmak için:

```bash
python -m pytest -q tests        # 46 test, ~15 sn
```

## 3. Donanım

| Parça | Görevi | Bağlantı |
|---|---|---|
| **Raspberry Pi 4 (8 GB)**, Ubuntu | Ana bilgisayar: web paneli, SLAM, otonom sürüş | Xiaomi 22.5 W powerbank (USB-C) |
| **Arduino Mega 2560 R3** (orijinal) | Motor PWM üretir, enkoderleri sayar | Pi'ye USB (gücünü de buradan alır) |
| **2 × BTS7960** | Motor sürücü (yüksek akım) | Sol: RPWM 5, LPWM 6, R_EN 7, L_EN 8 · Sağ: RPWM 9, LPWM 10, R_EN 11, L_EN 12 |
| **2 × DC motor + A/B enkoder** | Diferansiyel sürüş | Enkoder 1: A → D2, B → D4 · Enkoder 2: A → D3, B → D24 |
| **RPLIDAR A1M8** | 360° mesafe tarama (harita + engel) | Pi'ye USB |
| **Waveshare 10 DOF IMU** (ICM20948) | Jiroskop: yön tutma, dönüş ölçme | Pi I²C: pin 1 (3V3), 3 (SDA), 5 (SCL), 6 (GND) |
| **Raspberry Pi AI Camera** (IMX500) | Nesne tespiti (ileride: cam ve insan algılama) | Pi CSI (flex kablo) |
| **Logitech F710** | Elle sürüş kolu | USB alıcı Pi'de |

Bütün pin şemaları ve kablolama [docs/KULLANIM_KILAVUZU.md](docs/KULLANIM_KILAVUZU.md) §1'de.

**Elektronik tutucu (3D baskı, iki katlı):** alt katta powerbank ve BTS7960'lar, üst katta Pi, Mega,
IMU ve ön ortada kamera var. Baskı dosyaları, montaj ve kablo planı
[donanim/elektronik-tutucu/](donanim/elektronik-tutucu/) klasöründe.

<p align="center"><img src="docs/img/tutucu_render_on.png" width="49%"> <img src="docs/img/tutucu_render_arka.png" width="49%"></p>

## 4. Yazılım nasıl çalışıyor?

Pi'de tek bir Python programı (`rover`) çalışır. Açılışta kendiliğinden başlar (systemd servisi `agv`)
ve çökerse yeniden başlar. Programın parçaları:

```mermaid
flowchart LR
    subgraph Pi["Raspberry Pi 4 — python -m rover"]
        WEB["app.py<br/>web sunucusu + ana döngü (50 Hz)"]
        CTRL["control.py<br/>sürüş: öncelik, ivme rampası,<br/>yön tutma PID'i"]
        NAV["nav.py<br/>A* yol planı +<br/>pure pursuit takip"]
        MAP["mapper.py<br/>SLAM haritası +<br/>konum (BreezySLAM)"]
        LID["lidar.py + scanfix.py<br/>LiDAR okuma, düzeltme"]
        IMU["imu.py<br/>jiroskop / yön"]
        ODO["odometry.py<br/>enkoder → hız, yol"]
        ARD["arduino.py<br/>seri protokol"]
    end
    TAR["Tarayıcı<br/>(telefon / PC)"] <-- WebSocket --> WEB
    KOL["F710 kol"] --> CTRL
    WEB --> CTRL
    NAV --> CTRL
    LID --> MAP --> NAV
    IMU --> MAP
    ODO --> MAP
    CTRL --> ARD
    ARD <-- "USB: $M sol,sağ / $T, $C" --> MEGA["Arduino Mega"]
    MEGA --> BTS["2 × BTS7960"] --> MOT["Motorlar"]
    MOT -. enkoder .-> MEGA
```

**Bir sürüş komutunun yolculuğu:**

1. Komut kol, web ya da otonom sürüşten (`nav.py`) gelir. `control.py` hangisinin geçerli olduğuna karar verir.
   Öncelik sırası: kol > web > otonom > ROS. Elle bir müdahale olursa otonom sürüş iptal edilir.
2. Hedef hız **rampadan** geçer. Böylece araç birden kalkmaz, birden dönmez. Kalkış ve dönüş ivmeleri ayrı ayarlanır.
3. Düz giderken IMU ile **yön tutma PID'i** kaymayı düzeltir.
4. Sol ve sağ motor için PWM (−255 … 255) hesaplanır ve saniyede 25 kez Mega'ya gönderilir: `$M,sol,sağ*XOR`.
   Pi ile Mega arasındaki mesaj biçimi `proto.py`'de tanımlı.
5. Mega'dan saniyede 10 kez telemetri (`$T`: batarya, PWM) ve enkoder sayımı (`$C`) gelir.
6. **Güvenlik:** Mega 0,4 sn boyunca komut alamazsa motorları kendisi durdurur. Pi tarafında web sayfası
   kapanırsa ya da kol koparsa araç durur.

**Otonom sürüş (`nav.py`) içeride ne yapıyor?**

1. **Harita → ızgara:** SLAM haritası ~8 cm'lik hücrelere bölünür. Her hücrenin en yakın duvara uzaklığı hesaplanır.
2. **Yasak ve pahalı bölgeler:** duvara aracın yarıçapından (0,45 m) yakın hücreler **yasak**. Bunun üstüne
   güvenlik payı içindeki hücreler **pahalı** sayılır, bu yüzden rota koridorun ortasından gider.
   Bilinmeyen (gri) alan da yasak.
3. **A\*** algoritması bu ızgarada en kısa ve en ucuz yolu bulur. A\* `astar.c`'de yazılı, Pi'de ilk kullanımda
   kendiliğinden derlenir (40 × 40 m'lik harita bilgisayarda ~15 ms, Python sürümü ~300 ms). Derlenemezse aynı algoritmanın Python sürümü kullanılır.
4. Zikzaklı yol, görüş hattı kısaltmasıyla birkaç düz parçaya indirilir.
5. **Pure pursuit:** araç yolda kendinden 0,7 m ilerideki noktaya bakar. Oraya olan açı farkını PID ile dönüş komutuna çevirir.
   Fark büyükse önce yerinde döner, keskin virajdan önce yavaşlar.
6. **Güvenlik:** LiDAR önde 0,6 m içinde bir şey görürse durur. Engel 3 sn içinde kalkmazsa onu da haritaya
   ekleyip etrafından yeni yol arar. Rotadan çok saparsa yeniden planlar. Komuta rağmen ilerlemiyorsa
   (sıkıştı, patinaj) durur.

## 5. Klasörler ve dosyalar

| Yol | Ne var? |
|---|---|
| `rover/app.py` | Ana program: web sunucusu (aiohttp), WebSocket mesajları, tüm parçaları birbirine bağlayan döngü |
| `rover/control.py` | Sürüş kararı: kaynak önceliği, ivme rampaları, yön tutma PID'i, E-STOP |
| `rover/nav.py` | **Otonom sürüş:** ızgara, A\*, yol kısaltma, pure pursuit, engel ve sıkışma kontrolü |
| `rover/astar.c` | A\*'ın hızlı C sürümü (otomatik derlenir) |
| `rover/mapper.py` | SLAM haritası (BreezySLAM), harita kaydet/yükle, lokalizasyon, A/B noktaları |
| `rover/lidar.py`, `rover/scanfix.py` | RPLIDAR / LD06 okuma, demo LiDAR, tarama düzeltme (yön, bozulma) |
| `rover/imu.py` | IMU (ICM20948) okuma, jiroskop kalibrasyonu, yön |
| `rover/odometry.py`, `rover/calib.py` | Enkoder → hız ve yol; enkoder kalibrasyon sihirbazı |
| `rover/arduino.py`, `rover/proto.py` | Mega ile seri haberleşme, port bulma, demo Arduino |
| `rover/gamepad.py` | F710 kol okuma |
| `rover/camera.py`, `rover/tracker.py` | AI kamera, nesne tespiti, takip |
| `rover/tuning.py` | "Sürüş ayarları" penceresindeki ayarların listesi, sınırları ve kaydı |
| `rover/ros_bridge.py`, `ros/` | ROS 2 köprüsü, RViz ve slam_toolbox ayarları |
| `rover/web/` | Web paneli (`index.html`, `app.js`, `style.css`, 3B IMU sayfası `imu.html`) |
| `arduino/agv_mega/` | Mega kodu (`.ino`) ve hazır derlenmiş `.hex` |
| `config.yaml` | **Bütün ayarlar** (pinler hariç): motor yönü, hız sınırı, LiDAR, harita, otonom sürüş |
| `tools/` | Mega'ya kod yükleme, motor testi, IMU testi, uzaktan güncelleme, hotspot |
| `tests/` | Otomatik testler (`pytest`) |
| `install.sh` | Pi'ye ilk kurulum |
| `pi-gonder.ps1` / `pi-gonder.sh` | Kodu PC'den Pi'ye gönderme (Windows / Linux) |
| `vendor/BreezySLAM/` | SLAM kütüphanesi (projeyle birlikte gelir, internet gerekmez) |
| `donanim/elektronik-tutucu/` | İki katlı tutucunun STL, 3MF ve STEP dosyaları, CAD kaynağı, kablo planı |
| `docs/` | Ayrıntılı kullanım kılavuzu, ilk proje tarifi, görseller |

## 6. Otonom sürüş adım adım

1. **Haritala:** web panelinde LiDAR kartında **SLAM haritası** görünümüne geç. Aracı alanın tamamında
   yavaşça gezdir. Haritalamaya başladığın yer haritanın (0,0) noktası olur.
2. **Kaydet:** harita adını yaz → **Kaydet**.
3. **Yükle:** *Kayıtlı haritalar* → **Yükle**. Harita dondurulur. SLAM artık haritayı değiştirmez,
   sadece aracın konumunu bulur ve araç simgesi yeşile döner.
   Araç başlangıç noktasında değilse **Konumu ayarla** → aracın yerine tıkla, baktığı yöne sürükle.
4. **A ve B'yi işaretle:** **A koy** / **B koy** → haritaya tıkla. Tıklayıp **sürüklersen** noktaya
   varış yönü verirsin (haritada ok görünür). Araç varınca o yöne döner, yükleme rampasına hep aynı yönde yanaşır.
5. **Git:** **A'ya git**, **B'ye git**, **A ↔ B mekik** (her noktada bekler) ya da **Buraya git**.
6. **Durdur:** **Otonomu durdur**, **E-STOP** (boşluk tuşu) ya da kola dokunmak yeter.

> ⚠️ **200 kg'lık araç.** İlk denemelerde otonom hızı 0,25'e çek, aracın yanında dur ve
> E-STOP'a hep ulaşabileceğin bir yerde ol. Web sayfası kapanırsa araç durur.

## 7. Sürüş ayarları (PID ve ivme)

Üst çubukta **⚙ Sürüş ayarları**'na tıkla. Değişiklikler **anında** etkili olur.
**Kaydet** ile Pi'ye yazılır (`~/.config/agv/surus_ayar.yaml`) ve PC'den yeni kod gönderince silinmez.
Penceredeki grafik hedef hızı (kesikli) ve rampadan çıkan gerçek hızı (düz) gösterir.

![Sürüş ayarları penceresi](docs/img/web_surus_ayarlari.png)

| Belirti | Ne yapmalı? |
|---|---|
| Kalkışta sarsıyor, yük kayıyor | **Kalkış ivmesi**'ni düşür |
| Dururken yük öne kayıyor | **Fren ivmesi**'ni düşür (ama acil durumda da yavaş durur!) |
| Dönüşe sert giriyor | **Dönüşe giriş**'i düşür |
| Rotada sağa sola yalpalıyor | **Rota Kp**'yi düşür ya da **Bakış mesafesi**'ni artır, sonra **Rota Kd**'yi biraz artır |
| Köşeleri çok geniş alıyor | **Bakış mesafesi**'ni düşür |
| Köşeleri hızlı alıyor | **Virajda hız oranı**'nı düşür |
| Dar kapıdan "yol yok" diyor | Önce **Araç yarıçapı**'nın gerçek değer olduğunu kontrol et, sonra **Güvenlik payı**'nı düşür |
| Elle düz sürerken kayıyor | **Yön tutma Kp**'yi biraz artır |

**Genel kural:** her seferinde **tek bir** değeri değiştir, dene, sonra kaydet.

## 8. Gerçek araca kurulum ve kod gönderme

Pi'nin adı `agv`, kullanıcısı `agv`. Bilgisayarınla aynı ağda olmalı.

**İlk kurulum (bir kez):** projeyi Pi'ye kopyala ve `bash install.sh` çalıştır. Paketler, BreezySLAM,
I²C ve otomatik başlama kurulur. Ayrıntılar kılavuzun §2 bölümünde.

**Kod değişikliğini Pi'ye gönderme:**

- **Windows:** `powershell -ExecutionPolicy Bypass -File pi-gonder.ps1 -Pi agv@agv -Kur`
- **Linux / Mac:** `PI=agv@agv bash pi-gonder.sh`

Pi şifresini sorar. Her seferinde şifre yazmamak için bir kez `pi-gonder.ps1 -AnahtarKur` çalıştır.
Gönderdikten sonra Pi'de `sudo systemctl restart agv`. Panel: **http://agv.local:8080**
(çalışmazsa Pi'nin IP'siyle).

**Mega'ya kod yükleme:** Pi'de `bash ~/agv-pi/tools/arduino-yukle.sh`. Betik orijinal ve klon kartı tanır,
yüklemeyi engelleyen yaygın sorunları kendisi çözer. Otomatik reset çalışmazsa `--elle` ile çalıştır.

**Sık kullanılan komutlar (Pi'de):**

```bash
sudo systemctl restart agv            # programı yeniden başlat (config.yaml değişince şart)
journalctl -u agv -f                  # canlı kayıt (hata ararken)
sudo i2cdetect -y 1                   # IMU görünüyor mu? (68 / 69 olmalı)
bash tools/motor-test.sh              # motorları tek tek dene
```

## 9. Ekip olarak çalışma (Git)

```bash
git clone https://github.com/EnesErdogans/AGV_PROJECT.git
cd AGV_PROJECT
git checkout -b ozellik/kamera-engel      # her iş için yeni dal
# ... kodu değiştir, demo ile dene ...
python -m pytest -q tests                 # testler geçmeli
git add -A
git commit -m "Kamera: cam engel tespiti eklendi"
git push -u origin ozellik/kamera-engel
```

Sonra GitHub'da **Pull Request** aç. Biri kontrol edip `main`'e birleştirir.

**Kurallar:**
- `main` her zaman araçta çalışan sürümdür. Doğrudan `main`'e gönderme, dal + Pull Request kullan.
- Yeni bir ayar eklersen `config.yaml`'a açıklamasıyla yaz. Arayüzden ayarlanacaksa `rover/tuning.py`'deki listeye de ekle.
- Motor ya da otonom sürüş kodunu değiştirdiysen önce **demo**da, sonra **tekerlekler havadayken** dene.
- `config.yaml`'a şifre, Wi-Fi bilgisi ya da başka gizli bir şey yazma. Bu repo herkese açık.
- Davranışı değiştiren her şeye test ekle (`tests/test_nav.py` örneklerine bak).

## 10. Sürümler

| Etiket | Tarih | Neler var? |
|---|---|---|
| [`surum/v4`](../../tree/surum/v4) | 9 Ara 2026 | Enkoder kalibrasyon sihirbazı, hayalet duvar ve harita kayması düzeltmeleri, LiDAR yön tespiti, ROS 2 / RViz |
| [`surum/v5`](../../tree/surum/v5) | 11 Ara 2026 | Kayıtlı haritada **A ↔ B otonom sürüş** (A\* + pure pursuit), mekik modu, ayrı kalkış/dönüş ivmesi, **Sürüş ayarları** penceresi, yeni Mega yükleme betiği |
| [`surum/v5.1`](../../tree/surum/v5.1) | 24 Ara 2026 | Rota iyileştirmeleri: duvara mesafeye göre maliyet (koridor ortası), A\* için C sürümü (~20 kat hızlı), virajdan önce yavaşlama, noktada **varış yönü**, rotadan sapınca yeniden planlama, sıkışma algılama; bu README, elektronik tutucu dosyaları |

Her sürüm ayrı bir dalda durur (`surum/v4`, `surum/v5`, `surum/v5.1`), güncel kod `main`'de.
Eski bir sürümü denemek için `git checkout surum/v4`, iki sürüm arasındaki farkı görmek için
`git diff surum/v4 surum/v5 --stat`.

## 11. Bilinen sorunlar ve yapılacaklar

- [ ] **IMU I²C'de görünmüyor** (kablolar yeniden takıldıktan sonra). Kablo ve pinler kontrol edilecek. IMU olmadan SLAM ve dönüş zayıf kalır.
- [ ] Orijinal Mega takıldı → **enkoder kalibrasyon sihirbazı** yeniden çalıştırılmalı.
- [ ] `robot_radius_m` aracın gerçek ölçüsüyle girilmeli (şu an 0,45 m varsayım).
- [ ] **Kamera ile engel algılama:** LiDAR camı görmüyor. Cam, insan ve palet tespiti otonom sürüşe bağlanacak.
- [ ] Elektronik tutucuya **kapak** tasarımı.
- [ ] Lokalizasyon kalitesi göstergesi (konum ne kadar güvenilir?) ve kayıp konumda otomatik yeniden bulma.
- [ ] Gerçek fabrika haritasında uzun süreli mekik testi.

## 12. Sözlük

| Terim | Anlamı |
|---|---|
| **AGV** | *Automated Guided Vehicle*: kendi kendine giden yük taşıma aracı |
| **SLAM** | *Simultaneous Localization and Mapping*: harita çıkarırken aynı anda haritadaki yerini bulmak |
| **Lokalizasyon** | Hazır haritada aracın nerede olduğunu bulmak (harita değişmez) |
| **LiDAR** | Lazerle 360° mesafe ölçen sensör |
| **IMU / jiroskop** | Aracın ne kadar döndüğünü ölçen sensör |
| **Enkoder / odometri** | Tekerlek dönüşünü sayan sensör; bundan hesaplanan gidilen yol |
| **PID** | Hata → düzeltme formülü. **P** anlık hataya, **I** birikmiş hataya, **D** hatanın değişimine bakar |
| **Rampa / ivme** | Hızın ne kadar çabuk değişebileceği (birim/sn) |
| **A\*** | Izgarada en kısa yolu bulan klasik algoritma |
| **Pure pursuit** | Yolda biraz ilerideki bir noktayı kovalayarak yolu takip etme yöntemi |
| **E-STOP** | Acil durdurma |
| **PWM** | Motor gücünü ayarlayan darbe genişliği (−255 … 255) |
| **ROS 2 / RViz** | Robotik yazılım çatısı ve görselleştirme aracı (bu projede isteğe bağlı) |

---

Sorular için repo sahibi Enes Erdoğan'a (GitHub: EnesErdogans) yaz ya da bir *Issue* aç.
