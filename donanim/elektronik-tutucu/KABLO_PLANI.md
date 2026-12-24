# AGV İki Katlı Elektronik Tutucu – Kablo ve Montaj Planı

Yön: **+X = aracın önü (kamera tarafı)**, −X = arka, +Y = sol. Her kat 200 × 160 mm, ayrı ayrı basılır.

## Katlar

**ALT KAT** (4 mm, şasiye 5 × M5 ile vidalanır, 6 kolon kat üstünden 42 mm)

- Xiaomi 22.5W Power Bank 10000 (147,8 × 73,9 × 15,3 mm), sol tarafta yatakta durur.
  - Çıkış ucu öne bakar.
  - −Y tarafında 10 mm ray, +Y tarafında 3 mm dudak var. Powerbank'ı çıkarmak için hafif kaldırıp sola (+Y) kaydırman yeterli, üst katı sökmen gerekmez.
  - Alttaki 4 yarıktan geçen 20 mm cırt bantla sabitlenir.
- 2 × BTS7960 (SOL, SAG) sağ tarafta durur. Vida klemensleri −Y kenarına bakar.
  - Klemenslerin önündeki büyük yarıklardan akü ve motor kabloları şasiye iner.
- ENK yarığı: motor enkoder kabloları buradan yukarı çıkar.

**ÜST KAT** (4 mm, kolonlara 6 × M3×12 vidayla bağlanır)

- Raspberry Pi 4 tam powerbank'ın üstünde durur.
  - USB ve Ethernet portları ARKAYA, USB-C önde sol kenara, GPIO içeriye bakar.
- Arduino Mega BTS'lerin üstünde durur. USB-B girişi ARKAYA bakar, Pi'nin USB portlarının yanında.
- IMU cebi K2 kanalının ön ucunda. Kart köpük bantla yapışır, ok yönü = aracın önü.
- AI Camera ön kenarın ortasındaki kulağa (aracın ekseninde) M2 vidalarla bağlanır, lens öne bakar.

## Geçişler (kat arası)

| Geçiş | Yer | Kablo |
|---|---|---|
| **G1** | Üst kat ön sol, powerbank çıkışının üstü | Powerbank → Pi USB-C (≈ 20 cm, 90° USB-C uç önerilir) |
| **G2** | Üst kat ön sağ, Mega'nın önü | Mega → 2 × BTS (RPWM, LPWM, R_EN, L_EN, VCC 5V, GND) + 2 × enkoder (A, B, 5V, GND) |
| **G3** | Üst kat arka sol kenar | Dışarıdan gelen: LiDAR USB, F710 alıcısı (gerekirse uzatma) → Pi USB |

## Kanallar ve bölmeler (üst kat)

- **K1, arka bölme** (≈ 40 mm): Pi USB-A → Mega USB-B kısa kablosu (Mega gücünü buradan alır), LiDAR USB ve F710. Bağ yarıkları var.
- **K2, orta sinyal omurgası**: Pi GPIO ile Mega pin sırası arasında taraklı duvarlar (22 mm duvar, 10 mm boşluk). Kablo istediği boşluktan girip çıkar.
  - IMU I²C hattı (SDA, SCL, 3V3, GND) → Pi GPIO 1/3/5/6.
  - Mega enkoder kesme pinleri (2, 3, 18, 19) → G2.
- **Kamera flex**: Pi CSI soketinden çapraz olarak IMU'nun üstünden geçip öne, kamera kulağının altındaki yarığa gider. Yol ≈ 16–17 cm, standart 200 mm kablo yeter ama pay az. Rahat olsun dersen 300 mm kablo al.

## Alt katta

- BTS başlıklarından çıkan sinyal kabloları BTS'lerin arkasındaki bağ sırasıyla G2'nin altına gider ve oradan yukarı çıkar.
- Güç kabloları (akü, motor) yalnız alt katta ve −Y kenarındaki yarıklarda kalır, sinyal kablolarıyla kesişmez.
- Powerbank çıkışından gelen kablo öndeki bağ noktasıyla G1'e yükselir.

## Montaj sırası

1. Alt katı şasiye M5 ile vidala (üst kat takılınca bu vidalara erişilmez).
2. BTS'leri tak, akü ve motor kablolarını bağla. Powerbank'ı yatağına koyup cırt bantla sabitle.
3. Enkoder ve BTS sinyal kablolarını G2'nin altında topla.
4. Üst katı kolonlara 6 × M3 ile vidala, kabloları G1, G2 ve G3'ten yukarı al.
5. Pi'yi, Mega'yı, IMU'yu ve kamerayı tak, ardından üst kattaki kabloları bağla.

Powerbank'ı şarj etmek için çıkarman gerekmez: giriş portu öne bakıyor. Değiştirmen gerekirse hafifçe kaldırıp sola (+Y) çek.

## Güç akışı

Powerbank → Pi 4 (USB-C) → Mega (USB) → BTS lojik 5V. Motor gücü doğrudan aküden BTS'lere gider. Akü GND'si ile Mega GND'si BTS üzerinden ortaktır.

## Vida listesi

| Yer | Vida | Adet |
|---|---|---|
| Alt kat → şasi | M5 × 12–16 + pul (taban 4 mm, havşa yok) | 5 |
| Üst kat → kolon | M3 × 12 + pul (kendinden kılavuzlu, PETG'ye) | 6 |
| Pi 4 | M2,5 × 6 | 4 |
| Mega | M3 × 6 | 6 |
| BTS7960 | M3 × 6 | 8 |
| AI Camera | M2 × 6 | 4 |

## Baskı

- PETG, 0,2 mm katman, 3 duvar, %20 gyroid dolgu.
- **Alt kat**: kolonlar dik basılır. Alt yüzdeki cırt bant ve kelepçe olukları 22 mm'lik köprüdür. PETG bunu desteksiz basar, desteği KAPALI tut.
- **Üst kat**: kamera kulağındaki M2 delikleri ve flex yarığı için az miktar destek gerekebilir ("Sadece yapı plakası" yeterli).
- İki kat 200 × 160 mm olduğu için P1S tablasında hariç tutma köşesine çarpmaz. Auto-arrange yeterli.

## Varsayımlar

- BTS7960 delik aralığı 43 × 43 mm, soğutucuyla yükseklik ≈ 30 mm.
- Powerbank portları kısa uçta.
- M5 delikleri örnek konumlarda, şasiye göre ölçülmeli.
- IMU cebi 28 × 20 mm.
