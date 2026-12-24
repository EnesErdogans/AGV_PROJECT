# Elektronik tutucu (iki katlı, 3D baskı)

LiDAR ve akü dışındaki bütün elektroniği taşıyan iki katlı tutucu. Her kat 200 × 160 mm.
Bambu Lab P1S/P1P tablasına (256 × 256) hariç tutma köşesine değmeden sığar.

| Kat | Üstünde |
|---|---|
| **Alt kat** (şasiye 5 × M5) | Xiaomi 22.5W Power Bank 10000 (yandan kaydırılıp çıkar), 2 × BTS7960, akü/motor kablo yarıkları |
| **Üst kat** (6 kolon üstüne 6 × M3×12) | Raspberry Pi 4 (powerbank'ın tam üstünde), Arduino Mega, IMU cebi, ön ortada AI Camera kulağı |

| Klasör | İçerik |
|---|---|
| `stl/`, `3mf/` | Baskı dosyaları (her kat ayrı) |
| `step/` | CAD'de açmak için (montaj dahil) |
| `cad/` | Kaynak kod (build123d / text-to-cad): `agv_katli.py` tutucu, `agv_gercekci.py` bileşenli görsel montaj |
| `KABLO_PLANI.md` | Kablo geçişleri (G1/G2/G3), kanallar, vida listesi, montaj sırası, baskı ayarları |

**Baskı:** PETG, 0,2 mm katman, 3 duvar, %20 gyroid. Alt katta destek kapalı (alt yüzdeki oluklar
22 mm köprü). Üst katta kamera kulağı delikleri için "yalnızca tabla" desteği yeterli.

**Varsayımlar (gerçek ölçüyle doğrulanmalı):** BTS7960 delik aralığı 43 mm, M5 şasi delikleri örnek konumda.

![Baskı parçaları](../../docs/img/tutucu_baski_parcalari.png)
