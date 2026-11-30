# Yer istasyonu (gcs/)

Kendi yer istasyonumuz (DESIGN.md, Karar 9): QGroundControl'ün göstermediği her şey.
Harita QGC'de kalır (köprü MAVLink yayınlar).

Çalıştır: `python gcs/app.py` ya da `gcs\yer_istasyonu.bat` (çift tıkla).

Uçuş yer istasyonundan başlatılır: **Uçuş** sekmesi → ne (serbest uçuş ya da tek senaryo), uçak, SIL/HIL, süre → **Uçuşu başlat**. "FlightGear + QGC'yi aç, pencereleri diz" işaretliyse önce `bridge/tools/demo_hazirla.py --gcs` koşar: FG kapalıysa seçili uçakla açılır ve sahnenin yüklenmesi beklenir, QGC yeniden başlatılır (Comms Lost tuzağı), pencereler dizilir (sol üst FG, sol alt QGC, sağda yer istasyonu); HIL'de kart takılı değilse hiçbir şey açılmaz. Bastıktan otopilotun devreye girmesine ~60 s.

- **Serbest uçuş:** `sil_fly.py --sure S` (0 = Bitir'e kadar). Olayları uçuşta sen verirsin.
- **Senaryo:** `tests/kosucu.py <ad> --mavlink` (tek senaryoluk kampanya): süre, seed ve olaylar YAML'dan, kendiliğinden biter, sonunda GEÇTİ/KALDI ve kampanya klasörü `data/kampanya/`.

Süreçleri `gcs/runner.py` yönetir; Uçuş ve Senaryolar sekmesi aynı nesneyi paylaşır, aynı anda tek koşu. Görünüm `gcs/theme.py`, uçak ekranları `gcs/pfd.py`.

## Sekmeler

| Sekme | Ne yapar |
|---|---|
| **Uçuş** | Uçuşu başlatır (yukarıda). Köprünün yayınını (UDP 5600) **iki uçak ekranında** gösterir: solda kartın kestirimi (otopilotun "gördüğü"), sağda FlightGear'ın gerçeği; yapay ufuk, yatış ölçeği, hız/irtifa/heading şeritleri, macenta işaret = otopilotun hedefi. Arızada iki ekranın ayrışması doğrudan görünür. Altta dört grafik (irtifa, heading, yatış, kestirim hatası; gerçek ↔ kestirim ↔ hedef); kırmızı bant: kart kopuk, sarı: yeniden hizalama, mor: arıza. Soldan köprüye **emir** (UDP 5602): hedef adımı, dört hızlı arıza düğmesi (jiro bias +2 °/s, GPS kaybı 10 s, IMU donması 3 s, paket kaybı %5), "diğer arızalar" katlanır formu (sekiz tür, değer/eksen/süre), uçuşu bitir. Komut satırından başlatılan uçuş da burada görünür. |
| **Senaryolar** | `tests/senaryolar/*.yaml` listesi; olaylar ve kabul kriterleri. İşaretlileri `tests/kosucu.py` ile SIL ya da HIL'de koşturur (kampanya), GEÇTİ/KALDI tablosunu gösterir. FlightGear açık olmalı. Koşum günlüğü katlanır. |
| **Kayıtlar** | `data/sil`, `data/hil` uçuşları ve `data/kampanya` sonuçları. Uçuş açılınca tamamı çizilir; imleç (sürükle ya da kaydırıcı) ve oynatma (1–20×). Senaryoyla uçulmuş kayıtta kriterler kayıttan yeniden hesaplanır (`tests/kriterler.py`, kosucu ile aynı hesap). Kampanya satırına çift tık → o uçuş açılır. |

## Kurallar

- **Seri porta dokunmaz.** Yalnız köprünün yayınını dinler, emirleri köprüye yollar; kartla konuşan tek süreç köprüdür. Yer istasyonunu kapatmak uçuşu etkilemez.
- **Emir = senaryo olayı.** Köprü (`sil_fly.py`, `gcs_commands`) gelen emri o anki zamanla senaryoya olay olarak ekler. Böylece kayıt başlığındaki `olaylar` alanına düşer ve replay/değerlendirme onu görür. Arıza köprünün sensör modelinde bindirilir (Karar 2); kart habersizdir.
- Senaryo kaydına uçuşta ek emir verilmişse Kayıtlar sekmesi kriter sonucunun yanına "senaryonun kendisi değil" uyarısı yazar.
- Test kampanyası yine `tests/kosucu.py`'dir; arayüz yalnız onu çağırır (komut satırıyla aynı çıktı, `data/kampanya/`).

## Emir biçimi (UDP 5602, JSON)

```
{"cmd": "altitude_step", "value": 50}        # m   (heading_step: °, airspeed_step: m/s)
{"cmd": "gyro_bias", "value": 2, "axis": "roll"}   # °/s, kalıcı, art arda verilirse toplanır
{"cmd": "gps_loss", "duration": 10}          # s
{"cmd": "stop"}                              # uçuşu bitir, kayıt yazılır
```

## Bilinen sınırlar

- `demo_view.py` / `live_view.py` ile aynı anda açılmaz (ikisi de UDP 5600'ü dinler).
- Hedef adımları otopilot devredeyken uygulanır (köprünün kuralı).
- Kopma süresi emri (kart kaybını yazılımla taklit) yok; kablo elle çekilir.
