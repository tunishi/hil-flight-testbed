# Yer istasyonu (gcs/)

Kendi yer istasyonumuz (DESIGN.md, Karar 9): QGroundControl'ün göstermediği her şey.
Harita ve yapay ufuk QGC'de kalır (köprü MAVLink yayınlar).

Çalıştır: `python gcs/app.py` ya da `gcs\yer_istasyonu.bat` (çift tıkla).

## Sekmeler

| Sekme | Ne yapar |
|---|---|
| **Canlı** | Köprünün yayınını (UDP 5600) dinler: irtifa, heading, yatış, hız (gerçek ↔ kestirim ↔ hedef), kumanda, kestirim hatası. Kırmızı bant: kart kopuk, sarı: yeniden hizalama, mor: arıza. Yan panelden köprüye **emir** (UDP 5602): hedef adımı (irtifa/heading/hız), jiro bias, GPS kaybı, uçuşu bitir. |
| **Senaryolar** | `tests/senaryolar/*.yaml` listesi; olaylar ve kabul kriterleri. İşaretlileri `tests/kosucu.py` ile SIL ya da HIL'de koşturur, GEÇTİ/KALDI tablosunu gösterir. "Serbest uçuş": senaryosuz, süresiz uçuş, Canlı sekmeden emirle yönetilir. "FlightGear'ı aç": seçili uçakla. |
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
- Kopma süresi emri ve diğer arıza türleri (IMU donması, doygunluk, aktüatör kilitlenmesi, paket kaybı/gecikmesi, bozuk CRC) hedef (3) ile eklenecek.
