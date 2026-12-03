# Senaryolar (kabul kriterleri sürüm 2)

Her dosya: olay listesi + kabul kriterleri. Biçim `bridge/scenario.py`, metrikler `tests/kriterler.py`.
Koşum: `python tests/kosucu.py --ucak rascal110` (hepsi) ya da dosya adı vererek.

**Kural:** eşikler koşudan önce yazılır, sonuca bakılarak değiştirilmez. Bir eşik
değişecekse `criteria_version` artırılır, gerekçe aşağıya yazılır ve kampanya
baştan koşulur. Her kampanya klasörü (`data/kampanya/...`) o an kullanılan
senaryo dosyalarının kopyasını taşır.

Senaryolar uçaktan bağımsızdır: adımlar göreli, başlangıç hâli tezgâhın sabit
başlangıcı (yön 90°, uçağın düz uçuş hızı; `aircraft/<ad>.yaml` bench).
Zamanlar kayıt başından saniye; otopilot 6. s'de devreye girer.

## Sürüm 1 (2026-11-18, ilk kampanyadan önce)

Eşikler küçük bir İHA otopilotundan beklenecek gereksinim düzeyinde, yuvarlak
değerler; ölçülmüş sonuçlara uydurulmadı. Heading için iki ayrı kriter var:
kestirime göre (kontrolcünün işi) ve gerçeğe göre (manyetometre kalibrasyon
artığı dahil, bilinen ~−7…+9°; bu yüzden gevşek).

## Sürüm 1 eklemeleri: kalan arıza türleri (2026-11-29, ilk koşudan önce)

Altı yeni senaryo, her biri bir arıza türü (`bridge/scenario.py` başındaki tablo:
arızanın nerede bindirildiği). Eşiklerin gerekçesi:

- **imu_donmasi:** donma dönüş girişine denk getirildi (en kötü an: yatış hızı
  en büyük). Kestirimin bozulması beklenir, ölçülen "uçak kaybedilmedi mi":
  gerçek yatış ≤ 45° (Rascal'ın dönüş sınırı 25°'nin yaklaşık iki katı), irtifa
  sapması ≤ 15 m, roll kestirimi 60 s içinde 2°'ye dönsün, sonda heading tutulsun.
- **jiro_doygunlugu:** ±10 °/s, dönüş girişindeki yatış hızının altında;
  ivmeölçer düzeltmesi kestirimi 10°'nin içinde tutmalı.
  *Düzeltme (2026-11-30, ilk koşudan sonra, eşik değişmedi):* yazarken dönüş
  girişindeki yatış hızı ~15–20 °/s sanılmıştı, ölçülmemişti. Kayıtta Rascal'ın
  +30° dönüş girişi 55–72 °/s (`sil_seed42_20261129_235739`); ±10 °/s sınır
  bu uçak için beklenenden çok daha serttir. MPU6050'nin en dar aralığı
  ±250 °/s, yani senaryo gerçek bir yanlış ayarın değil kasıtlı bir zorlamanın
  karşılığıdır.
- **aktuator_kilit:** aileron düz uçuşta kilitlenir (kilit değeri trim civarı);
  kilitliyken dönüş istenir. Sınanan: kilit açılınca roll halkasında biriken
  integralin sıçraması (aşım ≤ %25, gerçek yatış ≤ 35°).
- **paket_kaybi / bozuk_crc:** %5, irtifa_adim ve heading_donus ile aynı eşikler
  (%10 aşım, 40 s oturma); tutum kestirimi 5° içinde. Kart kaybolan tikte adım
  atmaz (dt sabit 10 ms), kestirimin zamanı o kadar geri kalır.
- **paket_gecikmesi:** 50 ms, döngü periyodunun 5 katı; aşım payı %15'e, oturma
  45 s'ye gevşetildi (gecikme faz payını yer, bu beklenen).

## Bilinen metrik zayıflığı (2026-11-30)

`asim_yuzde` yalnız üst sınırla bakılıyor: uçak adımın ters yönüne giderse aşım
negatif çıkar (ör. −150 %) ve "≤ eşik" kriteri GEÇTİ sayılır
(`paket_gecikmesi`, ilk SIL kampanyası). Böyle bir uçuşta başka kriterler
(irtifa takibi) KALDI verdiği için sonuç yanıltmadı, ama metrik düzeltilmeli
(adım yönünde ilerleme yoksa KALDI). Düzeltme criteria_version 2 ile yapıldı.

## Sürüm 2 (2026-12-03): yalnız `asim_yuzde` tanımı, eşik değişmedi

`asim_yuzde`: yanıt adımın %90'ına hiç varmadıysa değer ∞ (KALDI); hedefi
geçmeyen yanıtın aşımı 0 (önceden negatif yazılıyordu). `yukselme_s` zaten aynı
kuralla ∞ veriyordu, iki metrik artık tutarlı. Hiçbir eşik değişmedi. Sürüm 1
kampanyaları yeni tanımla uçmadan yeniden değerlendirildi
(`kosucu.py --degerlendir`); farkı `docs/rapor_icin_degisiklikler.md`'de.

## Sürüm 2 eklemesi: heading_180 (2026-12-03, ilk koşudan önce)

Geliştiricinin elle uçuşunda (`hil_seed42_20261201_003749`, 345. s) 180°'lik
heading adımında dış halkanın roll komutu ~1 s içinde 7 kez +25° ↔ −25° gidip
geldi; `cascade.c`'ye dönüş yönü kilidi eklendi. Senaryo bunu sınar:

- **yon_degisimi (yeni metrik):** dönüş girişinde (40–60 s) roll komutu hiç yön
  değiştirmemeli (|komut| > 5° tikleri arasında). Dönüş ~17 s sürer (25° yatış,
  25 m/s ≈ 10 °/s); pencere bitişe yaklaşmayı içermez.
- **heading (kestirim) 100–130 s ≤ 3°:** dönüş bitip oturmuş olmalı.
- **yatış ≤ 35°, irtifa ≤ 10 m:** 180° uzun bir dönüş; 30°'lik adımdakinden (5 m)
  gevşek, çünkü ~20 s 25° yatışta kalınır.
- Aşım/oturma kullanılmadı: ±180° adımda adımın yönü tanımsız.
