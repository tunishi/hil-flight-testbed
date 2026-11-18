# Senaryolar (kabul kriterleri sürüm 1)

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
