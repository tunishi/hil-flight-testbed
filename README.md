# HIL Uçuş Kontrol Test Altyapısı

Uçuş kontrol yazılımını gerçek uçak olmadan test eden donanım-döngüde
(hardware-in-the-loop) test altyapısı. Bitirme projesi, 2026-27, iki dönem.

Projenin bağlamı, tasarım kararları ve yol haritası: **[`DESIGN.md`](DESIGN.md)**. Tek doğru kaynak orası.

## Ne yapar

FlightGear uçağın fiziğini koşturur ve 3B görüntü verir. Python köprü katmanı
simülatörün temiz durumunu alır, üzerine gerçek sensör hatalarını bindirir ve
USB üzerinden STM32F411 kartına gönderir. Karttaki otopilot (kestirim + kaskad
PID, C ile) ham veriden kendi durum kestirimini yapar, aktüatör komutu üretir;
komut simülatöre döner ve döngü 100 Hz'de kapanır. Aynı C kaynağı PC'de
`ctypes` ile de koşar (SIL).

```
FlightGear ──UDP──► bridge/ (Python: sensör modelleri, arıza enjeksiyonu)
    ▲                    │  USB CDC, ICD çerçeveleri (icd/)
    │                    ▼
    └──── aktüatör ── STM32F411 (firmware/ + autopilot/)
```

## Dizin

| Dizin | İçerik | Durum |
|---|---|---|
| `flightgear/` | Generic protocol XML'leri, başlatma betikleri, UDP köprü testi | çalışıyor |
| `firmware/` | STM32F411 platform katmanı (PlatformIO): saat, USB CDC, ICD çözücü, zaman ölçümü | loopback modu |
| `icd/` | Mesaj tanımları (tek kaynak `messages.yaml`) + C/Python üretimi + çerçeveleme | çalışıyor, testli |
| `bridge/` | Köprü katmanı: karta (`mcu_link.py`) ve FlightGear'a (`fg_link.py`) bağlantı, `transform/`, `sensors/` (hata modelleri), canlı zincir (`tools/chain_demo.py`, `tools/live_view.py`) | çalışıyor, testli |
| `analysis/` | Allan sapması (ileride zamanlama ve kestirim hatası analizi) | başladı |
| `autopilot/` | Donanımdan bağımsız kestirim + kontrol çekirdeği (C), SIL ve HIL aynı kaynak | sırada |
| `data/` | Ham ölçüm kayıtları ve grafikler | |

## Hızlı başlangıç

```bash
pip install -e ".[dev]"
pytest -q                                   # ICD testleri

# Firmware: derle ve ST-Link ile yükle (ICD kodu derlemede üretilir)
pio run -d firmware -t upload

# Kart USB-C ile bağlıyken: uçtan uca ICD loopback + zamanlama ölçümü
python firmware/tools/icd_loopback.py
```

Donanım bağlantısı: kart USB-C'den beslenir ve PC'ye sanal seri port olarak
görünür; ST-Link yalnız SWDIO, SWCLK ve GND ile bağlanır (3.3V bağlanmaz).
