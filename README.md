# HIL Uçuş Kontrol Test Standı

Donanım-döngüde (hardware-in-the-loop) uçuş kontrol yazılımı test standı.
Bitirme projesi, 2026-27, iki dönem.

Projenin bağlamı, tasarım kararları ve yol haritası: **[`DESIGN.md`](DESIGN.md)** — tek doğru kaynak budur.

## Ne yapar

PC'de bir uçağın 6-DOF modeli koşar, ham sensör verisi üretir, seri hat üzerinden
STM32F411 kartına yollar. Karttaki otopilot (kestirim + kaskad PID, C ile) aktüatör
komutu üretir, komut simülasyona döner, döngü kapanır. Aynı C kaynağı PC'de `ctypes`
ile de koşar (SIL).

```
sim/ (Python 6-DOF)  ──ham sensör──►  autopilot/ (C: kestirim + PID)
       ▲                                      │
       └────────────  aktüatör  ◄─────────────┘
       │
       └── UDP telemetri ──►  gcs/ (PyQt6)
```

## Dizin

| Dizin | İçerik |
|---|---|
| `sim/` | 6-DOF model, sensör modelleri, rüzgar, arıza enjeksiyonu, SIL döngüsü |
| `autopilot/` | Donanımdan bağımsız kestirim + kontrol çekirdeği (C). SIL ve HIL aynı kaynak. |
| `firmware/` | STM32F411 platform katmanı (PlatformIO) |
| `gcs/` | PyQt6 yer istasyonu (ayrı süreç, UDP ile beslenir) |
| `icd/` | Mesaj tanımları (tek kaynak) + C/Python üretimi + doküman |
| `analysis/` | Trim, lineerleştirme, özmod analizi, Allan varyansı |
| `tests/` | Senaryo tanımları (YAML), otomatik koşum |
| `data/` | Ham kayıtlar + seed'ler (replay), üretilen grafikler |
| `docs/` | Mimari, zamanlama, donanım, kurulum notları |

## Hızlı başlangıç

Kurulum adımları: [`docs/setup.md`](docs/setup.md)

```bash
# Python tarafı
python -m venv .venv && .venv\Scripts\activate      # Windows
pip install -e ".[dev,gcs]"
pytest -q

# Otopilot çekirdeği (SIL için paylaşılan kütüphane)
cmake -S . -B build -DBUILD_TESTING=ON
cmake --build build
ctest --test-dir build --output-on-failure

# Firmware (bahar dönemi, yol haritası 10a)
pio run -d firmware
```

## Durum

İskelet kuruldu. Modüller boş; her biri yol haritasındaki (`DESIGN.md`) ilgili
adımda doldurulacak. `TODO(yol haritası N)` yorumları bunu işaretler.
