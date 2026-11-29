# Kampanya 20261130_002950 — rascal110, HIL

**17 / 26 kriter geçti.** Eşikler `senaryolar/` kopyasında (koşudan önce yazıldı).

| Senaryo | Kriter | Ölçülen | Eşik | Sonuç |
|---|---|---|---|---|
| imu_donmasi (v1) | mutlak_maks roll [41–140 s] | 179 | <= 45 | ❌ KALDI |
| imu_donmasi (v1) | takip_maks irtifa [41–140 s] | 490 | <= 15 | ❌ KALDI |
| imu_donmasi (v1) | toparlanma_s roll olay 1 < 2 ° | 72.50 | <= 60 | ❌ KALDI |
| imu_donmasi (v1) | takip_maks heading (kestirim) [110–140 s] | 5.94 | <= 3 | ❌ KALDI |
| jiro_doygunlugu (v1) | kestirim_maks roll [38–120 s] | 180 | <= 10 | ❌ KALDI |
| jiro_doygunlugu (v1) | mutlak_maks roll [38–120 s] | 180 | <= 35 | ❌ KALDI |
| jiro_doygunlugu (v1) | takip_maks irtifa [38–120 s] | 497 | <= 5 | ❌ KALDI |
| jiro_doygunlugu (v1) | takip_maks heading (kestirim) [90–120 s] | 105 | <= 3 | ❌ KALDI |
| aktuator_kilit (v1) | mutlak_maks roll [40–120 s] | 28.86 | <= 35 | ✅ GEÇTİ |
| aktuator_kilit (v1) | takip_maks irtifa [40–120 s] | 0.66 | <= 10 | ✅ GEÇTİ |
| aktuator_kilit (v1) | asim_yuzde heading (kestirim) olay 1 | 9.24 | <= 25 | ✅ GEÇTİ |
| aktuator_kilit (v1) | takip_maks heading (kestirim) [90–120 s] | 0.48 | <= 3 | ✅ GEÇTİ |
| paket_kaybi (v1) | asim_yuzde irtifa olay 1 | 1.94 | <= 10 | ✅ GEÇTİ |
| paket_kaybi (v1) | oturma_s irtifa olay 1 | 25.44 | <= 40 | ✅ GEÇTİ |
| paket_kaybi (v1) | asim_yuzde heading (kestirim) olay 2 | 1.96 | <= 10 | ✅ GEÇTİ |
| paket_kaybi (v1) | kestirim_maks roll [30–160 s] | 0.95 | <= 5 | ✅ GEÇTİ |
| paket_kaybi (v1) | kestirim_maks pitch [30–160 s] | 0.39 | <= 5 | ✅ GEÇTİ |
| paket_gecikmesi (v1) | asim_yuzde irtifa olay 1 | 2.07 | <= 15 | ✅ GEÇTİ |
| paket_gecikmesi (v1) | oturma_s irtifa olay 1 | 23.93 | <= 45 | ✅ GEÇTİ |
| paket_gecikmesi (v1) | asim_yuzde heading (kestirim) olay 2 | -166 | <= 15 | ✅ GEÇTİ |
| paket_gecikmesi (v1) | takip_rms irtifa [100–160 s] | 98.15 | <= 2 | ❌ KALDI |
| bozuk_crc (v1) | asim_yuzde irtifa olay 1 | 1.84 | <= 10 | ✅ GEÇTİ |
| bozuk_crc (v1) | oturma_s irtifa olay 1 | 26.48 | <= 40 | ✅ GEÇTİ |
| bozuk_crc (v1) | asim_yuzde heading (kestirim) olay 2 | 2.66 | <= 10 | ✅ GEÇTİ |
| bozuk_crc (v1) | kestirim_maks roll [30–160 s] | 2.87 | <= 5 | ✅ GEÇTİ |
| bozuk_crc (v1) | kestirim_maks pitch [30–160 s] | 0.59 | <= 5 | ✅ GEÇTİ |

Kayıtlar:

- `data/hil/hil_seed42_20261130_001416.csv`
- `data/hil/hil_seed42_20261130_001658.csv`
- `data/hil/hil_seed42_20261130_001939.csv`
- `data/hil/hil_seed42_20261130_002300.csv`
- `data/hil/hil_seed42_20261130_002626.csv`
- `data/hil/hil_seed42_20261130_002948.csv`
