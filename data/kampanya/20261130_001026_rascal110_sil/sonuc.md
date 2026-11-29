# Kampanya 20261130_001026 — rascal110, SIL

**17 / 26 kriter geçti.** Eşikler `senaryolar/` kopyasında (koşudan önce yazıldı).

| Senaryo | Kriter | Ölçülen | Eşik | Sonuç |
|---|---|---|---|---|
| imu_donmasi (v1) | mutlak_maks roll [41–140 s] | 179 | <= 45 | ❌ KALDI |
| imu_donmasi (v1) | takip_maks irtifa [41–140 s] | 494 | <= 15 | ❌ KALDI |
| imu_donmasi (v1) | toparlanma_s roll olay 1 < 2 ° | 89.05 | <= 60 | ❌ KALDI |
| imu_donmasi (v1) | takip_maks heading (kestirim) [110–140 s] | 4.39 | <= 3 | ❌ KALDI |
| jiro_doygunlugu (v1) | kestirim_maks roll [38–120 s] | 180 | <= 10 | ❌ KALDI |
| jiro_doygunlugu (v1) | mutlak_maks roll [38–120 s] | 180 | <= 35 | ❌ KALDI |
| jiro_doygunlugu (v1) | takip_maks irtifa [38–120 s] | 501 | <= 5 | ❌ KALDI |
| jiro_doygunlugu (v1) | takip_maks heading (kestirim) [90–120 s] | 180 | <= 3 | ❌ KALDI |
| aktuator_kilit (v1) | mutlak_maks roll [40–120 s] | 24.95 | <= 35 | ✅ GEÇTİ |
| aktuator_kilit (v1) | takip_maks irtifa [40–120 s] | 0.56 | <= 10 | ✅ GEÇTİ |
| aktuator_kilit (v1) | asim_yuzde heading (kestirim) olay 1 | 2.98 | <= 25 | ✅ GEÇTİ |
| aktuator_kilit (v1) | takip_maks heading (kestirim) [90–120 s] | 0.53 | <= 3 | ✅ GEÇTİ |
| paket_kaybi (v1) | asim_yuzde irtifa olay 1 | 1.94 | <= 10 | ✅ GEÇTİ |
| paket_kaybi (v1) | oturma_s irtifa olay 1 | 25.42 | <= 40 | ✅ GEÇTİ |
| paket_kaybi (v1) | asim_yuzde heading (kestirim) olay 2 | 1.97 | <= 10 | ✅ GEÇTİ |
| paket_kaybi (v1) | kestirim_maks roll [30–160 s] | 0.98 | <= 5 | ✅ GEÇTİ |
| paket_kaybi (v1) | kestirim_maks pitch [30–160 s] | 0.40 | <= 5 | ✅ GEÇTİ |
| paket_gecikmesi (v1) | asim_yuzde irtifa olay 1 | 2.21 | <= 15 | ✅ GEÇTİ |
| paket_gecikmesi (v1) | oturma_s irtifa olay 1 | 23.88 | <= 45 | ✅ GEÇTİ |
| paket_gecikmesi (v1) | asim_yuzde heading (kestirim) olay 2 | -150 | <= 15 | ✅ GEÇTİ |
| paket_gecikmesi (v1) | takip_rms irtifa [100–160 s] | 65.56 | <= 2 | ❌ KALDI |
| bozuk_crc (v1) | asim_yuzde irtifa olay 1 | 1.89 | <= 10 | ✅ GEÇTİ |
| bozuk_crc (v1) | oturma_s irtifa olay 1 | 25.12 | <= 40 | ✅ GEÇTİ |
| bozuk_crc (v1) | asim_yuzde heading (kestirim) olay 2 | 2.04 | <= 10 | ✅ GEÇTİ |
| bozuk_crc (v1) | kestirim_maks roll [30–160 s] | 1.00 | <= 5 | ✅ GEÇTİ |
| bozuk_crc (v1) | kestirim_maks pitch [30–160 s] | 0.36 | <= 5 | ✅ GEÇTİ |

Kayıtlar:

- `data/sil/sil_seed42_20261129_235457.csv`
- `data/sil/sil_seed42_20261129_235739.csv`
- `data/sil/sil_seed42_20261130_000020.csv`
- `data/sil/sil_seed42_20261130_000341.csv`
- `data/sil/sil_seed42_20261130_000703.csv`
- `data/sil/sil_seed42_20261130_001025.csv`
