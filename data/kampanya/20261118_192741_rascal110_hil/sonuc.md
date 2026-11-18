# Kampanya 20261118_192741 — rascal110, HIL

**30 / 30 kriter geçti.** Eşikler `senaryolar/` kopyasında (koşudan önce yazıldı).

| Senaryo | Kriter | Ölçülen | Eşik | Sonuç |
|---|---|---|---|---|
| duz_ucus (v1) | takip_rms irtifa [30–600 s] | 0.27 | <= 2 | ✅ GEÇTİ |
| duz_ucus (v1) | takip_maks irtifa [30–600 s] | 0.52 | <= 5 | ✅ GEÇTİ |
| duz_ucus (v1) | takip_rms hiz [30–600 s] | 0.11 | <= 1 | ✅ GEÇTİ |
| duz_ucus (v1) | takip_maks heading (kestirim) [30–600 s] | 0.57 | <= 3 | ✅ GEÇTİ |
| duz_ucus (v1) | takip_maks heading [30–600 s] | 2.69 | <= 10 | ✅ GEÇTİ |
| duz_ucus (v1) | kestirim_maks roll [30–600 s] | 0.82 | <= 5 | ✅ GEÇTİ |
| duz_ucus (v1) | kestirim_maks pitch [30–600 s] | 0.50 | <= 5 | ✅ GEÇTİ |
| duz_ucus (v1) | kestirim_rms irtifa [30–600 s] | 0.26 | <= 2 | ✅ GEÇTİ |
| gps_kaybi (v1) | kestirim_maks roll [40–100 s] | 0.74 | <= 3 | ✅ GEÇTİ |
| gps_kaybi (v1) | kestirim_maks pitch [40–100 s] | 0.41 | <= 3 | ✅ GEÇTİ |
| gps_kaybi (v1) | takip_maks irtifa [40–100 s] | 0.46 | <= 3 | ✅ GEÇTİ |
| gps_kaybi (v1) | takip_maks heading (kestirim) [40–100 s] | 0.52 | <= 2 | ✅ GEÇTİ |
| gyro_bias (v1) | kestirim_maks roll [40–200 s] | 14.86 | <= 20 | ✅ GEÇTİ |
| gyro_bias (v1) | toparlanma_s roll olay 0 < 2 ° | 54.76 | <= 90 | ✅ GEÇTİ |
| gyro_bias (v1) | takip_maks irtifa [40–200 s] | 1.11 | <= 10 | ✅ GEÇTİ |
| gyro_bias (v1) | takip_maks heading (kestirim) [140–200 s] | 0.65 | <= 5 | ✅ GEÇTİ |
| heading_donus (v1) | asim_yuzde heading (kestirim) olay 0 | 2.44 | <= 10 | ✅ GEÇTİ |
| heading_donus (v1) | oturma_s heading (kestirim) olay 0 | 5.65 | <= 20 | ✅ GEÇTİ |
| heading_donus (v1) | takip_maks heading [70–120 s] | 7.14 | <= 10 | ✅ GEÇTİ |
| heading_donus (v1) | takip_maks irtifa [40–120 s] | 0.53 | <= 5 | ✅ GEÇTİ |
| heading_donus (v1) | kestirim_maks roll [40–120 s] | 0.96 | <= 5 | ✅ GEÇTİ |
| hiz_adim (v1) | yukselme_s hiz olay 0 | 10.24 | <= 20 | ✅ GEÇTİ |
| hiz_adim (v1) | asim_yuzde hiz olay 0 | 4.84 | <= 20 | ✅ GEÇTİ |
| hiz_adim (v1) | oturma_s hiz olay 0 | 14.05 | <= 40 | ✅ GEÇTİ |
| hiz_adim (v1) | takip_maks irtifa [40–120 s] | 0.60 | <= 5 | ✅ GEÇTİ |
| irtifa_adim (v1) | yukselme_s irtifa olay 0 | 18.34 | <= 30 | ✅ GEÇTİ |
| irtifa_adim (v1) | asim_yuzde irtifa olay 0 | 2.08 | <= 10 | ✅ GEÇTİ |
| irtifa_adim (v1) | oturma_s irtifa olay 0 | 23.74 | <= 40 | ✅ GEÇTİ |
| irtifa_adim (v1) | takip_rms irtifa [100–160 s] | 0.31 | <= 2 | ✅ GEÇTİ |
| irtifa_adim (v1) | takip_maks hiz [40–100 s] | 1.26 | <= 3 | ✅ GEÇTİ |

Kayıtlar:

- `data/hil/hil_seed42_20261118_191229.csv`
- `data/hil/hil_seed42_20261118_191453.csv`
- `data/hil/hil_seed42_20261118_191854.csv`
- `data/hil/hil_seed42_20261118_192136.csv`
- `data/hil/hil_seed42_20261118_192418.csv`
- `data/hil/hil_seed42_20261118_192739.csv`
