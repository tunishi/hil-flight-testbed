# WCET kampanyası: rascal110_tum_kayitlar

Kilitli adım, kart STM32F411 @ 96 MHz, DWT. ap = yalnız otopilot adımı (kestirim + kontrol); her kaydın ilk tiki (kartın koşu başı sıfırlaması) hariç.

| kayıt | tik | ap medyan [µs] | ap p99,9 | ap max | en kötü tik |
|---|---|---|---|---|---|
| data/hil/hil_seed42_20261118_191229.csv | 59999 | 29.4 | 37.9 | 37.9 | 43335 |
| data/hil/hil_seed42_20261118_191453.csv | 9999 | 29.4 | 37.9 | 37.9 | 4855 |
| data/hil/hil_seed42_20261118_191854.csv | 19999 | 29.3 | 37.9 | 37.9 | 3685 |
| data/hil/hil_seed42_20261118_192136.csv | 11999 | 29.4 | 37.9 | 37.9 | 7705 |
| data/hil/hil_seed42_20261118_192418.csv | 11999 | 29.4 | 37.9 | 37.9 | 885 |
| data/hil/hil_seed42_20261118_192739.csv | 15999 | 29.4 | 37.9 | 37.9 | 12095 |
| data/hil/hil_seed42_20261130_001416.csv | 13999 | 29.4 | 39.2 | 42.2 | 5865 |
| data/hil/hil_seed42_20261130_001658.csv | 11999 | 29.3 | 41.4 | 42.1 | 7075 |
| data/hil/hil_seed42_20261130_001939.csv | 11904 | 29.4 | 42.4 | 45.3 | 5198 |
| data/hil/hil_seed42_20261130_002300.csv | 15999 | 29.4 | 37.9 | 38.1 | 10165 |
| data/hil/hil_seed42_20261130_002626.csv | 15999 | 28.9 | 37.9 | 38.2 | 12225 |
| data/hil/hil_seed42_20261130_002948.csv | 15422 | 29.4 | 44.8 | 45.2 | 12480 |
| data/sil/sil_seed42_20261118_183320.csv | 59879 | 29.4 | 37.9 | 44.7 | 4110 |
| data/sil/sil_seed42_20261118_183543.csv | 9999 | 29.4 | 37.9 | 37.9 | 1405 |
| data/sil/sil_seed42_20261118_183944.csv | 19999 | 29.3 | 37.9 | 37.9 | 10495 |
| data/sil/sil_seed42_20261118_184226.csv | 11999 | 29.4 | 37.9 | 37.9 | 5005 |
| data/sil/sil_seed42_20261118_184507.csv | 11999 | 29.4 | 37.9 | 37.9 | 5935 |
| data/sil/sil_seed42_20261118_184828.csv | 15999 | 29.4 | 37.9 | 37.9 | 9805 |
| data/sil/sil_seed42_20261129_235457.csv | 13999 | 29.4 | 39.6 | 42.6 | 6045 |
| data/sil/sil_seed42_20261129_235739.csv | 11999 | 29.4 | 41.2 | 42.3 | 6975 |
| data/sil/sil_seed42_20261130_000020.csv | 11999 | 29.4 | 37.9 | 38.4 | 5145 |
| data/sil/sil_seed42_20261130_000341.csv | 15999 | 29.4 | 37.9 | 38.1 | 10165 |
| data/sil/sil_seed42_20261130_000703.csv | 15999 | 29.0 | 38.0 | 38.2 | 14965 |
| data/sil/sil_seed42_20261130_001025.csv | 15999 | 29.4 | 37.9 | 38.4 | 10195 |
| data/hil/hil_seed42_20261201_003749.csv | 45064 | 29.4 | 38.1 | 38.5 | 35135 |
| data/hil/hil_seed42_20261201_110535.csv | 17912 | 29.4 | 42.2 | 42.6 | 7860 |

**Toplam 494160 tik, 26 kayıt.** ap: medyan 29.4 / p99 37.8 / p99,9 42.0 / **max 45.3 µs** (bütçenin %0.45'i), en kötüsü data/hil/hil_seed42_20261130_001939.csv tik 5198.
Koşu başı sıfırlama + ilk adım: 47.8–48.2 µs.
Çerçeve tamam → cevap hazır (USB + çözme + otopilot): medyan 105.3 / max 122.0 µs.
