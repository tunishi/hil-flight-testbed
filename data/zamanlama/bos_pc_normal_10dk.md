# Zamanlama: bos_pc_normal_10dk

```
Kayıt: 1 (598 s, 59794 tik); zamanlama sütunlu: 1
  - data\hil\hil_seed42_20261203_181849.csv  (köprü önceliği: normal)

Köprü (PC)
  tik gecikmesi (çizelgeye göre): medyan 0.1 / p99 10.5 / p99,9 101.4 / max 282.1 µs (min 0.1, std 6.0, n 59794)
  tik periyodu: medyan 10000.0 / p99 10010.3 / p99,9 10100.5 / max 10282.0 µs (min 9718.0, std 8.5, n 59790)
  kaçırılan deadline (atlanan tik): 0 tik, 0 olay
  FlightGear donmasında bekleme: 206 tik (deadline değil, dünya durdu)
Hat (USB CDC)
  gidiş-dönüş: medyan 0.53 / p99 0.77 / p99,9 1.29 / max 2.33 ms (min 0.40, std 0.08, n 59794)
  kaçırılan deadline (zaman aşımı, >10 ms): 0 (bilerek düşürülen/bozulan paket 0, kart kopukken 0 tik ayrı)
Kart (STM32F411 @ 96 MHz, DWT)
  paket periyodu: medyan 10001.1 / p99 10061.1 / p99,9 10156.1 / max 10508.4 µs (min 9509.8, std 24.5, n 59790)
    jitter: std 24.5 µs, p1–p99 aralığı 119.5 µs
  otopilot adımı (ap_cyc): medyan 29.4 / p99 37.5 / p99,9 42.0 / max 42.4 µs (min 19.2, std 3.4, n 59793)
    gözlenen WCET 42.4 µs = 10 ms bütçenin %0.42'i
      42.4 µs  hil_seed42_20261203_181849.csv tik 39380
      42.4 µs  hil_seed42_20261203_181849.csv tik 39390
      42.0 µs  hil_seed42_20261203_181849.csv tik 39280
    (koşu başı sıfırlama tiki ayrı: 47.8 µs)
  çerçeve tamam → cevap hazır (USB + çözme + otopilot): medyan 91.4 / p99 113.1 / p99,9 117.9 / max 124.5 µs (min 80.6, std 6.7, n 59794)
```
