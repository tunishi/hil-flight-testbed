# Zamanlama: bos_pc_high_10dk

```
Kayıt: 1 (600 s, 59959 tik); zamanlama sütunlu: 1
  - data\hil\hil_seed42_20261203_180804.csv  (köprü önceliği: high)

Köprü (PC)
  tik gecikmesi (çizelgeye göre): medyan 0.1 / p99 3.1 / p99,9 30.1 / max 178.7 µs (min -0.0, std 2.6, n 59959)
  tik periyodu: medyan 10000.0 / p99 10002.8 / p99,9 10029.8 / max 10178.5 µs (min 9821.4, std 3.7, n 59956)
  kaçırılan deadline (atlanan tik): 0 tik, 0 olay
  FlightGear donmasında bekleme: 41 tik (deadline değil, dünya durdu)
Hat (USB CDC)
  gidiş-dönüş: medyan 0.51 / p99 0.70 / p99,9 0.80 / max 1.74 ms (min 0.40, std 0.06, n 59959)
  kaçırılan deadline (zaman aşımı, >10 ms): 0 (bilerek düşürülen/bozulan paket 0, kart kopukken 0 tik ayrı)
Kart (STM32F411 @ 96 MHz, DWT)
  paket periyodu: medyan 10001.1 / p99 10054.4 / p99,9 10091.6 / max 10208.0 µs (min 9804.1, std 19.9, n 59956)
    jitter: std 19.9 µs, p1–p99 aralığı 104.8 µs
  otopilot adımı (ap_cyc): medyan 29.4 / p99 42.0 / p99,9 42.4 / max 42.4 µs (min 19.2, std 5.3, n 59958)
    gözlenen WCET 42.4 µs = 10 ms bütçenin %0.42'i
      42.4 µs  hil_seed42_20261203_180804.csv tik 23390
      42.4 µs  hil_seed42_20261203_180804.csv tik 52170
      42.4 µs  hil_seed42_20261203_180804.csv tik 29930
    (koşu başı sıfırlama tiki ayrı: 47.8 µs)
  çerçeve tamam → cevap hazır (USB + çözme + otopilot): medyan 92.0 / p99 118.4 / p99,9 118.8 / max 124.4 µs (min 80.7, std 8.4, n 59959)
```
