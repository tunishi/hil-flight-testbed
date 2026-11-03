"""
Kart kaybı tezgâh testi — FlightGear gerekmez.

Köprü karta 100 Hz'de sensör çerçevesi yollar (içerik önemsiz, sıfır), kart
aktüatörle cevaplar. Test sırasında kartın USB kablosunu çek / tak ya da reset
tuşuna bas. Araç her kesinti için ölçer:
  - kopmanın fark edilmesi (son cevaptan kaç ms sonra)
  - kartın yeniden bulunup portun açılması (Windows'un aygıtı geri vermesi)
  - ilk cevap (kart açılıp USB'yi kurduktan sonra)
Bu süreler sil_fly.py --hil uçuşundaki "kart kopuk" bandının alt sınırıdır;
uçuşta buna filtrenin yeniden hizalanması (align_time) eklenir.

Kullanım:
  python firmware/tools/kopma_test.py            # q ile biter
  python firmware/tools/kopma_test.py --sure 60
"""
import argparse
import msvcrt
import os
import sys
import time

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO)

import icd  # noqa: E402
from bridge.mcu_link import McuLink  # noqa: E402

PERIOD_S = 0.01
RECONNECT_EVERY_S = 0.3


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--sure", type=float, default=0.0, help="saniye, 0 = q'ya kadar")
    args = ap.parse_args()

    link = McuLink(args.port)
    print(f"kart: {link.port}. Kabloyu cek/tak ya da reset tusuna bas. Bitirmek icin q.")
    seq = 0
    ok = timeout = 0
    last_ok = time.perf_counter()
    t_cut = t_seen = t_open = None
    next_try = 0.0
    events = []
    t0 = time.perf_counter()
    next_t = t0 + PERIOD_S
    try:
        while args.sure <= 0 or time.perf_counter() - t0 < args.sure:
            while time.perf_counter() < next_t:
                pass
            now = time.perf_counter()
            next_t = max(next_t + PERIOD_S, now)  # aşımdan sonra tikler atlanır (Karar 7)
            seq += 1
            if seq % 25 == 0 and msvcrt.kbhit() and msvcrt.getwch().lower() == "q":
                break

            if not link.connected:
                if t_seen is None:
                    t_cut, t_seen = last_ok, now
                    print(f"  {now - t0:7.2f} s  KOPTU — son cevaptan {(now - last_ok) * 1e3:.0f} ms sonra fark edildi")
                if now >= next_try:
                    next_try = now + RECONNECT_EVERY_S
                    t_try = time.perf_counter()
                    if link.reconnect():
                        t_open = time.perf_counter()
                        print(f"  {t_open - t0:7.2f} s  port acildi ({link.port}), kopmadan {t_open - t_cut:.2f} s; "
                              f"arama+acma {(t_open - t_try) * 1e3:.0f} ms")
                continue

            act, rtt = link.exchange(icd.Sensor(seq=seq), PERIOD_S)
            if act is None:
                timeout += 1
                continue
            ok += 1
            if t_open is not None:
                events.append((t_seen - t_cut, t_open - t_cut, now - t_cut))
                print(f"  {now - t0:7.2f} s  ILK CEVAP, kopmadan {now - t_cut:.2f} s "
                      f"(port acildiktan {(now - t_open) * 1e3:.0f} ms sonra)")
                t_cut = t_seen = t_open = None
            last_ok = now
    except KeyboardInterrupt:
        pass
    finally:
        link.close()

    print(f"\ncevap {ok}, zaman asimi {timeout}, kopma {link.disconnects}, yeniden baglanma {link.reconnects}")
    for i, (seen, opened, first) in enumerate(events, 1):
        print(f"  {i}. fark etme {seen * 1e3:.0f} ms | port acik {opened:.2f} s | ilk cevap {first:.2f} s")


if __name__ == "__main__":
    main()
