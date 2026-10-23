"""
QGroundControl bağlantı denemesi — FlightGear ve kart gerekmez.

Keflavík üzerinde yavaşça daire çizen sahte bir araç yayınlar (MavPublisher ile,
uçuştakiyle aynı kod) ve QGC'nin bağlanınca sorduğu her şeyi sayar. QGC açıkken
çalıştırılır; araç haritada görünmeli, hata penceresi açılmamalı.

Çıktıdaki istek sayıları teşhis içindir: QGC bir isteği cevap alamadığında
birkaç kez tekrarlar, tek seferlik istekler cevabın kabul edildiğini gösterir.

Kullanım: python mavlink/qgc_check.py [--sure 30]
"""
import argparse
import math
import os
import sys
import time
from types import SimpleNamespace

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from mavlink import MavPublisher  # noqa: E402
from pymavlink.dialects.v20 import common as mav  # noqa: E402

LAT0, LON0, ALT0 = 63.985, -22.605, 1400.0   # BIKF civarı (FlightGear'ın varsayılan başlangıcı)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sure", type=float, default=30.0)
    args = ap.parse_args()

    pub = MavPublisher()
    r, v = 1500.0, 45.0           # daire yarıçapı [m], hız [m/s]
    w = v / r
    t0 = time.perf_counter()
    tick = 0
    print(f"Sahte arac UDP {pub.addr}'e yayinlaniyor, {args.sure:.0f} s. QGC'de haritaya bak.")
    while tick < args.sure * 100:
        t = tick * 0.01
        a = w * t
        n, e = r * math.sin(a), r * (1 - math.cos(a))
        lat = LAT0 + n / 6_371_000 * 180 / math.pi
        lon = LON0 + e / (6_371_000 * math.cos(math.radians(LAT0))) * 180 / math.pi
        yaw = a % (2 * math.pi)
        roll = math.atan(v * w / 9.81)
        est = SimpleNamespace(roll=roll, pitch=0.03, yaw=yaw, alt=ALT0, vz=0.0, airspeed=v)
        gps = SimpleNamespace(gps_lat_e7=int(lat * 1e7), gps_lon_e7=int(lon * 1e7), gps_alt_m=ALT0,
                              gps_vel_ned=(v * math.cos(yaw), v * math.sin(yaw), 0.0), gps_fix=3)
        pub.update(tick, est, (0.0, 0.0, w), gps, 0.8, engaged=True)
        tick += 1
        while time.perf_counter() < t0 + tick * 0.01:
            time.sleep(0.001)
    pub.close()

    print("\nQGC'den gelen istekler:")
    if not pub.rx_counts:
        print("  hic yok — QGC acik mi, UDP 14550 dinliyor mu?")
    names = {v: k for k, v in vars(mav).items() if k.startswith("MAV_CMD_") and isinstance(v, int)}
    for k, n in sorted(pub.rx_counts.items()):
        if k.startswith("COMMAND_LONG:"):
            parts = k.split(":")
            cmd = int(parts[1])
            k = f"  COMMAND_LONG {names.get(cmd, cmd)}"
            if len(parts) > 2:
                msg_cls = mav.mavlink_map.get(int(parts[2]))
                k += f" -> {msg_cls.msgname if msg_cls else parts[2]}"
        print(f"  {k:55s} {n}")


if __name__ == "__main__":
    main()
