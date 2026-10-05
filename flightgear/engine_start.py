"""
FlightGear c172p motorunu telnet uzerinden calistirir.

Neden gerekli:
- c172p'de komut satirindaki --prop motor ayarlari uçak yuklenirken sifirlaniyor.
- Gaz ve mixture kollari dogrudan current-engine/... ile degil, eksen
  ozellikleri uzerinden kontrol ediliyor (Aircraft/c172p/Nasal/engine.nas):
      current-engine/throttle = (1 - throttle-all) / 2
      current-engine/mixture = (1 - mixture-all) / 2
  Bu yuzden gaz icin throttle-all = 1 - 2*gaz, mixture=1 icin mixture-all = -1.
- Ateslemeyi (magnetos) ve elektrigi (master-bat, master-alt) ayri anahtar
  ozellikleri yonetiyor.

Telnet, start_flightgear.bat icindeki --telnet=5500 ile acilir.

Kullanim (bat dosyasi FlightGear'i actiktan sonra cagirir):
    python engine_start.py
Cikis kodu 0: motor calisiyor. 1: motor calismadi.
"""

import socket
import sys
import time

HOST = "127.0.0.1"
PORT = 5500

THROTTLE = 0.2  # rolanti / hafif gaz; bu degerde motor stabil calisti

SETUP = [
    ("/controls/switches/magnetos", "3"),        # iki manyeto acik
    ("/controls/switches/master-bat", "1"),      # ana batarya (starter icin)
    ("/controls/switches/master-alt", "1"),      # alternatör
    ("/controls/engines/engine/primer", "3"),    # ilk yakit icin primer
    ("/controls/engines/mixture-all", "-1"),     # mixture = 1 (tam zengin)
    ("/controls/engines/throttle-all", str(round(1 - 2 * THROTTLE, 4))),  # gaz = THROTTLE
]


def connect(timeout_s=90):
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        try:
            return socket.create_connection((HOST, PORT), timeout=3)
        except OSError:
            time.sleep(1)
    raise RuntimeError("Telnet baglantisi kurulamadi (FlightGear --telnet=5500 ile acik mi?)")


def read_all(s, wait=0.6):
    s.settimeout(wait)
    buf = b""
    try:
        while True:
            chunk = s.recv(65536)
            if not chunk:
                break
            buf += chunk
    except socket.timeout:
        pass
    return buf.decode(errors="replace").replace("/>", "").strip()


def cmd(s, line):
    s.sendall((line + "\r\n").encode())
    return read_all(s)


def value_of(reply):
    try:
        return float(reply.split("=")[-1].strip(" '()bool double"))
    except ValueError:
        return None


def is_running(s):
    return "'true'" in cmd(s, "get /engines/engine[0]/running")


def wait_until_ready(s, timeout_s=180, min_sim_seconds=25):
    """Telnet acilir ama uçak henuz yuklenmemis olabilir; yukleme bitmeden
    yazilan ayarlar sifirlaniyor. Simulasyon suresi esigini bekle."""
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        v = value_of(cmd(s, "get /sim/time/elapsed-sec"))
        if v is not None and v >= min_sim_seconds:
            return
        time.sleep(1)
    raise RuntimeError("Simulasyon hazir olmadi (elapsed-sec gelmedi)")


def start_engine(s, hold_seconds=3.0, max_seconds=25.0):
    """Starter'i motor 'hold_seconds' boyunca sürekli calisana kadar acik tut."""
    cmd(s, "set /controls/switches/starter true")
    steady_since = None
    t0 = time.time()
    while time.time() - t0 < max_seconds:
        time.sleep(0.5)
        if is_running(s):
            steady_since = steady_since or time.time()
            if time.time() - steady_since >= hold_seconds:
                break
        else:
            steady_since = None
    cmd(s, "set /controls/switches/starter false")
    return steady_since is not None


def main():
    s = connect()
    read_all(s, wait=1.0)  # karsilama mesajini bosalt
    wait_until_ready(s)

    for path, value in SETUP:
        cmd(s, f"set {path} {value}")
    time.sleep(1)

    started = start_engine(s)
    time.sleep(8)
    ok = started and is_running(s)
    print("Motor calisiyor" if ok else "Motor calismadi")
    s.close()
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
