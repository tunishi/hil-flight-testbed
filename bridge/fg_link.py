"""
Köprü <-> FlightGear bağlantısı (UDP, generic protocol, metin modu).

  FlightGear -> köprü : flightgear/hil_sensor_out.xml, port 5500, satır başına bir durum
  köprü -> FlightGear : flightgear/hil_ctrl_in.xml,   port 5501, "aileron,elevator,rudder,throttle"

FlightGear kendi saatinde serbest koşar (kilitli adım yapılamadı, Karar 6);
köprü her zaman EN SON gelen durumu kullanır, kuyrukta bekleyen eski satırları
atar. Aksi halde köprü bir kez gecikirse sonsuza kadar geçmişte kalır.
"""
import os
import socket
import xml.etree.ElementTree as ET

PROTOCOL_XML = os.path.join(os.path.dirname(__file__), "..", "flightgear", "hil_sensor_out.xml")

# Alan adları ve sırası tek kaynaktan, protokol XML'inden okunur.
FIELDS = [c.findtext("name") for c in ET.parse(PROTOCOL_XML).getroot().iter("chunk")]

STATE_PORT = 5500
CTRL_PORT = 5501


def parse_line(line: bytes):
    parts = line.decode("ascii", "replace").strip().split(",")
    if len(parts) != len(FIELDS):
        return None
    try:
        return dict(zip(FIELDS, map(float, parts)))
    except ValueError:
        return None


class FgLink:
    def __init__(self, state_port=STATE_PORT, ctrl_addr=("127.0.0.1", CTRL_PORT)):
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx.bind(("0.0.0.0", state_port))
        self.rx.setblocking(False)
        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.ctrl_addr = ctrl_addr
        self.bad_lines = 0
        self.dropped = 0  # okunmadan üzerine yenisi gelen (atlanan) durum satırı

    def close(self):
        self.rx.close()
        self.tx.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def latest(self):
        """Soketteki tüm satırları okur, en sonuncusunu dict olarak döndürür (yoksa None)."""
        last = None
        n = 0
        while True:
            try:
                data = self.rx.recv(4096)
            except BlockingIOError:
                break
            for line in data.splitlines():
                st = parse_line(line)
                if st is None:
                    self.bad_lines += 1
                else:
                    last = st
                    n += 1
        if n > 1:
            self.dropped += n - 1
        return last

    def send_controls(self, aileron, elevator, rudder, throttle):
        line = f"{aileron:.5f},{elevator:.5f},{rudder:.5f},{throttle:.5f}\n"
        self.tx.sendto(line.encode("ascii"), self.ctrl_addr)
