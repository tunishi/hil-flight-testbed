"""
FlightGear <-> Python iki yonlu UDP dogrulama betigi.

Ne yapar:
  1. FlightGear'in gonderdigi durum paketini (port 5500) dinler, ekrana basar.
  2. Her aldiginda, sabit bir aileron komutu (port 5501) FlightGear'a geri yollar.

Kabul kriteri: bu betik calisirken FlightGear penceresindeki ucagin
yatmaya basladigini gormek. Sadece bunu dogruluyoruz -- sensor modeli,
gurultu, ICD yok. Bu bir smoke test.

hil_state_out.xml / hil_ctrl_in.xml'deki alan sirasiyla birebir eslesir.
"""

import socket
import time

# --- ayarlar: start_flightgear.bat'taki portlarla birebir aynı olmalı ---
FG_OUT_PORT = 5500   # FlightGear -> Python (durum)
FG_IN_PORT = 5501    # Python -> FlightGear (kontrol)
FG_HOST = "127.0.0.1"

# hil_state_out.xml'deki chunk sirasi
FIELDS = [
    "t_sim", "roll_deg", "pitch_deg", "heading_deg",
    "p_degps", "q_degps", "r_degps",
    "u_body_fps", "v_body_fps", "w_body_fps",
    "lat_deg", "lon_deg", "alt_ft", "airspeed_kt",
]

# Sabit kontrol komutu: belirgin bir sag yatis gorulsun diye.
# elevator=0, rudder=0, throttle sabit -- sadece aileron devrede.
AILERON_CMD = 0.4
ELEVATOR_CMD = 0.0
RUDDER_CMD = 0.0
THROTTLE_CMD = 0.6


def parse_state_line(line: str):
    parts = line.strip().split(",")
    if len(parts) != len(FIELDS):
        return None
    try:
        values = [float(p) for p in parts]
    except ValueError:
        return None
    return dict(zip(FIELDS, values))


def main():
    recv_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    recv_sock.bind(("0.0.0.0", FG_OUT_PORT))
    recv_sock.settimeout(2.0)

    send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    send_target = (FG_HOST, FG_IN_PORT)

    print(f"Dinleniyor: 0.0.0.0:{FG_OUT_PORT}  (FlightGear'dan durum bekleniyor)")
    print(f"Gonderiliyor: {FG_HOST}:{FG_IN_PORT}  (sabit aileron={AILERON_CMD})")
    print("Cikmak icin Ctrl+C.\n")

    packet_count = 0
    try:
        while True:
            try:
                data, _ = recv_sock.recvfrom(4096)
            except socket.timeout:
                print("2 saniyedir paket gelmedi -- FlightGear calisiyor mu, "
                      "port dogru mu, protocol dosyasi Protocol/ klasorunde mi kontrol et.")
                continue

            line = data.decode("ascii", errors="replace")
            state = parse_state_line(line)
            packet_count += 1

            if state is None:
                print(f"[ham/parse edilemedi] {line!r}")
            else:
                print(
                    f"t={state['t_sim']:7.2f}  "
                    f"roll={state['roll_deg']:7.2f}  "
                    f"pitch={state['pitch_deg']:7.2f}  "
                    f"hdg={state['heading_deg']:6.2f}  "
                    f"p={state['p_degps']:6.2f} q={state['q_degps']:6.2f} r={state['r_degps']:6.2f}  "
                    f"alt={state['alt_ft']:7.1f}ft  "
                    f"vc={state['airspeed_kt']:6.2f}kt"
                )

            # Her alista sabit kontrol komutunu geri yolla.
            cmd_line = f"{AILERON_CMD:.3f},{ELEVATOR_CMD:.3f},{RUDDER_CMD:.3f},{THROTTLE_CMD:.3f}\n"
            send_sock.sendto(cmd_line.encode("ascii"), send_target)

    except KeyboardInterrupt:
        print(f"\nDurduruldu. Toplam {packet_count} paket alindi.")
    finally:
        recv_sock.close()
        send_sock.close()


if __name__ == "__main__":
    main()
