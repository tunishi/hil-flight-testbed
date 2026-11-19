"""
Gimbal taklidi: FlightGear'daki uçağın GERÇEK roll/pitch'ini gimbale verir,
gimbal üstündeki MPU6050'nin ölçtüğü açıyı yanına yazar ve kaydeder.

Gösteri, yalnız SIL (kart IMU/servo firmware'inde; otopilot PC'de):
  1) cd firmware && pio run -e blackpill_f411ce_imu -t upload   (zaten yüklüyse gerekmez)
  2) python bridge/tools/gimbal_taklit.py                         (bu pencere)
  3) python bridge/tools/sil_fly.py --ucak rascal110 --gimbal ... (SIL uçuşu)

Kalibrasyon bridge/gimbal/kalibrasyon.yaml'dan (firmware/tools/gimbal_panel.py).
Açılar ±--sinir derecede kırpılır (varsayılan 25°; gimbal ve SG90 sınırı).
Uçuş bitince ya da Ctrl+C ile servolar kalibrasyonun ortasına döner ve bırakılır.

Kayıt: data/gimbal/taklit_<zaman>.csv — her satır: uçağın tutumu, servo
komutu, sensörün ölçtüğü platform tutumu. Komut → ölçüm farkı servonun
gecikmesini, boşluğunu ve eksen hatasını bir arada gösterir.

Dürüst çerçeve: SG90 ~5 Hz bant, ~3-4° boşluk (2026-11-19 ölçümü). Bu bir
konsept gösterimi; ivmeölçer servonun kendi hareketinin ivmesini de görür.
"""
import argparse
import csv
import json
import math
import os
import socket
import sys
import time
from datetime import datetime

import numpy as np
import serial
import serial.tools.list_ports

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO)
from bridge.gimbal import Gimbal, MeasureCF  # noqa: E402

VID, PID = 0x0483, 0x5740
PORT = 5601
ACCEL_LSB_PER_G = 16384.0
GYRO_LSB = 32.8     # ±1000 °/s
DATA_DIR = os.path.join(REPO, "data", "gimbal")


def find_port():
    for p in serial.tools.list_ports.comports():
        if p.vid == VID and p.pid == PID:
            return p.device
    return None


def read_samples(ser, rx):
    """Seri hattaki tam satırları çözer: [(t_us, accel_g, gyro_dps, ham), ...], kalan bayt."""
    rx += ser.read(ser.in_waiting or 1)
    *lines, rx = rx.split(b"\n")
    out = []
    for raw in lines:
        parts = raw.decode("ascii", "replace").strip().split(",")
        if len(parts) != 8:
            continue
        try:
            v = [int(x) for x in parts]
        except ValueError:
            continue
        a = np.array(v[1:4], dtype=float) / ACCEL_LSB_PER_G
        # Sensör yeniden başlayıp uykuda sıfır okuyorsa (kablo teması) örnek
        # geçersiz; firmware de bunu yakalayıp sensörü yeniden kurar.
        if np.linalg.norm(a) < 0.3:
            continue
        out.append((v[0], a, np.array(v[5:8], dtype=float) / GYRO_LSB, v))
    return out, rx


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sinir", type=float, default=25.0, help="roll/pitch kırpma, derece (varsayılan 25)")
    ap.add_argument("--on-ters", action="store_true",
                    help="gimbale öbür taraftan bakıyorsan: roll ve pitch işaretini çevir")
    ap.add_argument("--kayit-yok", action="store_true")
    ap.add_argument("--sure", type=float, default=0, help="saniye sonra kendiliğinden bit (0 = Ctrl+C)")
    ap.add_argument("--deneme", action="store_true",
                    help="FlightGear'sız: uçak yerine yavaş sinüs (roll ±20° 0,1 Hz, pitch ±10° 0,07 Hz)")
    args = ap.parse_args()

    gim = Gimbal(limit_deg=args.sinir, front_flip=args.on_ters)
    port = find_port()
    if port is None:
        sys.exit("Kart bulunamadı (USB 0483:5740). IMU firmware'i yüklü mü?")
    ser = serial.Serial(port, 115200, timeout=0)
    ser.reset_input_buffer()
    ser.write(b"2")   # ±1000 °/s

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("127.0.0.1", PORT))
    sock.setblocking(False)

    c_r, c_p = gim.cal["roll"]["center_us"], gim.cal["pitch"]["center_us"]
    ser.write(f"P{c_r} {c_p}\n".encode())   # ortadan başla

    # Jiroskobun sıfır kayması (bu sensörde x ≈ −9,7 °/s): servolar ortada
    # dururken 2 s ortalama. Filtre bunu çıkarmazsa açı saniyede ~10° kayar.
    cf = MeasureCF(gim, tau_s=1.0)
    print("Jiroskop sıfırı ölçülüyor (3 s), gimbale dokunma ...")
    rx = b""
    gyros = []
    t_end = time.time() + 3.0
    while time.time() < t_end:
        samples, rx = read_samples(ser, rx)
        if time.time() > t_end - 2.0:   # ilk 1 s servo ortaya otursun
            gyros += [s[2] for s in samples]
        time.sleep(0.005)
    if len(gyros) < 100:
        sys.exit("Sensörden veri gelmiyor.")
    cf.set_bias(np.mean(gyros, axis=0))
    print(f"  sıfır kayması {np.round(cf.bias, 2)} °/s ({len(gyros)} örnek), "
          f"dururken gürültü {np.round(np.std(gyros, axis=0), 2)} °/s")

    out = writer = None
    if not args.kayit_yok:
        os.makedirs(DATA_DIR, exist_ok=True)
        path = os.path.join(DATA_DIR, f"taklit_{datetime.now():%Y%m%d_%H%M%S}.csv")
        out = open(path, "w", newline="")
        out.write(f"# kalibrasyon {gim.cal['tarih']}, sinir {args.sinir}, on_ters {int(args.on_ters)}\n")
        writer = csv.writer(out)
        out.write(f"# jiro sifir kaymasi (sensor ekseni, deg/s) {' '.join(f'{b:.4f}' for b in cf.bias)}; "
                  f"olc_* yalniz ivmeolcer, cf_* tamamlayici filtre (tau 1 s); gyro ham LSB, 32,8 LSB/(deg/s)\n")
        writer = csv.writer(out)
        writer.writerow(["pc_t", "sim_t", "sim_roll", "sim_pitch", "us_roll", "us_pitch", "kirpildi",
                         "kart_t_us", "ax", "ay", "az", "gx", "gy", "gz", "olc_roll", "olc_pitch",
                         "cf_roll", "cf_pitch"])
        print(f"Kayıt: {path}")
    print(f"UDP {PORT} dinleniyor; sil_fly.py --gimbal ile uçuşu başlat. Ctrl+C ile çık.")

    sim = None          # (sim_t, roll, pitch)
    cfv = (0.0, 0.0)
    prev_t_us = None
    cmd = (c_r, c_p, False)
    last_print = 0.0
    last_pkt = None
    n_cmd = 0
    t_start = time.time()
    try:
        while args.sure <= 0 or time.time() - t_start < args.sure:
            # --- simülasyondan en yeni tutum ---
            got = None
            while True:
                try:
                    data, _ = sock.recvfrom(65535)
                except (BlockingIOError, ConnectionResetError):
                    break
                msg = json.loads(data)
                if msg.get("bitti"):
                    print("\nUçuş bitti.")
                    raise KeyboardInterrupt
                got = msg
            if args.deneme and (last_pkt is None or time.time() - last_pkt >= 0.02):
                t = time.time() - t_start
                got = {"t": t, "roll": 20.0 * math.sin(2 * math.pi * 0.1 * t),
                       "pitch": 10.0 * math.sin(2 * math.pi * 0.07 * t)}
            if got is not None:
                sim = (got["t"], got["roll"], got["pitch"])
                cmd = gim.pulses(sim[1], sim[2])
                ser.write(f"P{cmd[0]} {cmd[1]}\n".encode())
                n_cmd += 1
                last_pkt = time.time()

            # --- sensör ---
            samples, rx = read_samples(ser, rx)
            for t_us, a, g, v in samples:
                dt = 0.01 if prev_t_us is None else ((t_us - prev_t_us) % 2**32) * 1e-6
                prev_t_us = t_us
                cfv = cf.update(a, g, min(dt, 0.1))
                r, p = gim.measured(a)
                if writer and sim is not None:
                    writer.writerow([f"{time.time():.4f}", f"{sim[0]:.3f}", f"{sim[1]:.3f}", f"{sim[2]:.3f}",
                                     cmd[0], cmd[1], int(cmd[2]), *v[0:4], *v[5:8], f"{r:.3f}", f"{p:.3f}",
                                     f"{cfv[0]:.3f}", f"{cfv[1]:.3f}"])

            now = time.time()
            if now - last_print >= 0.25 and prev_t_us is not None:
                last_print = now
                mr, mp = cfv
                if sim is None or now - last_pkt > 1.0:
                    print(f"\r  simülasyon bekleniyor ...  sensör roll {mr:+6.1f}° pitch {mp:+6.1f}°        ",
                          end="", flush=True)
                else:
                    print(f"\r  uçak roll {sim[1]:+6.1f}° pitch {sim[2]:+6.1f}°  ->  servo {cmd[0]} {cmd[1]} µs"
                          f"{' KIRPILDI' if cmd[2] else '         '}  ->  sensör roll {mr:+6.1f}° pitch {mp:+6.1f}°   ",
                          end="", flush=True)
            time.sleep(0.002)
    except KeyboardInterrupt:
        pass
    finally:
        ser.write(f"P{c_r} {c_p}\n".encode())   # ortaya dön
        time.sleep(0.6)
        ser.write(b"X")
        time.sleep(0.1)
        ser.reset_input_buffer()
        ser.write(b"?")
        time.sleep(0.3)
        st = [ln for ln in ser.read(ser.in_waiting or 1).decode("ascii", "replace").splitlines()
              if ln.startswith("#")]
        print("\nKart:", " | ".join(st))
        ser.close()
        if out:
            out.close()
        print(f"\n{n_cmd} komut. Servolar ortada bırakıldı.")


if __name__ == "__main__":
    main()
