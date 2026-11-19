"""
MPU6050 okuma aracı — gimbal ön denemesi, A aşaması (2026-11-19).

Kartta IMU deneme firmware'i olmalı:
    cd firmware && pio run -e blackpill_f411ce_imu -t upload
Uçuşa dönmek için: pio run -t upload

Kart 100 Hz ham satır yollar (firmware/src/imu_test.c). Bu araç:
  - kartı VID/PID ile bulur, durumunu sorar (WHO_AM_I, aralık),
  - saniyede 5 kez ekrana ivmeölçerden roll/pitch, jiroskop, sıcaklık basar,
  - --kaydet ile ham satırları CSV'ye yazar (data/imu/), Allan için kayıpsız.

roll/pitch yalnız ivmeölçerden: sensör dururken yerçekiminin hangi eksenlere
düştüğüne bakar. Elle eğerken doğru, sallarken (doğrusal ivme varken) bozulur
— tamamlayıcı filtrenin jiroskopla birleştirme sebebi tam olarak bu.

Kullanım:
  python imu_oku.py                     # canlı ekran, Ctrl+C ile çık
  python imu_oku.py --kaydet --sure 60  # 60 s kayıt
  python imu_oku.py --kaydet --sure 7200 --gyro 250   # Allan: 2 saat, kıpırdatma
"""
import argparse
import math
import os
import sys
import time
from datetime import datetime

import serial
import serial.tools.list_ports

VID, PID = 0x0483, 0x5740           # firmware/src/usbd_desc.c ile aynı
ACCEL_LSB_PER_G = 16384.0           # ±2 g
GYRO_LSB = {250: 131.0, 500: 65.5, 1000: 32.8, 2000: 16.4}  # LSB/(°/s)
GYRO_CMD = {250: b"0", 500: b"1", 1000: b"2", 2000: b"3"}
DATA_DIR = os.path.join(os.path.dirname(__file__), "..", "..", "data", "imu")


def find_port():
    for p in serial.tools.list_ports.comports():
        if p.vid == VID and p.pid == PID:
            return p.device
    return None


def temp_c(raw):
    # Veri sayfası: T = raw / 340 + 36,53 °C (çip sıcaklığı, ortam değil)
    return raw / 340.0 + 36.53


def wait_status(ser, timeout=1.0):
    t_end = time.time() + timeout
    while time.time() < t_end:
        line = ser.readline().decode("ascii", "replace").strip()
        if line.startswith("#"):
            return line
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="COM portu (verilmezse VID/PID ile bulunur)")
    ap.add_argument("--gyro", type=int, choices=sorted(GYRO_LSB), default=250,
                    help="jiroskop aralığı, °/s (varsayılan 250; servo denemesinde 1000)")
    ap.add_argument("--kaydet", action="store_true", help="ham satırları data/imu/ altına CSV yaz")
    ap.add_argument("--sure", type=float, default=0, help="saniye (0 = Ctrl+C'ye kadar)")
    args = ap.parse_args()

    port = args.port or find_port()
    if port is None:
        sys.exit("Kart bulunamadı (USB 0483:5740). USB-C veri kablosu takılı mı, IMU firmware'i yüklü mü?")

    ser = serial.Serial(port, 115200, timeout=0.5)
    ser.reset_input_buffer()
    ser.write(GYRO_CMD[args.gyro])          # aralığı ayarlar ve durum döner
    status = wait_status(ser)
    print(f"Port {port}: {status or 'durum gelmedi (eski firmware?)'}")
    if status and "HATA" in status:
        print("Sensör bulunamadı. kod=-1: I2C cevap yok -> kablo (SCL=PB6, SDA=PB7), VCC/GND, AD0 boşta mı?\n"
              "kod=-2: WHO_AM_I tanınmadı (who= değerini not et). Kart saniyede bir yeniden dener.")

    out = None
    path = None
    if args.kaydet:
        os.makedirs(DATA_DIR, exist_ok=True)
        path = os.path.join(DATA_DIR, f"imu_{datetime.now():%Y%m%d_%H%M%S}.csv")
        out = open(path, "w", newline="")
        out.write(f"# {status}\n# gyro_fs_dps={args.gyro} accel_fs_g=2 rate_hz=100 dlpf=3\n")
        out.write("t_us,ax,ay,az,temp,gx,gy,gz\n")
        print(f"Kayıt: {os.path.abspath(path)}")

    glsb = GYRO_LSB[args.gyro]
    t0 = time.time()
    last_print = 0.0
    n = 0
    gaps = 0
    zeros = 0
    prev_t = None
    wrap = 0
    try:
        while args.sure <= 0 or time.time() - t0 < args.sure:
            line = ser.readline().decode("ascii", "replace").strip()
            if not line:
                continue
            if line.startswith("#"):
                print(line)
                continue
            parts = line.split(",")
            if len(parts) != 8:
                continue
            try:
                v = [int(x) for x in parts]
            except ValueError:
                continue
            # Kartın 32 bit µs sayacı ~71,6 dk'da sarar; kayda açılmış hâli gider.
            t = v[0] + wrap
            if prev_t is not None and t < prev_t - 2**31:
                wrap += 2**32
                t += 2**32
            if prev_t is not None and t - prev_t > 15000:
                gaps += 1
                print(f"\n!! KESİNTİ: {(t - prev_t) / 1000:.0f} ms örnek gelmedi (t={time.time() - t0:.1f} s)",
                      flush=True)
            if v[1] == v[2] == v[3] == 0:
                zeros += 1
                if zeros == 1 or zeros % 20 == 0:
                    print(f"\n!! SENSÖR SIFIR OKUYOR (güç kesilip geri geldi?) t={time.time() - t0:.1f} s",
                          flush=True)
            prev_t = t
            n += 1
            if out:
                out.write(",".join([str(t)] + parts[1:]) + "\n")

            now = time.time()
            if now - last_print >= 0.2:
                last_print = now
                ax, ay, az = (x / ACCEL_LSB_PER_G for x in v[1:4])
                gx, gy, gz = (x / glsb for x in v[5:8])
                roll = math.degrees(math.atan2(ay, az))
                pitch = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
                g = math.sqrt(ax * ax + ay * ay + az * az)
                print(f"roll {roll:7.1f}°  pitch {pitch:7.1f}°  |a| {g:5.3f} g   "
                      f"gyro {gx:7.2f} {gy:7.2f} {gz:7.2f} °/s   {temp_c(v[4]):5.1f} °C   "
                      f"örnek {n}  boşluk {gaps}", flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        ser.write(b"?")
        st = wait_status(ser, 0.5)
        ser.close()
        if out:
            out.close()
        dur = time.time() - t0
        print(f"\n{n} örnek / {dur:.1f} s ({n / max(dur, 1e-9):.1f} Hz), >15 ms boşluk {gaps}. Kart: {st}")
        if path:
            print(f"Kayıt: {os.path.abspath(path)}")


if __name__ == "__main__":
    main()
