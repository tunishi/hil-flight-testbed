"""
Replay regresyon testinin verisini gerçek bir SIL uçuş kaydından üretir.

Kayıttaki her tikin çekirdek girdisi (ham sensör örnekleri, hedefler, devreye
alma modu, uçağa giden kumanda) ve uçuş sırasında çekirdeğin ürettiği çıktı
(kestirim + yüzey komutları + ara komutlar) float32 olarak küçük bir .npz
dosyasına yazılır. Beklenen çıktı kayıttan alınır, DLL'den değil; üretmeden
önce şu anki kodun kaydı bit bit yeniden ürettiği doğrulanır. Böylece test
"çekirdek, gerçek bir uçuşta verdiği cevabı aynen veriyor mu" sorusunu sorar.

Çekirdeğin davranışı bilerek değiştirildiyse (kazanç, yeni özellik) test
kırılır; yeni bir SIL uçuşu yapılıp veri bu betikle yeniden üretilir.

Kullanım:
  python autopilot/tests/replay_fixture_uret.py data/sil/sil_seed42_20261208_175701.csv
"""
import argparse
import os
import re
import sys

import numpy as np

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, REPO)

import aircraft  # noqa: E402
from autopilot import sil  # noqa: E402

OUT_DEFAULT = os.path.join(os.path.dirname(__file__), "data", "replay_kalkis.npz")
TIMES = ["imu_t_us", "mag_t_us", "baro_t_us", "pitot_t_us", "gps_t_us"]
SENS = ["p_meas", "q_meas", "r_meas", "ax_meas", "ay_meas", "az_meas",
        "mx_meas", "my_meas", "mz_meas", "baro_meas_pa", "pitot_meas_pa"]
TGT = ["tgt_alt", "tgt_hdg", "tgt_spd"]
CTL = ["ail", "ele", "rud", "thr"]
OUT = ["est_roll", "est_pitch", "est_yaw", "est_alt", "est_vz", "est_airspeed",
       "ail", "ele", "rud", "thr", "roll_cmd", "pitch_cmd"]


def header(path):
    with open(path, encoding="utf-8") as f:
        line = f.readline()
    return dict(re.findall(r"(\w+)=(\S+)", line))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("kayit")
    ap.add_argument("--cikti", default=OUT_DEFAULT)
    args = ap.parse_args()

    import pandas as pd

    meta = header(args.kayit)
    if meta.get("mod") != "sil":
        sys.exit("yalniz SIL kaydi: HIL kaydinin kestirimi kartin libm'iyle hesaplandi")
    ucak = meta.get("ucak", "c172p")
    # round_trip: pandas'ın varsayılan ayrıştırıcısı son basamağı yuvarlayabiliyor.
    d = pd.read_csv(args.kayit, comment="#", float_precision="round_trip")

    data = {
        "times": d[TIMES].to_numpy(np.uint32),
        "sens": d[SENS].to_numpy(np.float32),
        "valid": d["valid"].to_numpy(np.uint32),
        "tgt": d[TGT].to_numpy(np.float32),
        "ctl0": d[CTL].to_numpy(np.float32),
        "engaged": d["engaged"].to_numpy(np.uint32),
        "expected": d[OUT].to_numpy(np.float32),
    }
    got = run(data, ucak)
    same = (got == data["expected"]).all(axis=0)
    if not same.all():
        bad = [n for n, ok in zip(OUT, same) if not ok]
        sys.exit(f"su anki kod kaydi bit bit uretmiyor ({', '.join(bad)}): "
                 "kayit eski koddan ya da acik dongu yuzey uyarisi iceriyor")

    os.makedirs(os.path.dirname(args.cikti), exist_ok=True)
    np.savez_compressed(args.cikti, ucak=np.array(ucak), kaynak=np.array(os.path.basename(args.kayit)),
                        dt=np.float32(1.0 / float(meta.get("tick_hz", 100))), **data)
    kb = os.path.getsize(args.cikti) / 1024
    print(f"{len(d)} tik, 12 cikti bit bit ayni -> {os.path.relpath(args.cikti, REPO)} ({kb:.0f} KB)")


def run(data, ucak, dt=0.01):
    """Kaydın girdilerini çekirdekten geçirir; çıktılar [n x 12] float32.

    Uçuş koşucusu hedefleri adımdan SONRA ayarlar: k. satırın hedefi k+1.
    adımda geçerli (HIL'de command çerçevesi bir sonraki sensör çerçevesinin
    önünde gider)."""
    ap = sil.Autopilot(aircraft.load(ucak).ap_config())
    n = len(data["valid"])
    out = np.empty((n, len(OUT)), np.float32)
    F3 = sil.F3
    for k in range(n):
        if k:
            ap.set_targets(*(float(x) for x in data["tgt"][k - 1]), engaged=int(data["engaged"][k - 1]),
                           ctl0=tuple(float(x) for x in data["ctl0"][k - 1]))
        t, s = data["times"][k], data["sens"][k]
        o = ap.step(sil.Sensors(imu_t_us=int(t[0]), mag_t_us=int(t[1]), baro_t_us=int(t[2]),
                                pitot_t_us=int(t[3]), gps_t_us=int(t[4]),
                                gyro=F3(*map(float, s[0:3])), accel=F3(*map(float, s[3:6])),
                                mag=F3(*map(float, s[6:9])), baro_pa=float(s[9]), pitot_pa=float(s[10]),
                                valid=int(data["valid"][k])), dt)
        e = o.est
        out[k] = (e.roll, e.pitch, e.yaw, e.alt, e.vz, e.airspeed,
                  o.aileron, o.elevator, o.rudder, o.throttle, o.roll_cmd, o.pitch_cmd)
    return out


if __name__ == "__main__":
    main()
