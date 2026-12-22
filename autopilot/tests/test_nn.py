"""
Öğrenmeli seyir kontrolcüsü (control/nn_cruise.c) testleri.

1. C'deki ağ, eğitim çerçevesinin (torch) aynı girdilere verdiği eylemi verir.
   Referans autopilot/nn_export.py ile ağırlıklarla birlikte üretildi.
   Toplama sırası ve tanhf farklı olduğu için bit bit değil, float32
   yuvarlama düzeyinde beklenir.
2. Mod davranışı (açık döngü, uçak dinamiği yok): ağ 20 Hz'de adım atar,
   gaz hız sınırına uyar, rudder kullanılmaz, hedef sağdayken sağa yatış ister.
Kapalı döngü davranışı SIL'de FlightGear ile ölçülür.
"""
import math
import os

import numpy as np

import aircraft
from autopilot import sil
from autopilot.sil import MODE_NN, Autopilot, sensors_from_icd
from bridge.sensors import TICK_HZ, SensorSuite
from bridge.transform import Truth, mag_body, specific_force
from bridge.transform.kinematics import isa_pressure

REF = os.path.join(os.path.dirname(__file__), "data", "nn_policy_ref.npz")
DT = 1.0 / TICK_HZ
PSI0, ALT0, V0, THETA0 = 1.5, 1768.0, 25.0, math.radians(1.0)
ALIGN_S = 6.0


def test_ag_torch_ile_ayni():
    f = np.load(REF)
    got = np.array([sil.nn_eval(o) for o in f["obs"]], np.float32)
    err = np.abs(got - f["act"]).max()
    assert err < 1e-5, f"C ile torch arasinda en buyuk fark {err}"


def truth(t):
    """Düz, sabit uçuş: uçak kumandaya tepki vermez (yalnız ilk tepkiye bakılır)."""
    pqr = np.zeros(3)
    return Truth(t=t, gyro=pqr, accel=specific_force([V0, 0, 0], [0, 0, 0], pqr, 0.0, THETA0),
                 mag=mag_body(0.0, THETA0, PSI0), baro_pa=isa_pressure(ALT0), pitot_pa=0.5 * 1.225 * V0 * V0,
                 lat_deg=40.1, lon_deg=33.0, alt_m=ALT0, vel_ned=np.zeros(3),
                 euler=np.array([0.0, THETA0, PSI0]), airspeed=V0)


def fly(d_hdg, d_alt, d_spd, seconds=4.0, thr0=0.37):
    suite = SensorSuite(5)
    ap = Autopilot(aircraft.load("rascal110").ap_config())
    o, outs, tgt = None, [], None
    for k in range(int((ALIGN_S + seconds) * TICK_HZ)):
        t = k * DT
        if tgt is None and t >= ALIGN_S:
            e = o.est
            tgt = (e.alt + d_alt, (e.yaw + d_hdg) % (2 * math.pi), e.airspeed + d_spd)
        if tgt is not None:
            ap.set_targets(*tgt, engaged=MODE_NN, ctl0=(0.0, 0.0, 0.0, thr0))
        o = ap.step(sensors_from_icd(suite.step(truth(t), k)), DT)
        if tgt is not None:
            outs.append((o.aileron, o.elevator, o.rudder, o.throttle, o.roll_cmd, o.pitch_cmd))
    return np.array(outs)


def test_ag_20_hz_adim_atiyor():
    o = fly(math.radians(40), 0.0, 0.0)
    thr = o[:, 3]
    steps = np.flatnonzero(np.diff(thr) != 0)
    # gaz yalnız ağ adımlarında değişir: değişimler arası 5 tikin katı
    assert len(steps) > 3 and np.all(np.diff(steps) % 5 == 0)


def test_gaz_hiz_siniri_ve_rudder():
    o = fly(0.0, 0.0, 5.0)
    thr = o[:, 3]
    assert abs(thr[0] - 0.37) <= 0.025 + 1e-6          # devreye girişte o anki gazdan başlar
    assert np.abs(np.diff(thr)).max() <= 0.5 * 0.05 + 1e-6
    assert np.all(o[:, 2] == 0.0)
    assert thr[-1] > thr[0]                             # hız hedefi yukarıda: gaz artar


def test_hedef_sagda_saga_yatis():
    sag = fly(math.radians(40), 0.0, 0.0)
    sol = fly(-math.radians(40), 0.0, 0.0)
    assert sag[-1, 4] > math.radians(5) and sol[-1, 4] < -math.radians(5)
    assert np.abs(np.diff(sag[:, 4])).max() <= math.radians(30) * DT + 1e-6   # roll hedefi hız sınırlı
    assert sag[-1, 0] > 0 and sol[-1, 0] < 0           # aileron + sağa yatırır
