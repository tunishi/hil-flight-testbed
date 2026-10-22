"""
Kaskad kontrolün işaret testleri.

Kapalı döngü davranışı (kararlılık, oturma) uçak modeli gerektirir; o SIL'de
FlightGear ile ölçülür. Burada yalnız "doğru yöne mi bastırıyor" sorusu:
yanlış işaretli bir halka uçakta ilk saniyede kendini belli eder, ama orada
bulmak pahalı.
"""
import math

import numpy as np

from autopilot.sil import Autopilot, sensors_from_icd
from bridge.sensors import TICK_HZ, SensorSuite
from bridge.transform import Truth, mag_body, specific_force
from bridge.transform.kinematics import isa_altitude, isa_pressure

DT = 1.0 / TICK_HZ
V = 45.0


def truth(phi=0.0, theta=0.0, psi=1.0, alt=1500.0):
    return Truth(t=0.0, gyro=np.zeros(3), accel=specific_force([V, 0, 0], [0, 0, 0], [0, 0, 0], phi, theta),
                 mag=mag_body(phi, theta, psi), baro_pa=isa_pressure(alt), pitot_pa=0.5 * 1.225 * V * V,
                 lat_deg=43.5, lon_deg=7.0, alt_m=alt, vel_ned=np.zeros(3),
                 euler=np.array([phi, theta, psi]), airspeed=V)


def engaged_output(tr, alt_ref=None, hdg_ref=None, spd_ref=V, seconds=1.0):
    suite = SensorSuite(3)
    ap = Autopilot()
    # Filtre otursun (hizalama 5 s), sonra devreye al.
    k = 0
    for k in range(6 * TICK_HZ):
        ap.step(sensors_from_icd(suite.step(tr, k)), DT)
    alt = isa_altitude(tr.baro_pa) if alt_ref is None else alt_ref
    ap.set_targets(alt, tr.euler[2] if hdg_ref is None else hdg_ref, spd_ref)
    outs = []
    for j in range(int(seconds * TICK_HZ)):
        o = ap.step(sensors_from_icd(suite.step(tr, k + 1 + j)), DT)
        outs.append((o.aileron, o.elevator, o.rudder, o.throttle, o.roll_cmd, o.pitch_cmd))
    return np.array(outs)


def test_kapaliyken_yuzeyler_notr():
    suite = SensorSuite(0)
    ap = Autopilot()
    o = ap.step(sensors_from_icd(suite.step(truth(), 0)), DT)
    assert (o.aileron, o.elevator, o.rudder, o.throttle) == (0.0, 0.0, 0.0, 0.0)


def test_saga_yatiksa_sola_aileron():
    o = engaged_output(truth(phi=math.radians(20)))
    assert o[-1, 0] < -0.05


def test_burun_asagiysa_elevator_cek():
    # FlightGear: elevator - = burun yukarı
    o = engaged_output(truth(theta=math.radians(-10)))
    assert o[-1, 1] < -0.05


def test_irtifa_hedefi_yukaridaysa_pitch_komutu_artar():
    o = engaged_output(truth(), alt_ref=isa_altitude(isa_pressure(1500.0)) + 50.0)
    assert o[-1, 5] > math.radians(3)


def test_heading_hedefi_sagdaysa_saga_yatis_komutu():
    o = engaged_output(truth(psi=1.0), hdg_ref=1.0 + math.radians(30))
    assert o[-1, 4] > math.radians(10)


def test_yavassa_gaz_artar():
    # 2 m/s yavaş: gaz trimin üstüne çıkmalı ve integralle artmaya devam etmeli.
    o = engaged_output(truth(), spd_ref=V + 2.0, seconds=3.0)
    assert o[0, 3] > 0.65
    assert o[-1, 3] > o[0, 3]
