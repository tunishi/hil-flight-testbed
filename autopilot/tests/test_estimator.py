"""
Tamamlayıcı filtre testleri (C çekirdeği, ctypes üzerinden).

Girdi gerçek sensör modelinden geçer (bridge/sensors, seed'li gürültü + bias);
yani filtre canlı zincirde göreceği türden veriyle test edilir. Gerçek durum
analitik olarak bilinen uçuş hâlleri kullanılır.
"""
import math

import numpy as np
import pytest

from autopilot.sil import Autopilot, sensors_from_icd
from bridge.sensors import TICK_HZ, SensorSuite
from bridge.transform import G0, Truth, mag_body, specific_force
from bridge.transform.kinematics import isa_altitude, isa_pressure

DT = 1.0 / TICK_HZ


def truth(t, phi=0.0, theta=0.0, psi=0.0, pqr=(0, 0, 0), V=0.0, alt=1000.0, uvw_dot=(0, 0, 0)):
    pqr = np.array(pqr, dtype=float)
    return Truth(t=t, gyro=pqr,
                 accel=specific_force([V, 0, 0], uvw_dot, pqr, phi, theta),
                 mag=mag_body(phi, theta, psi), baro_pa=isa_pressure(alt), pitot_pa=0.5 * 1.225 * V * V,
                 lat_deg=43.5, lon_deg=7.0, alt_m=alt, vel_ned=np.zeros(3),
                 euler=np.array([phi, theta, psi]), airspeed=V)


def run(truth_fn, seconds, seed=1):
    suite = SensorSuite(seed)
    ap = Autopilot()
    hist = []
    for k in range(int(seconds * TICK_HZ)):
        tr = truth_fn(k * DT)
        out = ap.step(sensors_from_icd(suite.step(tr, k)), DT)
        e = out.est
        hist.append((tr, e.roll, e.pitch, e.yaw, list(e.gyro_bias), e.alt))
    return suite, hist


def ang_err_deg(a, b):
    return math.degrees((a - b + math.pi) % (2 * math.pi) - math.pi)


def test_egik_duran():
    phi, theta, psi = map(math.radians, (30, 10, 120))
    _, h = run(lambda t: truth(t, phi, theta, psi), 30)
    tr, roll, pitch, yaw, *_ = h[-1]
    # Taban sınır filtrenin değil ivmeölçerin: 10 mg bias + %1 ölçek hatası
    # "aşağı" yönünü ~0.6° (1 sigma) kaydırır ve ivmeölçerin kendisinden ayırt
    # edilemez. Tolerans bunun ~2.5 katı.
    assert abs(ang_err_deg(roll, phi)) < 1.5
    assert abs(ang_err_deg(pitch, theta)) < 1.5
    # heading: manyetometre hard/soft iron hatası birkaç derece kaydırabilir
    assert abs(ang_err_deg(yaw, psi)) < 5.0


def test_jiroskop_biasini_bulur():
    # Durağan sensör, 3 dakika: filtrenin bias tahmini sensör modelinin
    # içindeki gerçek bias'a yakınsamalı (bias rastgele yürüyüşle yavaşça da kayıyor).
    suite, h = run(lambda t: truth(t, 0.1, -0.05, 1.0), 180)
    est = np.degrees(h[-1][4])
    true_b = np.degrees(suite.gyro.bias)
    assert est == pytest.approx(true_b, abs=0.015)   # °/s; bias'ın kendisi ~0.1 °/s mertebesinde


def test_koordineli_donus_merkezcil_telafi():
    # 30° yatışla sabit dönüş, 50 m/s. İvmeölçer "aşağı"yı gövde z'sinde
    # görür (yatış yokmuş gibi); merkezcil telafi olmasa filtre roll'u 0'a çekerdi.
    V, phi = 50.0, math.radians(30)
    psi_dot = G0 * math.tan(phi) / V
    pqr = (0.0, psi_dot * math.sin(phi), psi_dot * math.cos(phi))
    _, h = run(lambda t: truth(t, phi, 0.0, (1.0 + psi_dot * t) % (2 * math.pi), pqr, V), 60)
    errs = [abs(ang_err_deg(r, phi)) for _, r, *_ in h[1000:]]
    assert max(errs) < 2.0


def test_tirmanista_irtifa():
    # 5 m/s sabit tırmanış: kestirim basınç irtifasını izlemeli.
    _, h = run(lambda t: truth(t, alt=1000.0 + 5.0 * t), 60)
    errs = [abs(alt - isa_altitude(tr.baro_pa)) for tr, *_, alt in h[1000:]]
    assert max(errs) < 1.5
