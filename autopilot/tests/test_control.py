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


# Devreye girişte uçağa giden kumanda: trimli düz uçuş (gaz = varsayılan thr_trim).
TRIM_CTL = (0.0, 0.0, 0.0, 0.65)


def engaged_output(tr, alt_ref=None, hdg_ref=None, spd_ref=V, seconds=1.0, ctl0=TRIM_CTL):
    suite = SensorSuite(3)
    ap = Autopilot()
    # Filtre otursun (hizalama 5 s), sonra devreye al.
    k = 0
    for k in range(6 * TICK_HZ):
        ap.step(sensors_from_icd(suite.step(tr, k)), DT)
    alt = isa_altitude(tr.baro_pa) if alt_ref is None else alt_ref
    ap.set_targets(alt, tr.euler[2] if hdg_ref is None else hdg_ref, spd_ref, ctl0=ctl0)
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


def test_180_derece_donuste_yon_kilitli():
    """Hedef tam arkadayken (±180°) hata işareti dönüp durabilir; dönüş yönü
    bir kez seçilip korunmalı. Kilit yokken uçuşta roll komutu ~1 s içinde
    7 kez +25° ↔ −25° gidip geldi (hil_seed42_20261201_003749, 345. s): ilk
    yatışın ters yalpası heading'i 180°'nin öbür yanına itiyordu. Burada
    gerçek heading ±2°, 0,5 Hz salınır (jiroskop buna uygun yaw hızını görür)
    ve hedef, devreye almadaki KESTİRİMİN tam arkasıdır."""
    A, w, psi0 = math.radians(2.0), 2 * math.pi * 0.5, 1.0

    def tr_at(t):
        tr = truth(psi=psi0 + A * math.sin(w * t))
        tr.gyro[:] = [0.0, 0.0, A * w * math.cos(w * t)]
        return tr

    suite = SensorSuite(3)
    ap = Autopilot()
    k = 0
    for k in range(6 * TICK_HZ):
        o = ap.step(sensors_from_icd(suite.step(tr_at(k * DT), k)), DT)
    ap.set_targets(isa_altitude(truth().baro_pa), (o.est.yaw + math.pi) % (2 * math.pi), V)
    roll_cmd = []
    for j in range(5 * TICK_HZ):
        k += 1
        roll_cmd.append(ap.step(sensors_from_icd(suite.step(tr_at(k * DT), k)), DT).roll_cmd)
    roll_cmd = np.array(roll_cmd)
    signs = np.sign(roll_cmd[np.abs(roll_cmd) > 1e-3])
    assert len(signs) > 0
    assert np.all(signs == signs[0]), f"yon {np.count_nonzero(np.diff(signs))} kez degisti"


def test_yon_kilidi_yeni_kucuk_hedefi_ters_cevirmez():
    """Kilitliyken hedef yakın bir yöne değişirse kısa yoldan dönülmeli
    (kilit büyük hatada geçerli, küçük hatada bırakılır)."""
    tr = truth(psi=1.0)
    suite = SensorSuite(3)
    ap = Autopilot()
    k = 0
    for k in range(6 * TICK_HZ):
        ap.step(sensors_from_icd(suite.step(tr, k)), DT)
    ap.set_targets(isa_altitude(tr.baro_pa), (1.0 + math.pi) % (2 * math.pi), V)
    for j in range(2 * TICK_HZ):
        k += 1
        ap.step(sensors_from_icd(suite.step(tr, k)), DT)
    # yeni hedef: 20° sol (kısa yol sola, roll komutu negatif olmalı)
    ap.set_targets(isa_altitude(tr.baro_pa), 1.0 - math.radians(20.0), V)
    for j in range(TICK_HZ):
        k += 1
        o = ap.step(sensors_from_icd(suite.step(tr, k)), DT)
    assert o.roll_cmd < 0.0



def _devral(ctl0, theta=0.0):
    """Düz uçan uçakta, hedefler KESTİRİMİN kendisine konarak (uçak hedefte,
    P terimleri ~0) devreye alınır; ilk tikin kumandası döner."""
    tr = truth(theta=theta)
    suite = SensorSuite(3)
    ap = Autopilot()
    k = 0
    for k in range(6 * TICK_HZ):
        o = ap.step(sensors_from_icd(suite.step(tr, k)), DT)
    ap.set_targets(o.est.alt, o.est.yaw, o.est.airspeed, ctl0=ctl0)
    o = ap.step(sensors_from_icd(suite.step(tr, k + 1)), DT)
    return np.array([o.aileron, o.elevator, o.rudder, o.throttle])


def test_devralma_sarsintisiz():
    """Hedefte devreye giriş: ilk kumanda uçağa o an giden kumandaya (trim)
    eşit olmalı, nötre/thr_trim'e sıçramamalı. Önyükleme yokken (integraller
    sıfır) aileron ve elevator ~0'a, gaz thr_trim'e (0,65) giderdi; kart
    kaybı provasında gaz 0,81 → 0,65 (hil_seed42_20261103_231810)."""
    ctl0 = (0.08, -0.06, 0.0, 0.81)
    first = _devral(ctl0)
    assert np.allclose(first, ctl0, atol=0.03), first
    # Burun −2° düz uçuş: pitch trimi de önyüklenir, elevator sıçramaz.
    first = _devral(ctl0, theta=math.radians(-2.0))
    assert np.allclose(first, ctl0, atol=0.03), first
    # Önyüklemesiz eşdeğeri: uçağa giden kumanda sıfır bildirilirse gaz ~0'dan başlar.
    assert abs(_devral((0.0, 0.0, 0.0, 0.0))[3] - ctl0[3]) > 0.5


def test_devralma_p_terimi_hemen_calisir():
    """Kurtarmada önyükleme P'yi bastırmamalı: 40° sağ yatık uçakta devreye
    girişte aileron, eski kumandada (0,12) kalmayıp hemen sola gitmeli."""
    o = engaged_output(truth(phi=math.radians(40.0)), ctl0=(0.12, 0.0, 0.0, 0.65), seconds=0.05)
    assert o[0, 0] < 0.0, o[0, 0]
