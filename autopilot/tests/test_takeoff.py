"""
Otonom kalkış durum makinesi testleri (C çekirdeği, ctypes üzerinden).

Uçak dinamiği yok: gerçek durum elle yazılmış bir "kalkış programı"dır
(pistte durma, hızlanma, ayrılma, tırmanış). Sorulan: fazlar doğru sırayla
mı geçiyor, gaz rampası doğru mu, rudder doğru yöne mi basıyor, kalkıştan
vazgeçme ve seyre devir doğru mu. Kapalı döngü davranışı SIL'de FlightGear
ile ölçülür.
"""
import math

import numpy as np

import aircraft
from autopilot.sil import MODE_TAKEOFF, Autopilot, sensors_from_icd
from bridge.sensors import TICK_HZ, SensorSuite
from bridge.transform import Truth, mag_body, specific_force
from bridge.transform.kinematics import isa_pressure

DT = 1.0 / TICK_HZ
PSI0 = 0.6          # pist yönü [rad]
THETA_GND = math.radians(10.4)   # kuyruk tekerlekli uçak yerde burun yukarı
ALT0 = 950.0
ALIGN_S = 6.0

TO_SPOOL, TO_ROLL, TO_ROTATE, TO_CLIMB, TO_DONE, TO_ABORT = 1, 2, 3, 4, 5, 6


def truth(t, psi=PSI0, r=0.0, V=0.0, alt=ALT0, udot=0.0, theta=THETA_GND):
    pqr = np.array([0.0, 0.0, r])
    return Truth(t=t, gyro=pqr, accel=specific_force([V, 0, 0], [udot, 0, 0], pqr, 0.0, theta),
                 mag=mag_body(0.0, theta, psi), baro_pa=isa_pressure(alt), pitot_pa=0.5 * 1.225 * V * V,
                 lat_deg=40.1, lon_deg=33.0, alt_m=alt, vel_ned=np.zeros(3),
                 euler=np.array([0.0, theta, psi]), airspeed=V)


def fly(program, seconds, seed=4):
    """program(t) -> Truth. ALIGN_S'de kalkış emri verilir. Dönüş: (t, çıktı, faz) dizileri."""
    suite = SensorSuite(seed)
    ap = Autopilot(aircraft.load("rascal110").ap_config())
    ts, outs, phases = [], [], []
    o = None
    for k in range(int(seconds * TICK_HZ)):
        t = k * DT
        if abs(t - ALIGN_S) < DT / 2:
            # Seyir hedefleri (devirden sonra): pist yönü, pistin 60 m üstü, 25 m/s.
            ap.set_targets(o.est.alt + 60.0, PSI0, 25.0, engaged=MODE_TAKEOFF)
        o = ap.step(sensors_from_icd(suite.step(program(t), k)), DT)
        ts.append(t)
        outs.append((o.aileron, o.elevator, o.rudder, o.throttle))
        phases.append(o.to_phase)
    return np.array(ts), np.array(outs), np.array(phases)


def test_gaz_ustel_rampa():
    t, o, ph = fly(lambda t: truth(t), ALIGN_S + 5.0)
    after = t > ALIGN_S - DT / 2
    thr = o[after, 3]
    assert thr[0] < 0.002                     # pervane darbesi olmasın: çok küçük başla
    assert np.all(np.diff(thr) >= 0)
    t_full = t[after][np.argmax(thr >= 1.0)]
    assert 2.5 < t_full - ALIGN_S < 3.5       # ~saniyede 10 kat: 0,001 -> 1 ~3 s
    assert ph[after][0] == TO_SPOOL and ph[-1] == TO_ROLL
    assert np.all(o[~after] == 0.0)           # emirden önce kapalı


def _yaw_left(rate, t0, dur):
    """t0'dan dur saniye boyunca rate [rad/s] ile sola dönen, sonra duran uçak."""
    def prog(t):
        if t < t0:
            return truth(t)
        if t < t0 + dur:
            return truth(t, psi=PSI0 - rate * (t - t0), r=-rate)
        return truth(t, psi=PSI0 - rate * dur)
    return prog


def test_burun_sola_kayinca_sag_rudder():
    # Emirden sonra burun 5,7° sola kayıyor: rudder + (burnu sağa) basmalı.
    t, o, ph = fly(_yaw_left(0.2, ALIGN_S + 0.5, 0.5), ALIGN_S + 2.0)
    assert o[-1, 2] > 0.1
    assert TO_ABORT not in ph


def test_yon_cok_kacarsa_kalkistan_vazgecer():
    # 34° sola: 30° sınırını aşar, gaz kesilir, yüzeyler nötr.
    t, o, ph = fly(_yaw_left(0.4, ALIGN_S + 0.5, 1.5), ALIGN_S + 3.0)
    assert ph[-1] == TO_ABORT
    assert np.all(o[-1] == 0.0)


def _takeoff_program(t):
    """Pistte bekle -> 3 s gaz rampası -> 4,5 m/s² hızlan -> ~13,5 m/s'de ayrıl -> 4 m/s tırman."""
    t_roll, t_lift = ALIGN_S + 3.0, ALIGN_S + 6.0
    if t < t_roll:
        return truth(t)
    if t < t_lift:
        return truth(t, V=4.5 * (t - t_roll), udot=4.5)
    V = min(13.5 + 1.0 * (t - t_lift), 22.0)
    return truth(t, V=V, udot=1.0 if V < 22.0 else 0.0, alt=ALT0 + 4.0 * (t - t_lift - 0.5) if t > t_lift + 0.5 else ALT0)


def test_kalkis_fazlari_sirayla_ve_seyre_devir():
    t, o, ph = fly(_takeoff_program, ALIGN_S + 22.0)
    after = t > ALIGN_S - DT / 2
    seq = [p for i, p in enumerate(ph[after]) if i == 0 or p != ph[after][i - 1]]
    assert seq == [TO_SPOOL, TO_ROLL, TO_ROTATE, TO_CLIMB, TO_DONE]
    # Devir sarsıntısız: elevator ve gaz tikten tike en çok 0,05 değişir. Aileron
    # ve rudder'a bakılmaz: bu açık döngü düzenekte uçak kumandaya tepki vermediği
    # için iç halka integralleri şişiyor ve P terimi (bilerek önyüklenmez) devirde
    # o şişmiş hatayı görür; gerçek uçuşta devir SIL'de ölçülür.
    k = int(np.argmax(ph == TO_DONE))
    jump = np.abs(o[k:k + 3] - o[k - 1:k + 2]).max(axis=0)
    assert jump[1] < 0.05 and jump[3] < 0.05, f"devirde sicrama {jump}"
    # Devirden sonra gaz tam açık kalıyor (hız 22 < 25 hedef), kesilmiyor.
    assert o[k + 50, 3] > 0.9
