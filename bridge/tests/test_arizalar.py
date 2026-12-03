"""Arıza enjeksiyonu testleri (FlightGear ve kart gerekmez).

Senaryo olay modeli (bridge/scenario.py), sensör modelindeki IMU donması ve
jiroskop doygunluğu (bridge/sensors), bozuk CRC'li çerçevenin çözücüde
reddedilmesi (icd) ve kriterlerin kestirimsiz (NaN) tiklere dayanıklılığı.
"""
import math

import numpy as np
import pytest

import icd
from bridge import scenario as scn
from bridge.sensors import TICK_HZ, SensorSuite
from bridge.transform import G0, Truth


def donen_truth(t, rate=math.radians(30.0)):
    """Sabit roll hızıyla dönen sensör (doygunluk ve donma görünsün diye)."""
    return Truth(t=t, gyro=np.array([rate, 0.0, 0.0]), accel=np.array([0.0, 0.0, -G0]),
                 mag=np.array([24.5, 1.1, 39.6]), baro_pa=95000.0, pitot_pa=380.0,
                 lat_deg=40.0, lon_deg=33.0, alt_m=1500.0, vel_ned=np.array([25.0, 0.0, 0.0]),
                 euler=np.zeros(3), airspeed=25.0)


def sc_with(*events):
    return scn.Scenario(name="t", events=sorted(events, key=lambda e: e.t))


# --- olay modeli ---

def test_sureli_ariza_yalniz_penceresinde():
    sc = sc_with(scn.Event(10.0, "imu_freeze", duration=3.0))
    assert sc.faults(9.99).mask == 0
    assert sc.faults(10.0).imu_frozen and sc.faults(12.99).imu_frozen
    assert sc.faults(13.0).mask == 0


def test_suresiz_ariza_kalici():
    sc = sc_with(scn.Event(5.0, "packet_loss", 5.0))
    assert sc.faults(1000.0).loss_pct == 5.0


def test_maske_ve_degerler():
    sc = sc_with(scn.Event(0.0, "gyro_saturation", 10.0, duration=5),
                 scn.Event(0.0, "actuator_stuck", axis="elevator", duration=5),
                 scn.Event(0.0, "packet_delay", 50.0, duration=5),
                 scn.Event(0.0, "crc_error", 2.0, duration=5))
    f = sc.faults(1.0)
    assert f.mask == scn.FAULT_SATURATION | scn.FAULT_STUCK | scn.FAULT_PKT_DELAY | scn.FAULT_CRC
    assert f.gyro_limit == pytest.approx(math.radians(10.0))
    assert f.stuck == (scn.SURFACES["elevator"],)
    assert f.delay_ms == 50.0 and f.crc_pct == 2.0
    assert scn.fault_names(f.mask) == ["jiro doygunluğu", "aktüatör kilitli", "paket gecikmesi", "bozuk CRC"]


@pytest.mark.parametrize("kw", [dict(type="actuator_stuck", axis="kanat"), dict(type="packet_loss", value=0),
                                dict(type="crc_error", value=150), dict(type="yok_boyle")])
def test_gecersiz_olay_reddedilir(kw):
    with pytest.raises(ValueError):
        scn.Event(t=1.0, **kw)


def test_eski_senaryolar_ayni_anlam():
    """gyro_bias kalıcı, gps_loss süreli (sürüm 1 senaryoları değişmeden geçer)."""
    sc = sc_with(scn.Event(40.0, "gyro_bias", 2.0, "roll"), scn.Event(60.0, "gps_loss", duration=10.0))
    assert sc.faults(65.0).mask == scn.FAULT_BIAS | scn.FAULT_GPS
    assert sc.faults(75.0).mask == scn.FAULT_BIAS
    assert sc.faults(500.0).gyro_bias[0] == pytest.approx(math.radians(2.0))


# --- sensör modeli ---

def kos(n, setup=None, seed=42):
    s = SensorSuite(seed)
    out = []
    for k in range(n):
        if setup:
            setup(s, k)
        out.append(s.step(donen_truth(k / TICK_HZ), k))
    return out


def test_imu_donmasi_deger_takili_damga_ilerler():
    def setup(s, k):
        s.imu_frozen = 100 <= k < 150
    ms = kos(200, setup)
    frozen = ms[100:150]
    assert all(m.gyro == ms[99].gyro and m.accel == ms[99].accel for m in frozen)
    assert frozen[-1].imu_t_us > frozen[0].imu_t_us          # sürücü "taze" sanır
    assert all(m.valid & icd.SensorValid.GYRO for m in frozen)
    assert ms[150].gyro != ms[99].gyro                        # donma bitince akış sürer


def test_donma_rastgele_diziyi_kaydirmaz():
    """Deterministik replay: arızalı ve arızasız koşuda donmadan sonraki örnekler aynı."""
    def setup(s, k):
        s.imu_frozen = 100 <= k < 150
    a, b = kos(300, setup), kos(300)
    assert [m.gyro for m in a[150:]] == [m.gyro for m in b[150:]]
    assert [m.mag for m in a] == [m.mag for m in b]


def test_jiro_doygunlugu_kirpar():
    lim = math.radians(10.0)

    def setup(s, k):
        s.gyro_limit = lim
    ms = kos(200, setup)
    p = np.array([m.gyro[0] for m in ms])
    assert np.all(np.abs(p) <= lim + 1e-6)
    assert np.mean(np.isclose(p, lim, atol=1e-6)) > 0.95     # 30 °/s dönüş: hep sınırda
    free = np.array([m.gyro[0] for m in kos(200)])
    assert free.mean() == pytest.approx(math.radians(30.0), abs=math.radians(1.0))


# --- bozuk CRC ---

def test_bozuk_crc_cozucude_reddedilir():
    """sil_fly HilAutopilot.prepare(corrupt=True) ile aynı bozma: son payload baytı."""
    m = kos(1)[0]
    good = icd.encode(m)
    bad = good[:-3] + bytes([good[-3] ^ 0xFF]) + good[-2:]
    dec = icd.Parser()
    assert [type(x) for x in dec.feed_messages(good)] == [icd.Sensor]
    assert dec.feed_messages(bad) == []
    assert dec.crc_errors == 1
    assert [type(x) for x in dec.feed_messages(good)] == [icd.Sensor]  # ardından akış toparlanır


# --- kriterler ---

def test_kriterler_nan_tikleri_atlar():
    from tests import kriterler
    n = 1000
    t = np.arange(n) * 0.01
    roll = np.full(n, 10.0)
    est = np.radians(np.full(n, 11.0))
    est[::20] = np.nan                                          # %5 kestirimsiz tik
    c = {"t": t, "engaged": np.ones(n), "roll": roll, "est_roll": est}
    crit = {"metric": "kestirim_maks", "signal": "roll", "window": [0, 10]}
    assert kriterler.evaluate_one(c, crit, []) == pytest.approx(1.0)
    crit = {"metric": "mutlak_maks", "signal": "roll", "window": [0, 10]}
    assert kriterler.evaluate_one(c, crit, []) == pytest.approx(10.0)
    crit = {"metric": "toparlanma_s", "signal": "roll", "event": 0, "esik": 2.0, "tut": 5.0}
    assert kriterler.evaluate_one(c, crit, [{"t": 0.0, "type": "imu_freeze"}]) == pytest.approx(0.0, abs=0.02)
