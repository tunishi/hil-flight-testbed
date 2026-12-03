"""bridge/sensors testleri: tekrar üretilebilirlik, oranlar, gecikme ve gürültü istatistiği."""
import copy
import math

import numpy as np
import pytest

import icd
from analysis.allan import allan_deviation
from bridge.sensors import TICK_HZ, Gyro, SensorSuite, load_params
from bridge.transform import G0, Truth


def duran_truth(t=0.0, baro_pa=95000.0, lat=43.5, alt=1500.0):
    """Düz duran, hareketsiz sensör: gyro 0, accel -g (z aşağı)."""
    return Truth(t=t, gyro=np.zeros(3), accel=np.array([0.0, 0.0, -G0]),
                 mag=np.array([24.5, 1.1, 39.6]), baro_pa=baro_pa, pitot_pa=380.0,
                 lat_deg=lat, lon_deg=7.0, alt_m=alt, vel_ned=np.array([25.0, 0.0, 0.0]),
                 euler=np.zeros(3), airspeed=25.0)


def kos(seed, n, params=None, truth_fn=duran_truth):
    s = SensorSuite(seed, params)
    return [s.step(truth_fn(k / TICK_HZ), k) for k in range(n)]


def test_ayni_seed_ayni_akis():
    a = [icd.encode(m) for m in kos(42, 300)]
    b = [icd.encode(m) for m in kos(42, 300)]
    assert a == b


def test_farkli_seed_farkli_akis():
    assert icd.encode(kos(1, 1)[0]) != icd.encode(kos(2, 1)[0])


def test_bir_sensorun_parametresi_digerlerini_kaydirmaz():
    # Deterministik replay: her sensörün kendi akışı var. Baro gürültüsünü değiştirmek
    # gyro dizisini değiştirmemeli.
    p2 = copy.deepcopy(load_params())
    p2["baro"]["noise_sigma"] *= 10
    a, b = kos(7, 200), kos(7, 200, p2)
    assert [m.gyro for m in a] == [m.gyro for m in b]
    assert [m.baro_pa for m in a] != [m.baro_pa for m in b]


def test_oranlar_zaman_damgasindan():
    msgs = kos(0, 100)   # 1 s
    yeni = lambda attr: len({getattr(m, attr) for m in msgs})  # noqa: E731
    assert yeni("imu_t_us") == 100
    assert yeni("mag_t_us") == 50
    assert yeni("baro_t_us") == 20
    assert yeni("pitot_t_us") == 20
    assert yeni("gps_t_us") == 5


def test_atlanan_tikte_ornek_kaybolmaz():
    # Tik 3'ten 7'ye atlanınca baro (her 5 tik) ve mag (her 2 tik) bir sonraki çağrıda örneklenir.
    s = SensorSuite(0)
    for k in (0, 1, 2, 3):
        s.step(duran_truth(), k)
    m = s.step(duran_truth(), 7)
    assert m.baro_t_us == m.mag_t_us == 7 * 10_000


def test_baro_gecikmesi():
    # Basınç tik 50'de basamak yapıyor; ölçüm 3 tik (30 ms) sonra basamağı görmeli.
    p = copy.deepcopy(load_params())
    p["baro"]["noise_sigma"] = 0.0
    p["baro"]["drift_random_walk"] = 0.0
    p["baro"]["rate_hz"] = 100
    msgs = kos(0, 60, p, lambda t: duran_truth(baro_pa=90000.0 if t >= 0.5 else 95000.0))
    vals = [m.baro_pa for m in msgs]
    assert vals[52] == 95000.0 and vals[53] == 90000.0


def test_gps_gecikmesi_ve_kayma_sinirli():
    msgs = kos(3, 3000)   # 30 s
    err_n = [(m.gps_lat_e7 * 1e-7 - 43.5) * math.pi / 180 * 6378137.0 for m in msgs[100:]]
    assert np.std(err_n) < 1.0           # 30 s'de kayma neredeyse sabit, beyaz kısım 0.3 m
    assert abs(np.mean(err_n)) < 4 * 1.5  # GM sigma'nın 4 katı içinde


def test_accel_duragan_ortalama_bias_ve_olcekten():
    s = SensorSuite(11)
    z = np.array([s.step(duran_truth(), k).accel for k in range(5000)])
    beklenen = s.accel.scale * np.array([0, 0, -G0]) + s.accel.bias
    assert z.mean(axis=0) == pytest.approx(beklenen, abs=4 * 0.0392 / math.sqrt(5000) * 3)


def gyro_duragan(p, n, seed=5):
    g = Gyro(p, np.random.default_rng(seed))
    return np.array([g.sample(np.zeros(3))[0] for _ in range(n)])


def test_allan_beyaz_gurultu_N_geri_verir():
    p = dict(load_params()["gyro"], rate_random_walk=0.0, turn_on_bias_sigma=0.0)
    taus, adev = allan_deviation(gyro_duragan(p, 60_000), 100.0)
    i = np.argmin(abs(taus - 1.0))
    assert adev[i] * math.sqrt(taus[i]) == pytest.approx(p["noise_density"], rel=0.1)


def test_allan_rastgele_yuruyus_K_geri_verir():
    p = dict(load_params()["gyro"], noise_density=0.0, turn_on_bias_sigma=0.0)
    taus, adev = allan_deviation(gyro_duragan(p, 200_000), 100.0)
    i = np.argmin(abs(taus - 3.0))
    assert adev[i] / math.sqrt(taus[i] / 3) == pytest.approx(p["rate_random_walk"], rel=0.25)
