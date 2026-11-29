"""
Sensör hata modelleri: ideal sensör okuması (bridge/transform) -> gerçek sensör.

Her sensör kendi oranında örneklenir; köprünün tik sayacı (100 Hz) zamanın
efendisidir (Karar 6). Örnek alınmayan tiklerde sensör son değerini ve son
zaman damgasını korur; otopilot yeni örneği damganın değişmesinden anlar.

Rastgelelik (Karar 11): tek bir seed. Her sensör o seed'den kendi sabit akış
numarasıyla ayrı bir üreteç alır ([seed, akış_no]). Böylece bir sensöre yeni
bir hata terimi eklemek ötekilerin ürettiği diziyi KAYDIRMAZ; eski kayıtlar
diğer sensörler için aynen tekrar üretilebilir.

Gürültünün ayrık zamana çevrilmesi (sezgi):
  - Beyaz gürültü yoğunluğu N [birim/√Hz] veri sayfasında verilir. Örnekleme
    frekansı fs iken her örneğin std'si N * √fs olur: daha sık örnekledikçe
    daha geniş bant görürsün, örnek başına gürültü büyür. Ortalamasını
    alırsan √ ile küçülür — Allan eğrisinin -1/2 eğimli kolu budur.
  - Rastgele yürüyüş K [birim/√s]: her örnekte bias'a K * √dt'lik bir adım
    eklenir. t saniye sonra bias'ın std'si K * √t olur — Allan'ın +1/2 kolu.
  - Gauss-Markov (GPS): geçmişini yavaşça unutan rastgele yürüyüş. tau'dan
    kısa sürelerde yürüyüş gibi, uzun sürede sigma'da doygun.
"""
import math
import os
from collections import deque

import numpy as np
import yaml

import icd
from bridge.transform import Truth

PARAMS_YAML = os.path.join(os.path.dirname(__file__), "params.yaml")
TICK_HZ = 100
TICK_US = 1_000_000 // TICK_HZ
R_EARTH = 6378137.0  # m, WGS84 ekvator yarıçapı (birkaç km'lik uçuşta küre yeterli)

# Akış numaraları SABİTTİR; değiştirmek eski kayıtların replay'ini bozar.
STREAM = {"gyro": 1, "accel": 2, "mag": 3, "baro": 4, "pitot": 5, "gps": 6}

V = icd.SensorValid


def load_params(path=PARAMS_YAML):
    with open(path, encoding="utf-8") as f:
        return yaml.safe_load(f)


def _decim(p):
    d = TICK_HZ / p["rate_hz"]
    if d != int(d):
        raise ValueError(f"oran {p['rate_hz']} Hz, {TICK_HZ} Hz tik ızgarasına oturmuyor")
    return int(d)


class Gyro:
    """ölçüm = gerçek + bias(t) + beyaz gürültü;  bias(t) = açılış bias'ı + rastgele yürüyüş"""

    def __init__(self, p, rng):
        dt = 1.0 / p["rate_hz"]
        self.rng = rng
        self.bias = rng.normal(0.0, p["turn_on_bias_sigma"], 3)
        self.sigma_w = p["noise_density"] / math.sqrt(dt)
        self.sigma_rw = p["rate_random_walk"] * math.sqrt(dt)

    def sample(self, true_w):
        self.bias = self.bias + self.sigma_rw * self.rng.standard_normal(3)
        return true_w + self.bias + self.sigma_w * self.rng.standard_normal(3)


class Accel:
    """ölçüm = (1 + ölçek) * gerçek + bias + beyaz gürültü (eksen başına ölçek hatası)"""

    def __init__(self, p, rng):
        dt = 1.0 / p["rate_hz"]
        self.rng = rng
        self.bias = rng.normal(0.0, p["turn_on_bias_sigma"], 3)
        self.scale = 1.0 + rng.normal(0.0, p["scale_sigma"], 3)
        self.sigma_w = p["noise_density"] / math.sqrt(dt)

    def sample(self, true_f):
        return self.scale * true_f + self.bias + self.sigma_w * self.rng.standard_normal(3)


class Mag:
    """ölçüm = (I + E) @ gerçek + hard_iron + gürültü;  E simetrik (soft iron)"""

    def __init__(self, p, rng):
        self.rng = rng
        self.hard = rng.normal(0.0, p["hard_iron_sigma"], 3)
        e = rng.normal(0.0, p["soft_iron_sigma"], (3, 3))
        self.soft = np.eye(3) + 0.5 * (e + e.T)
        self.sigma = p["noise_sigma"]

    def sample(self, true_m):
        return self.soft @ true_m + self.hard + self.sigma * self.rng.standard_normal(3)


class DelayLine:
    """Her tik bir değer itilir; `delay_ticks` tik önceki değer okunur.
    Dolana kadar elindeki en eski değeri verir (açılışta geçmiş yok)."""

    def __init__(self, delay_s):
        self.n = int(round(delay_s * TICK_HZ))
        self.buf = deque(maxlen=self.n + 1)

    def push(self, value):
        self.buf.append(value)

    def get(self):
        return self.buf[0]


class Baro:
    """ölçüm = gerçek(t - gecikme) + sürüklenme(t) + gürültü"""

    def __init__(self, p, rng):
        dt = 1.0 / p["rate_hz"]
        self.rng = rng
        self.delay = DelayLine(p["delay_s"])
        self.drift = 0.0
        self.sigma_rw = p["drift_random_walk"] * math.sqrt(dt)
        self.sigma = p["noise_sigma"]

    def sample(self):
        self.drift += self.sigma_rw * self.rng.standard_normal()
        return self.delay.get() + self.drift + self.sigma * self.rng.standard_normal()


class Pitot:
    """ölçüm = (1 + ölçek) * gerçek + gürültü"""

    def __init__(self, p, rng):
        self.rng = rng
        self.scale = 1.0 + rng.normal(0.0, p["scale_sigma"])
        self.sigma = p["noise_sigma"]

    def sample(self, true_q):
        return self.scale * true_q + self.sigma * self.rng.standard_normal()


class Gps:
    """konum = gerçek(t - gecikme) + Gauss-Markov kayma + beyaz;  hız = gerçek(t - gecikme) + beyaz"""

    def __init__(self, p, rng):
        dt = 1.0 / p["rate_hz"]
        self.rng = rng
        self.delay = DelayLine(p["delay_s"])
        self.gm_sigma = np.array([p["pos_gm_sigma_h"], p["pos_gm_sigma_h"], p["pos_gm_sigma_v"]])
        self.gm_a = math.exp(-dt / p["pos_gm_tau_s"])
        # Durağan başlat: kayma ilk andan itibaren kendi dağılımında olsun.
        self.gm = self.gm_sigma * rng.standard_normal(3)
        self.white = np.array([p["pos_white_sigma_h"], p["pos_white_sigma_h"], p["pos_white_sigma_v"]])
        self.vel_sigma = p["vel_white_sigma"]
        self.fix = 3

    def sample(self):
        lat, lon, alt, vel = self.delay.get()
        self.gm = self.gm_a * self.gm + self.gm_sigma * math.sqrt(1 - self.gm_a ** 2) * self.rng.standard_normal(3)
        err = self.gm + self.white * self.rng.standard_normal(3)          # kuzey, doğu, aşağı [m]
        vel_m = vel + self.vel_sigma * self.rng.standard_normal(3)
        lat_m = lat + math.degrees(err[0] / R_EARTH)
        lon_m = lon + math.degrees(err[1] / (R_EARTH * math.cos(math.radians(lat))))
        return lat_m, lon_m, alt - err[2], vel_m


class SensorSuite:
    """
    Bütün sensörler + paketleme. Her köprü tikinde bir kez step() çağrılır.

    `tick`, köprünün 100 Hz ızgarasındaki tik numarasıdır. Serbest koşumda tik
    atlanırsa (Karar 7) atlanan numara verilir; bir sensörün örnek anı atlanan
    aralığa düştüyse ilk fırsatta örneklenir. Gecikme hatları ve rastgele
    yürüyüşler çağrı başına ilerler; atlama nadir olduğu için bu sapma ihmal.
    """

    def __init__(self, seed, params=None):
        p = params if params is not None else load_params()
        self.seed = seed
        self.params = p
        rng = {k: np.random.default_rng([seed, n]) for k, n in STREAM.items()}
        self.gyro = Gyro(p["gyro"], rng["gyro"])
        self.accel = Accel(p["accel"], rng["accel"])
        self.mag = Mag(p["mag"], rng["mag"])
        self.baro = Baro(p["baro"], rng["baro"])
        self.pitot = Pitot(p["pitot"], rng["pitot"])
        self.gps = Gps(p["gps"], rng["gps"])
        self.decim = {k: _decim(p[k]) for k in STREAM}
        self.last_tick = {k: None for k in STREAM}
        self.seq = 0
        self.msg = icd.Sensor()
        # Arıza enjeksiyonu: senaryo/çağıran ayarlar. Örnekler yine çekilir ki
        # rastgele diziler arızalı ve arızasız koşuda aynı kalsın (Karar 11).
        self.gyro_fault = np.zeros(3)     # jiroskop çıktısına eklenen ani bias [rad/s]
        self.gps_lost = False             # True: GPS fix yok, mesaj güncellenmez
        # True: IMU (jiro + ivme) son değerinde takılı. Damga ilerler, geçerli
        # görünür: donmuş yonga sürücüye "taze" ama aynı değeri verir, otopilot
        # bunu zaman damgasından anlayamaz (en sinsi hâli).
        self.imu_frozen = False
        self.gyro_limit = 0.0             # >0: jiroskop ±limit'te kırpılır [rad/s] (doygunluk)

    def _due(self, name, tick):
        last = self.last_tick[name]
        d = self.decim[name]
        if last is None or tick // d != last // d:
            self.last_tick[name] = tick
            return True
        return False

    def step(self, truth: Truth, tick: int) -> icd.Sensor:
        m = self.msg
        t_us = tick * TICK_US
        self.baro.delay.push(truth.baro_pa)
        self.gps.delay.push((truth.lat_deg, truth.lon_deg, truth.alt_m, truth.vel_ned))

        # gyro ve accel aynı IMU yongası: aynı anda örneklenir, tek damga.
        if self._due("gyro", tick):
            g = self.gyro.sample(truth.gyro) + self.gyro_fault
            if self.gyro_limit > 0:
                g = np.clip(g, -self.gyro_limit, self.gyro_limit)
            if not self.imu_frozen:
                m.gyro = tuple(float(x) for x in g)
            m.imu_t_us = t_us
        if self._due("accel", tick):
            a = self.accel.sample(truth.accel)
            if not self.imu_frozen:
                m.accel = tuple(float(x) for x in a)
        if self._due("mag", tick):
            m.mag = tuple(float(x) for x in self.mag.sample(truth.mag))
            m.mag_t_us = t_us
        if self._due("baro", tick):
            m.baro_pa = float(self.baro.sample())
            m.baro_t_us = t_us
        if self._due("pitot", tick):
            m.pitot_pa = float(self.pitot.sample(truth.pitot_pa))
            m.pitot_t_us = t_us
        if self._due("gps", tick):
            lat, lon, alt, vel = self.gps.sample()
            if not self.gps_lost:
                m.gps_lat_e7 = int(round(lat * 1e7))
                m.gps_lon_e7 = int(round(lon * 1e7))
                m.gps_alt_m = float(alt)
                m.gps_vel_ned = tuple(float(x) for x in vel)
                m.gps_t_us = t_us

        m.seq = self.seq
        m.t_us = t_us
        m.valid = int(V.GYRO | V.ACCEL | V.MAG | V.BARO | V.PITOT | (0 if self.gps_lost else V.GPS))
        m.gps_fix = 0 if self.gps_lost else self.gps.fix
        self.seq += 1
        # Çağıran paketi kodlayıp saklayabilsin diye kopya döner; iç durum değişmeden kalır.
        return icd.Sensor(**vars(m))
