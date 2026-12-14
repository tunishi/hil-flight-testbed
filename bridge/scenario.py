"""
Senaryo: olay listesi + kabul kriterleri (tests/senaryolar/*.yaml).

Köprü senaryoyu yürütür: hedef değişiklikleri otopilota
command ile gider, arızalar köprünün sensör modelinde bindirilir
(otopilot ve kart habersizdir). Senaryo uçaktan bağımsızdır: adımlar göreli
(+50 m, +30°, +3 m/s), başlangıç hâli tezgâhın sabit başlangıcıdır
(aircraft/<ad>.yaml bench + flightgear/start_fg.py).

Dosya biçimi:

    name: irtifa_adim
    description: ...
    seed: 42
    duration: 160            # s, kayıt başından
    events:
      - {t: 40, type: altitude_step, value: 50}      # m
      - {t: 100, type: heading_step, value: 30}      # derece
      - {t: 60, type: airspeed_step, value: 3}       # m/s
      - {t: 60, type: gyro_bias, value: 2, axis: roll}   # °/s, kalıcı
      - {t: 60, type: gps_loss, duration: 10}        # s
      - {t: 60, type: imu_freeze, duration: 3}       # jiro + ivme son değerde takılı
      - {t: 60, type: gyro_saturation, value: 10, duration: 10}   # jiro ±10 °/s'de kırpılır
      - {t: 60, type: actuator_stuck, axis: aileron, duration: 10}  # yüzey o anki değerinde
      - {t: 60, type: packet_loss, value: 5, duration: 30}   # tiklerin %5'i karta gitmez
      - {t: 60, type: packet_delay, value: 50, duration: 30} # kumanda FG'ye 50 ms geç
      - {t: 60, type: crc_error, value: 5, duration: 30}     # çerçevelerin %5'i bozuk (HIL)
      - {t: 60, type: excitation, axis: elevator, value: 0.05, shape: "3211", pulse: 0.5, duration: 10}
      - {t: 80, type: excitation, axis: aileron, value: 0.03, shape: chirp, f0: 0.1, f1: 3, duration: 30}
    criteria: [...]          # tests/kriterler.py

excitation (sistem tanılama girdisi, arıza değil): olay süresince o yüzey açık
döngüdedir, başladığı andaki değerde (trim) tutulur ve üstüne bilinen sinyal
eklenir; öteki yüzeyler otopilotta kalır. Uçuş denemelerindeki "pilot trimde
tutar, 3211 girer" yönteminin karşılığı. Biçimler (A = value, p = pulse):
  doublet  +A p, -A p
  3211     +A 3p, -A 2p, +A p, -A p
  chirp    A·sin, frekans f0 -> f1 Hz üstel taranır (duration boyunca)
doublet/3211'de duration sinyalden uzunsa kalan süre serbest tepkidir (yüzey
trimde); verilmezse sinyal + 5 s. Eklenen sinyal kayıtta exc_* sütunlarındadır.

Olay zamanı kayıt başından saniyedir. Hedef olayları otopilot devredeyken
uygulanır (devreye giriş align_time + 1 s'de); arızalar zamanında başlar.
`duration` verilmeyen arıza kalıcıdır (gyro_bias hep kalıcı).

Arızaların bindirildiği yer (kart ve otopilot habersiz):
  sensör modeli   gyro_bias, gps_loss, imu_freeze, gyro_saturation
  köprü ↔ kart    packet_loss (paket hiç yollanmaz, kart o tik adım atmaz),
                  crc_error (HIL: sensör çerçevesinin bir baytı bozulur, kart CRC
                  hatası sayıp reddeder; SIL'de CRC olmadığından paket kaybıyla aynı)
  köprü → FG      actuator_stuck (yüzey kilitlendiği andaki değerde kalır),
                  packet_delay (kartın kumandası FG'ye N ms geç uygulanır)
Paket kaybı/bozulması kendi rastgele akışından seçilir (seed, akış 100).
"""
import math
from dataclasses import dataclass, field

import numpy as np
import yaml

TARGET_EVENTS = ("altitude_step", "heading_step", "airspeed_step")
FAULT_EVENTS = ("gyro_bias", "gps_loss", "imu_freeze", "gyro_saturation", "actuator_stuck",
                "packet_loss", "packet_delay", "crc_error")
TEST_EVENTS = ("excitation",)
EXC_SHAPES = ("doublet", "3211", "chirp")
EXC_PULSES = {"doublet": (1, -1), "3211": (1, 1, 1, -1, -1, 1, -1)}   # p genişliğinde dilimler
EXC_TAIL_S = 5.0
AXES = {"roll": 0, "pitch": 1, "yaw": 2}
SURFACES = {"aileron": 0, "elevator": 1, "rudder": 2, "throttle": 3}

# "fault" sütunu bit maskesi (kayıt ve grafik bununla okur).
FAULT_BIAS = 1
FAULT_GPS = 2
FAULT_IMU_FREEZE = 4
FAULT_SATURATION = 8
FAULT_STUCK = 16
FAULT_PKT_LOSS = 32
FAULT_PKT_DELAY = 64
FAULT_CRC = 128
FAULT_BITS = {"gyro_bias": FAULT_BIAS, "gps_loss": FAULT_GPS, "imu_freeze": FAULT_IMU_FREEZE,
              "gyro_saturation": FAULT_SATURATION, "actuator_stuck": FAULT_STUCK,
              "packet_loss": FAULT_PKT_LOSS, "packet_delay": FAULT_PKT_DELAY, "crc_error": FAULT_CRC}
FAULT_NAMES = {FAULT_BIAS: "jiro bias", FAULT_GPS: "GPS kaybı", FAULT_IMU_FREEZE: "IMU donması",
               FAULT_SATURATION: "jiro doygunluğu", FAULT_STUCK: "aktüatör kilitli",
               FAULT_PKT_LOSS: "paket kaybı", FAULT_PKT_DELAY: "paket gecikmesi", FAULT_CRC: "bozuk CRC"}


def fault_names(mask):
    return [n for bit, n in FAULT_NAMES.items() if int(mask) & bit]


@dataclass
class Faults:
    """t anındaki etkin arızalar (sil_fly.py her tikte uygular)."""
    mask: int = 0
    gyro_bias: np.ndarray = field(default_factory=lambda: np.zeros(3))   # rad/s
    gps_lost: bool = False
    imu_frozen: bool = False
    gyro_limit: float = 0.0          # rad/s, 0 = kırpma yok
    stuck: tuple = ()                # kilitli yüzey indeksleri (SURFACES)
    loss_pct: float = 0.0
    delay_ms: float = 0.0
    crc_pct: float = 0.0


@dataclass
class Event:
    t: float
    type: str
    value: float = 0.0
    axis: str = "roll"
    duration: float = 0.0
    shape: str = "3211"     # excitation
    pulse: float = 0.5      # excitation doublet/3211 dilim genişliği [s]
    f0: float = 0.1         # excitation chirp başlangıç frekansı [Hz]
    f1: float = 3.0         # excitation chirp bitiş frekansı [Hz]
    done: bool = False

    def __post_init__(self):
        if self.type not in TARGET_EVENTS + FAULT_EVENTS + TEST_EVENTS:
            raise ValueError(f"bilinmeyen olay turu: {self.type}")
        if self.type == "excitation":
            self.shape = str(self.shape)
            if self.axis not in SURFACES:
                raise ValueError(f"excitation yuzeyi {'/'.join(SURFACES)} olmali (axis): {self.axis}")
            if self.shape not in EXC_SHAPES:
                raise ValueError(f"excitation shape {'/'.join(EXC_SHAPES)} olmali: {self.shape}")
            if self.value <= 0:
                raise ValueError("excitation: value (genlik) > 0 olmali")
            if self.shape == "chirp":
                if self.duration <= 0 or not 0 < self.f0 < self.f1:
                    raise ValueError("excitation chirp: duration > 0 ve 0 < f0 < f1 olmali")
            else:
                if self.pulse <= 0:
                    raise ValueError("excitation: pulse > 0 olmali")
                train = len(EXC_PULSES[self.shape]) * self.pulse
                if self.duration <= 0:
                    self.duration = train + EXC_TAIL_S
                elif self.duration < train:
                    raise ValueError(f"excitation: duration sinyalden ({train:g} s) kisa olamaz")
        if self.type == "gyro_bias" and self.axis not in AXES:
            raise ValueError(f"gyro_bias ekseni roll/pitch/yaw olmali: {self.axis}")
        if self.type == "actuator_stuck" and self.axis not in SURFACES:
            raise ValueError(f"actuator_stuck yuzeyi {'/'.join(SURFACES)} olmali (axis): {self.axis}")
        if self.type in ("gyro_saturation", "packet_loss", "packet_delay", "crc_error") and self.value <= 0:
            raise ValueError(f"{self.type}: value > 0 olmali")
        if self.type in ("packet_loss", "crc_error") and self.value > 100:
            raise ValueError(f"{self.type}: value yuzde, <= 100")

    def active(self, t):
        """Arıza t anında etkin mi (duration 0 = kalıcı)."""
        return t >= self.t and (self.duration <= 0 or t < self.t + self.duration)

    def signal(self, t):
        """excitation: t anında trime eklenen değer (olay etkin değilse 0)."""
        if not self.active(t):
            return 0.0
        tau = t - self.t
        if self.shape == "chirp":
            k = self.f1 / self.f0
            phase = self.f0 * self.duration / math.log(k) * (k ** (tau / self.duration) - 1.0)
            return self.value * math.sin(2.0 * math.pi * phase)
        i = int(tau / self.pulse)
        seq = EXC_PULSES[self.shape]
        return self.value * seq[i] if i < len(seq) else 0.0


@dataclass
class Scenario:
    name: str
    seed: int = 42
    duration: float = 160.0
    description: str = ""
    events: list = field(default_factory=list)
    criteria: list = field(default_factory=list)
    path: str = ""

    # --- yürütme (sil_fly.py her tikte çağırır) ---
    def apply_targets(self, t, tgt, log=print, spd_range=None):
        """Zamanı gelmiş hedef olaylarını uygular; tgt = [irtifa m, heading rad, hız m/s].
        spd_range: (alt, üst) verilirse hız hedefi uçağın uçabildiği aralığa kırpılır."""
        for ev in self.events:
            if ev.done or ev.type not in TARGET_EVENTS or t < ev.t:
                continue
            ev.done = True
            if ev.type == "altitude_step":
                tgt[0] += ev.value
                log(f"  t={t:6.1f} s  irtifa adimi {ev.value:+.0f} m: hedef {tgt[0]:.0f} m")
            elif ev.type == "heading_step":
                tgt[1] = (tgt[1] + math.radians(ev.value)) % (2 * math.pi)
                log(f"  t={t:6.1f} s  heading adimi {ev.value:+.0f}°: hedef {math.degrees(tgt[1]):.0f}°")
            else:
                tgt[2] += ev.value
                if spd_range and not spd_range[0] <= tgt[2] <= spd_range[1]:
                    new = min(max(tgt[2], spd_range[0]), spd_range[1])
                    log(f"  t={t:6.1f} s  UYARI hiz hedefi {tgt[2]:.1f} m/s ucagin araliginin "
                        f"({spd_range[0]:g}-{spd_range[1]:g}) disinda, {new:.1f} m/s'ye kirpildi")
                    tgt[2] = new
                log(f"  t={t:6.1f} s  hiz adimi {ev.value:+.1f} m/s: hedef {tgt[2]:.1f} m/s")

    def faults(self, t):
        """t anındaki etkin arızalar (Faults)."""
        f = Faults()
        stuck = []
        for ev in self.events:
            if ev.type not in FAULT_EVENTS or not ev.active(t):
                continue
            f.mask |= FAULT_BITS[ev.type]
            if ev.type == "gyro_bias":
                f.gyro_bias[AXES[ev.axis]] += math.radians(ev.value)
            elif ev.type == "gps_loss":
                f.gps_lost = True
            elif ev.type == "imu_freeze":
                f.imu_frozen = True
            elif ev.type == "gyro_saturation":
                lim = math.radians(ev.value)
                f.gyro_limit = lim if f.gyro_limit == 0 else min(f.gyro_limit, lim)
            elif ev.type == "actuator_stuck":
                stuck.append(SURFACES[ev.axis])
            elif ev.type == "packet_loss":
                f.loss_pct = max(f.loss_pct, ev.value)
            elif ev.type == "packet_delay":
                f.delay_ms = max(f.delay_ms, ev.value)
            elif ev.type == "crc_error":
                f.crc_pct = max(f.crc_pct, ev.value)
        f.stuck = tuple(sorted(set(stuck)))
        return f

    def excitation(self, t):
        """t anında açık döngüdeki yüzeyler: {yüzey indeksi (SURFACES): trime eklenen değer}.
        Sinyalin bittiği serbest tepki kuyruğunda da yüzey listede kalır (değer 0)."""
        exc = {}
        for ev in self.events:
            if ev.type == "excitation" and ev.active(t):
                i = SURFACES[ev.axis]
                exc[i] = exc.get(i, 0.0) + ev.signal(t)
        return exc

    def bias_label(self):
        """Grafik etiketi için ilk gyro_bias olayı (yoksa None)."""
        for ev in self.events:
            if ev.type == "gyro_bias":
                return ev
        return None


def load(path):
    with open(path, encoding="utf-8") as f:
        d = yaml.safe_load(f)
    events = [Event(**e) for e in d.get("events") or []]
    return Scenario(name=d["name"], seed=int(d.get("seed", 42)), duration=float(d.get("duration", 160.0)),
                    description=d.get("description", ""), events=sorted(events, key=lambda e: e.t),
                    criteria=d.get("criteria") or [], path=path)


def from_args(args, gps_lost_s=10.0):
    """sil_fly.py'nin eski seçenekleri (--irtifa-adim, --heading-adim, --ariza-*) -> senaryo.
    Gösteri komutları (demo_ucus.bat) değişmeden çalışsın diye."""
    ev = []
    if args.irtifa_adim >= 0:
        ev.append(Event(args.irtifa_adim, "altitude_step", 50.0))
    if args.heading_adim >= 0:
        ev.append(Event(args.heading_adim, "heading_step", 30.0))
    if args.ariza_bias >= 0:
        ev.append(Event(args.ariza_bias, "gyro_bias", args.ariza_bias_dps, "roll"))
    if args.ariza_gps >= 0:
        ev.append(Event(args.ariza_gps, "gps_loss", duration=gps_lost_s))
    return Scenario(name="komut_satiri", seed=args.seed, duration=args.sure, events=sorted(ev, key=lambda e: e.t))
