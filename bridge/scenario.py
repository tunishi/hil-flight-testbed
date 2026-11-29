"""
Senaryo: olay listesi + kabul kriterleri (tests/senaryolar/*.yaml).

Köprü senaryoyu yürütür (DESIGN.md, Mimari): hedef değişiklikleri otopilota
command ile gider, arızalar köprünün sensör modelinde bindirilir (Karar 2;
otopilot ve kart habersizdir). Senaryo uçaktan bağımsızdır: adımlar göreli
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
    criteria: [...]          # tests/kriterler.py

Olay zamanı kayıt başından saniyedir. Hedef olayları otopilot devredeyken
uygulanır (devreye giriş align_time + 1 s'de); arızalar zamanında başlar.
`duration` verilmeyen arıza kalıcıdır (gyro_bias hep kalıcı).

Arızaların bindirildiği yer (Karar 2: kart ve otopilot habersiz):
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
    done: bool = False

    def __post_init__(self):
        if self.type not in TARGET_EVENTS + FAULT_EVENTS:
            raise ValueError(f"bilinmeyen olay turu: {self.type}")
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
    def apply_targets(self, t, tgt, log=print):
        """Zamanı gelmiş hedef olaylarını uygular; tgt = [irtifa m, heading rad, hız m/s]."""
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
