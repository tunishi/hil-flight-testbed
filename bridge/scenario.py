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
    criteria: [...]          # tests/kriterler.py

Olay zamanı kayıt başından saniyedir. Hedef olayları otopilot devredeyken
uygulanır (devreye giriş align_time + 1 s'de); arızalar zamanında başlar.
"""
import math
from dataclasses import dataclass, field

import numpy as np
import yaml

TARGET_EVENTS = ("altitude_step", "heading_step", "airspeed_step")
FAULT_EVENTS = ("gyro_bias", "gps_loss")
AXES = {"roll": 0, "pitch": 1, "yaw": 2}

# "fault" sütunu bit maskesi (kayıt ve grafik bununla okur).
FAULT_BIAS = 1
FAULT_GPS = 2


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
        """(bit maskesi, jiroskoba eklenecek bias [rad/s], GPS kayıp mı) — t anında."""
        mask = 0
        bias = np.zeros(3)
        gps = False
        for ev in self.events:
            if t < ev.t:
                continue
            if ev.type == "gyro_bias":
                mask |= FAULT_BIAS
                bias[AXES[ev.axis]] += math.radians(ev.value)
            elif ev.type == "gps_loss" and t < ev.t + ev.duration:
                mask |= FAULT_GPS
                gps = True
        return mask, bias, gps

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
