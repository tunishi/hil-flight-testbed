"""
Uçağa özel ayarlar: aircraft/<ad>.yaml (tek kaynak).

Senaryolar ve otopilot çekirdeği uçaktan bağımsız kalır (aynı
senaryo her uçakta koşabilsin diye); uçağa bağlı her şey buradadır: FlightGear açılışı, motor
çalıştırma, hedef hız, tezgâhın kanat düzleyicisi ve otopilot kazançları.

İki tüketici, aynı dosya:
  - SIL: `aircraft.load(ad).ap_config()` -> ctypes Config (Python'dan)
  - HIL: aircraft/generate.py -> aircraft/generated/aircraft_cfg.h; firmware
    açılışta ap_default_config'ten sonra aircraft_config() çağırır.
Böylece kartın kazançları ile SIL'inkiler iki yerde elle tutulmaz.
"""
import math
import os

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT = "c172p"


def names():
    return sorted(f[:-5] for f in os.listdir(HERE) if f.endswith(".yaml"))


def ap_config_values(raw):
    """ap_config bölümü -> {alan: değer} (SI, radyan). *_deg anahtarları çevrilir."""
    out = {}
    for k, v in (raw or {}).items():
        if k.endswith("_deg"):
            out[k[:-4]] = math.radians(float(v))
        else:
            out[k] = float(v)
    return out


class Aircraft:
    def __init__(self, name):
        path = os.path.join(HERE, f"{name}.yaml")
        if not os.path.exists(path):
            raise SystemExit(f"ucak bulunamadi: {name} (var olanlar: {', '.join(names())})")
        with open(path, encoding="utf-8") as f:
            d = yaml.safe_load(f)
        assert d["name"] == name, f"{path}: name alani dosya adiyla ayni olmali"
        self.name = name
        self.path = path
        self.fg = d["fg"]
        self.engine = d["engine"]
        self.flight = d["flight"]
        self.bench = d["bench"]
        self.ap_values = ap_config_values(d.get("ap_config"))

    def ap_config(self):
        """ap_default_config + bu uçağın alanları (ctypes Config)."""
        from autopilot.sil import CONFIG_FIELDS, default_config
        cfg = default_config()
        for k, v in self.ap_values.items():
            if k not in CONFIG_FIELDS:
                raise SystemExit(f"{self.path}: ap_config'te bilinmeyen alan '{k}'")
            setattr(cfg, k, v)
        return cfg

    def level_cmd(self, roll, pitch, p, q, hdg_err=0.0):
        """Tezgâhın düzleyicisi (otopilot değil): (aileron, elevator, rudder, gaz).
        Aileron + sağa yatış, elevator + burun aşağı.

        hdg_err [rad, hedef - gerçek]: verilirse küçük bir yatışla yönü de tutar.
        Gerçek durumla (FlightGear) çalışır; test edilen yazılımın parçası değil,
        yalnız her uçuşun aynı başlangıç hâlinden başlaması için."""
        b = self.bench
        lim = b["level_max"]
        rmax = math.radians(b.get("level_roll_max_deg", 15.0))
        roll_cmd = max(-rmax, min(rmax, b.get("level_hdg_kp", 0.0) * hdg_err))
        ail = max(-lim, min(lim, b["level_roll_kp"] * (roll_cmd - roll) - b["level_p_kd"] * p))
        ele = max(-lim, min(lim, -(b["level_pitch_kp"] * (math.radians(b["level_pitch_deg"]) - pitch)
                                   - b["level_q_kd"] * q)))
        return ail, ele, 0.0, b.get("level_throttle", 1.0)


def load(name=None):
    return Aircraft(name or DEFAULT)
