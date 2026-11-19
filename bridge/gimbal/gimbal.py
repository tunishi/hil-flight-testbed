"""
Gimbal: uçağın tutumunu (Euler 3-2-1 roll/pitch) iki servonun darbesine çevirir
ve sensörün okumasını platform açısına geri çevirir.

Kalibrasyon: bridge/gimbal/kalibrasyon.yaml (firmware/tools/gimbal_panel.py
üretir). Platform ekseni gövde gibi: x ön, y sağ, z aşağı.

Eksen sırası: bu gimbalde ALT servo roll (dış eksen, dünyaya bağlı), ÜST
servo pitch (iç eksen, roll ile birlikte döner). Platformun yönelimi
Rx(α)·Ry(β). Uçağın Euler 3-2-1 tutumu ise (yaw sıfırken) Ry(θ)·Rx(φ): sıra
ters. Yerçekiminin platformda aynı yöne düşmesi için (ivmeölçerin göreceği
tek şey bu):
    sin α = sin φ · cos θ
    tan β = tan θ / cos φ
Küçük açılarda α ≈ φ, β ≈ θ; 30°/30°'de fark ~4°. Yaw fiziksel yapılmaz
(ivmeölçer yaw'ı göremez; DESIGN.md "Fiziksel sensör katmanı").
"""
import math
import os

import numpy as np
import yaml

CAL_PATH = os.path.join(os.path.dirname(__file__), "kalibrasyon.yaml")


def euler_to_gimbal(roll_deg, pitch_deg):
    """Euler 3-2-1 roll/pitch (derece) -> (dış roll servosu α, iç pitch servosu β), derece."""
    phi, theta = math.radians(roll_deg), math.radians(pitch_deg)
    alpha = math.asin(max(-1.0, min(1.0, math.sin(phi) * math.cos(theta))))
    beta = math.atan2(math.sin(theta), math.cos(phi) * math.cos(theta))
    return math.degrees(alpha), math.degrees(beta)


def platform_angles(R, accel):
    """Sensörün ivme okuması -> platformun Euler roll/pitch'i (derece). Dururken
    özgül kuvvet yerçekiminin tersi: yatayda f = [0, 0, -1] g."""
    f = R @ (np.asarray(accel, dtype=float) / np.linalg.norm(accel))
    roll = math.degrees(math.atan2(-f[1], -f[2]))
    pitch = math.degrees(math.atan2(f[0], math.hypot(f[1], f[2])))
    return roll, pitch


class Gimbal:
    def __init__(self, path=CAL_PATH, limit_deg=25.0, front_flip=False):
        with open(path, encoding="utf-8") as f:
            self.cal = yaml.safe_load(f)
        self.R = np.array(self.cal["R_sensor_to_platform"], dtype=float)
        # "Ön" roll servosunun + yönüyle tanımlı; izleyici öbür taraftan
        # bakıyorsa platformu z etrafında 180° çevirmek roll ve pitch'in
        # işaretini birlikte değiştirir.
        self.flip = -1.0 if front_flip else 1.0
        self.limit = limit_deg

    def pulses(self, roll_deg, pitch_deg):
        """Uçağın tutumu -> (alt servo µs, üst servo µs, kırpıldı mı)."""
        r = max(-self.limit, min(self.limit, roll_deg))
        p = max(-self.limit, min(self.limit, pitch_deg))
        clipped = (r != roll_deg) or (p != pitch_deg)
        a, b = euler_to_gimbal(self.flip * r, self.flip * p)
        us_a = self._servo_us("roll", a)
        us_b = self._servo_us("pitch", b)
        return int(round(us_a)), int(round(us_b)), clipped

    def _servo_us(self, axis, angle):
        """Açı -> darbe, yöne göre ayrı ölçekle. SG90 iki yöne aynı dönmüyor
        (pitch servosu yerçekimi yüküyle 150 µs'de bir yöne 11,1°, öbürüne
        8,1°; 2026-11-19). Kalibrasyonun ±Δ pozlarında ölçülen açılar
        kullanılır: darbe hangi yöne gidecekse o yönün ölçeği."""
        c = self.cal[axis]
        k = self.cal.get("kontrol", {}).get(f"{axis}_plus_minus_deg")
        sign = c["dir"] * (1 if angle >= 0 else -1)   # darbe artacak mı azalacak mı
        if k:
            deg = k[0] if sign > 0 else k[1]
            us_per_deg = self.cal["delta_us"] / deg
        else:
            us_per_deg = c["us_per_deg"]
        return c["center_us"] + sign * abs(angle) * us_per_deg

    def measured(self, accel):
        """Yalnız ivmeölçerden platform tutumu, uçağın işaretiyle (derece).
        Dururken doğru; servo sarsarken bozulur (bkz. MeasureCF)."""
        r, p = platform_angles(self.R, accel)
        return self.flip * r, self.flip * p


class MeasureCF:
    """Gimbal ölçümü için tamamlayıcı filtre (otopilotun filtresi değil; yalnız
    "platform gerçekte ne açıda" sorusunun ölçüm aracı).

    Sezgi: jiroskop kısa vadede güvenilir (sarsıntıdan etkilenmez, ama sıfır
    kayması yüzünden uzun vadede kayar); ivmeölçer uzun vadede güvenilir
    (yerçekimi hep orada), ama servo sarsarken anlık yanlış. Filtre açıyı
    jiroskopla ilerletir, her adımda ivmeölçerin açısına doğru yavaşça
    (zaman sabiti tau) çeker: hızlı sıçramalar süzülür, kayma birikmez.
    """

    def __init__(self, gimbal, tau_s=1.0):
        self.g = gimbal
        self.tau = tau_s
        self.bias = np.zeros(3)
        self.roll = self.pitch = None

    def set_bias(self, gyro_dps_mean):
        """Servolar dururken ölçülen jiroskop ortalaması (sensör ekseni, °/s)."""
        self.bias = np.asarray(gyro_dps_mean, dtype=float)

    def update(self, accel, gyro_dps, dt):
        ar, ap = platform_angles(self.g.R, accel)
        if not (math.isfinite(ar) and math.isfinite(ap) and np.all(np.isfinite(gyro_dps))):
            # Geçersiz örnek (ör. sensör sıfır okudu): durumu bozma, atla.
            if self.roll is None:
                return 0.0, 0.0
            return self.g.flip * self.roll, self.g.flip * self.pitch
        if self.roll is None:
            self.roll, self.pitch = ar, ap
        else:
            p, q, r = self.g.R @ (np.asarray(gyro_dps, dtype=float) - self.bias)   # platform ekseni
            phi, th = math.radians(self.roll), math.radians(self.pitch)
            roll_dot = p + (q * math.sin(phi) + r * math.cos(phi)) * math.tan(th)   # Euler hızları
            pitch_dot = q * math.cos(phi) - r * math.sin(phi)
            k = dt / (self.tau + dt)
            self.roll += roll_dot * dt
            self.pitch += pitch_dot * dt
            self.roll += k * (ar - self.roll)
            self.pitch += k * (ap - self.pitch)
        return self.g.flip * self.roll, self.g.flip * self.pitch
