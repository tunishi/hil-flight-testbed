"""
Koordinat ve kinematik dönüşümleri: simülatör durumu -> ideal sensör okumaları.

Eksenler (ICD ile aynı):
  NED  : x kuzey, y doğu, z aşağı
  gövde: x burun, y sağ kanat, z aşağı
  Euler: 3-2-1 sırası (yaw psi -> pitch theta -> roll phi), radyan

İvmeölçer neyi ölçer? Yerçekimini DEĞİL, yerçekimi dışındaki kuvvetlerin
ürettiği ivmeyi: özgül ivme  f = a - g. Masada duran sensör a = 0 olduğu için
f = -g, yani gövde z'si aşağı bakarken f_z = -9.81 okur ("yukarı itilme").
Serbest düşüşte a = g, f = 0.

Gövde ekseninde yazınca (v = [u, v, w] gövde hızı, w_b = [p, q, r]):
  a_b = dv/dt + w_b x v        (dönen eksende türev + taşınma terimi)
  f_b = a_b - g_b,  g_b = C_bn [0, 0, g]

Bilinçli ihmaller (sensör gürültüsünün çok altında):
  - Dünya dönüşü (7.3e-5 rad/s): Coriolis ~ 2*7.3e-5*50 m/s = 0.007 m/s^2
  - g sabit 9.80665; JSBSim enlem/irtifaya göre değiştirir, fark ~0.03 m/s^2
  - IMU ağırlık merkezinde varsayılır (kol mesafesi etkisi yok)
"""
import math
from dataclasses import dataclass

import numpy as np

G0 = 9.80665          # m/s^2
FT = 0.3048           # m / ft
PSF = 47.880258       # Pa / (lbf/ft^2)
INHG = 3386.389       # Pa / inHg

# Yerel manyetik alan, NED [µT]. LTAC (Ankara Esenboğa, 40.13N 33.00E, 2 km)
# için WMM2025, 2026.8: toplam 48,2 µT, eğim 58,4°, sapma 6,2° doğu. NOAA'nın
# resmi katsayı dosyasıyla hesaplandı; hesap NOAA'nın test değerlerini tuttu.
# Uçuş birkaç km içinde kaldığı için sabit almak yeterli; başlangıç yeri
# (flightgear/start_hil_havada.bat) değişirse bu da değişmeli. Önceki değer
# LFMD içindi: [24.5, 1.1, 39.6].
MAG_NED_UT = np.array([25.11, 2.74, 41.08])


def dcm_body_from_ned(phi, theta, psi):
    """C_bn: NED'de verilen bir vektörü gövde eksenine çevirir (3-2-1 Euler)."""
    cf, sf = math.cos(phi), math.sin(phi)
    ct, st = math.cos(theta), math.sin(theta)
    cp, sp = math.cos(psi), math.sin(psi)
    return np.array([
        [ct * cp,                ct * sp,                -st],
        [sf * st * cp - cf * sp, sf * st * sp + cf * cp, sf * ct],
        [cf * st * cp + sf * sp, cf * st * sp - sf * cp, cf * ct],
    ])


def gravity_body(phi, theta, g=G0):
    """Yerçekimi vektörü gövde ekseninde (C_bn @ [0,0,g]); yaw'dan bağımsız."""
    return g * np.array([-math.sin(theta),
                         math.cos(theta) * math.sin(phi),
                         math.cos(theta) * math.cos(phi)])


def specific_force(uvw, uvw_dot, pqr, phi, theta, g=G0):
    """İvmeölçerin ideal okuması [m/s^2], gövde ekseni."""
    uvw = np.asarray(uvw, dtype=float)
    a_body = np.asarray(uvw_dot, dtype=float) + np.cross(pqr, uvw)
    return a_body - gravity_body(phi, theta, g)


def mag_body(phi, theta, psi, mag_ned=MAG_NED_UT):
    """Manyetometrenin ideal okuması [µT], gövde ekseni."""
    return dcm_body_from_ned(phi, theta, psi) @ mag_ned


def isa_pressure(alt_m):
    """ISA standart atmosferde statik basınç [Pa], troposfer (< 11 km)."""
    return 101325.0 * (1.0 - 2.25577e-5 * alt_m) ** 5.25588


def isa_altitude(p_pa):
    """isa_pressure'ın tersi: basınçtan irtifa [m] (basınç irtifası)."""
    return (1.0 - (p_pa / 101325.0) ** (1.0 / 5.25588)) / 2.25577e-5


@dataclass
class Truth:
    """Bir tikteki ideal (hatasız) sensör değerleri + referans durum (SI)."""
    t: float                 # simülasyon zamanı [s]
    gyro: np.ndarray         # p, q, r [rad/s]
    accel: np.ndarray        # özgül ivme [m/s^2]
    mag: np.ndarray          # [µT]
    baro_pa: float           # statik basınç [Pa]
    pitot_pa: float          # dinamik basınç [Pa]
    lat_deg: float
    lon_deg: float
    alt_m: float             # MSL
    vel_ned: np.ndarray      # [m/s]
    euler: np.ndarray        # roll, pitch, yaw [rad] — kestirim hatasının referansı
    airspeed: float          # [m/s]


def truth_from_fg(fg: dict) -> Truth:
    """
    FlightGear generic protocol çıktısından (flightgear/hil_state_out.xml alan
    adlarıyla, FlightGear'ın kendi birimlerinde) Truth üretir.
    """
    phi = math.radians(fg["roll_deg"])
    theta = math.radians(fg["pitch_deg"])
    psi = math.radians(fg["heading_deg"])
    pqr = np.array([fg["p_rad_s"], fg["q_rad_s"], fg["r_rad_s"]])
    uvw = np.array([fg["u_body_fps"], fg["v_body_fps"], fg["w_body_fps"]]) * FT
    uvw_dot = np.array([fg["udot_fps2"], fg["vdot_fps2"], fg["wdot_fps2"]]) * FT
    return Truth(
        t=fg["t_sim"],
        gyro=pqr,
        accel=specific_force(uvw, uvw_dot, pqr, phi, theta),
        mag=mag_body(phi, theta, psi),
        baro_pa=fg["p_static_inhg"] * INHG,
        pitot_pa=fg["qbar_psf"] * PSF,
        lat_deg=fg["latitude_deg"],
        lon_deg=fg["longitude_deg"],
        alt_m=fg["altitude_ft"] * FT,
        vel_ned=np.array([fg["v_north_fps"], fg["v_east_fps"], fg["v_down_fps"]]) * FT,
        euler=np.array([phi, theta, psi]),
        airspeed=fg["airspeed_kt"] * 0.514444,
    )
