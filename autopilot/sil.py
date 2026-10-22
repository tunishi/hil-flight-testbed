"""
SIL: otopilot C çekirdeğini PC'de DLL olarak derler ve ctypes ile çağırır
(DESIGN.md Karar 5 — Python'da prototip yok, aynı C kaynağı).

Kaynak değişmişse DLL import sırasında kendiliğinden yeniden derlenir
(icd'nin kod üretimiyle aynı fikir). Derleyici: MSYS2 UCRT64 gcc; başka bir
yerdeyse HIL_GCC ortam değişkeniyle verilir.

ctypes struct'ları autopilot/include/autopilot.h ile aynı sırada tutulur;
boyutlar import'ta C'nin sizeof'uyla karşılaştırılır.
"""
import ctypes
import glob
import os
import shutil
import subprocess

HERE = os.path.dirname(os.path.abspath(__file__))
BUILD = os.path.join(HERE, "build")
DLL = os.path.join(BUILD, "autopilot.dll")
SOURCES = sorted(glob.glob(os.path.join(HERE, "*.c")) + glob.glob(os.path.join(HERE, "*", "*.c")))
HEADERS = glob.glob(os.path.join(HERE, "**", "*.h"), recursive=True)
# Firmware ile aynı tip kuralı (Karar 4): double sızarsa derleme durur.
CFLAGS = ["-O2", "-std=c11", "-Wall", "-Wextra", "-Werror=double-promotion",
          "-fsingle-precision-constant", "-Wdouble-promotion"]


def _gcc():
    for cand in (os.environ.get("HIL_GCC"), r"C:\msys64\ucrt64\bin\gcc.exe", shutil.which("gcc")):
        if cand and os.path.exists(cand):
            return cand
    raise RuntimeError("gcc bulunamadi. MSYS2 UCRT64: pacman -S mingw-w64-ucrt-x86_64-gcc, "
                       "ya da HIL_GCC ile yolunu ver.")


def build(force=False):
    newest = max(os.path.getmtime(f) for f in SOURCES + HEADERS + [__file__])
    if not force and os.path.exists(DLL) and os.path.getmtime(DLL) >= newest:
        return DLL
    os.makedirs(BUILD, exist_ok=True)
    cmd = [_gcc(), "-shared", "-static-libgcc", *CFLAGS, "-I", os.path.join(HERE, "include"),
           "-I", HERE, "-o", DLL, *SOURCES]
    # gcc'nin kendi yardımcı DLL'leri bulunabilsin diye bin dizini PATH'e.
    env = dict(os.environ, PATH=os.path.dirname(_gcc()) + os.pathsep + os.environ.get("PATH", ""))
    res = subprocess.run(cmd, capture_output=True, text=True, env=env)
    if res.returncode != 0:
        raise RuntimeError("otopilot derlenemedi:\n" + res.stderr)
    return DLL


F3 = ctypes.c_float * 3


class Sensors(ctypes.Structure):
    _fields_ = [("imu_t_us", ctypes.c_uint32), ("mag_t_us", ctypes.c_uint32),
                ("baro_t_us", ctypes.c_uint32), ("pitot_t_us", ctypes.c_uint32),
                ("gps_t_us", ctypes.c_uint32),
                ("gyro", F3), ("accel", F3), ("mag", F3),
                ("baro_pa", ctypes.c_float), ("pitot_pa", ctypes.c_float),
                ("valid", ctypes.c_uint32)]


class Estimate(ctypes.Structure):
    _fields_ = [("roll", ctypes.c_float), ("pitch", ctypes.c_float), ("yaw", ctypes.c_float),
                ("gyro_bias", F3), ("alt", ctypes.c_float), ("vz", ctypes.c_float),
                ("accel_bias_z", ctypes.c_float), ("airspeed", ctypes.c_float)]


class Output(ctypes.Structure):
    _fields_ = [("aileron", ctypes.c_float), ("elevator", ctypes.c_float),
                ("rudder", ctypes.c_float), ("throttle", ctypes.c_float),
                ("est", Estimate)]


class Config(ctypes.Structure):
    _fields_ = [("kp_acc", ctypes.c_float), ("ki_acc", ctypes.c_float), ("kp_mag", ctypes.c_float),
                ("declination", ctypes.c_float), ("min_airspeed_comp", ctypes.c_float),
                ("acc_trust_band", ctypes.c_float), ("align_time", ctypes.c_float), ("kp_align", ctypes.c_float),
                ("alt_omega", ctypes.c_float), ("airspeed_tau", ctypes.c_float)]


_lib = ctypes.CDLL(build())
for name, cls in (("sensors", Sensors), ("output", Output), ("config", Config)):
    fn = getattr(_lib, f"ap_sizeof_{name}")
    fn.restype = ctypes.c_uint32
    assert fn() == ctypes.sizeof(cls), f"{name}: C {fn()} B, Python {ctypes.sizeof(cls)} B — autopilot.h ile sil.py uyusmuyor"

_lib.ap_default_config.argtypes = [ctypes.POINTER(Config)]
_lib.ap_init.argtypes = [ctypes.POINTER(Config)]
_lib.ap_step.argtypes = [ctypes.POINTER(Sensors), ctypes.c_float, ctypes.POINTER(Output)]


def default_config() -> Config:
    cfg = Config()
    _lib.ap_default_config(ctypes.byref(cfg))
    return cfg


class Autopilot:
    """C çekirdeğinin ince sarmalayıcısı. Çekirdekte tek örnek durum var:
    aynı anda yalnız bir Autopilot kullanılmalı (yeni oluşturulan sıfırlar)."""

    def __init__(self, cfg: Config | None = None):
        self.cfg = cfg or default_config()
        _lib.ap_init(ctypes.byref(self.cfg))
        self.out = Output()

    def step(self, s: Sensors, dt: float) -> Output:
        _lib.ap_step(ctypes.byref(s), dt, ctypes.byref(self.out))
        return self.out


def sensors_from_icd(m) -> Sensors:
    """icd.Sensor paketinden çekirdek girdisi."""
    return Sensors(imu_t_us=m.imu_t_us, mag_t_us=m.mag_t_us, baro_t_us=m.baro_t_us,
                   pitot_t_us=m.pitot_t_us, gps_t_us=m.gps_t_us,
                   gyro=F3(*m.gyro), accel=F3(*m.accel), mag=F3(*m.mag),
                   baro_pa=m.baro_pa, pitot_pa=m.pitot_pa, valid=m.valid)
