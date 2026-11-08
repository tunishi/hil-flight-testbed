# Derleme öncesi betik (platformio.ini: extra_scripts = pre:...).
#
# 1. ICD kodunu üretir: icd/messages.yaml -> icd/generated/icd_messages.h
#    Böylece YAML değişip firmware'in eski struct'larla derlenmesi mümkün olmaz.
# 2. Repo içindeki ortak C kaynaklarını derlemeye ekler (icd/c, autopilot/).
# 3. ST'nin USB Device kütüphanesini (Core + CDC) paketin içinden derlemeye
#    ekler; PlatformIO'nun stm32cube framework'ü bunu kendiliğinden yapmaz ve
#    kütüphaneyi repoya kopyalamak istemiyoruz.
Import("env")
import os
import shutil
import subprocess
import sys

repo = os.path.abspath(os.path.join(env.subst("$PROJECT_DIR"), ".."))

# --- 0. FPU ---
# build_flags derleyiciye gider; linker da aynı ABI'yi bilmeli ki hard-float
# kütüphaneleri (thumb/v7e-m+fp/hard) seçsin, nofp olanları değil.
env.Append(LINKFLAGS=["-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"])

# --- 1. ICD üretimi ---
# PlatformIO kendi gömülü Python'unda koşar ve orada pyyaml yok; üreticiyi
# projenin Python'u (PATH'teki) ile çalıştırırız.
python = shutil.which("python") or sys.executable
subprocess.check_call([python, os.path.join(repo, "icd", "generate.py")])

# --- 1b. Uçak ayarı ---
# Kartın kazançları SIL'inkiyle aynı dosyadan: aircraft/<ad>.yaml ->
# aircraft/generated/aircraft_cfg.h. Hangi uçak: platformio.ini custom_aircraft.
aircraft = env.GetProjectOption("custom_aircraft")
subprocess.check_call([python, os.path.join(repo, "aircraft", "generate.py"), aircraft])
env.Append(CPPPATH=[os.path.join(repo, "aircraft", "generated")])
print(f"Firmware ucagi: {aircraft}")

# --- 2. Ortak kaynaklar ---
icd_c = os.path.join(repo, "icd", "c")
icd_gen = os.path.join(repo, "icd", "generated")
env.Append(CPPPATH=[icd_c, icd_gen])
env.BuildSources(os.path.join("$BUILD_DIR", "icd"), icd_c)

# Otopilot çekirdeği: SIL DLL'iyle aynı kaynak (Karar 5). Python dosyaları ve
# testler derlemeye girmez; yalnız .c'ler.
ap = os.path.join(repo, "autopilot")
env.Append(CPPPATH=[os.path.join(ap, "include"), ap])
env.BuildSources(os.path.join("$BUILD_DIR", "autopilot"), ap,
                 src_filter=["-<*>", "+<autopilot.c>", "+<estimator/*.c>", "+<control/*.c>"])

# --- 3. USB Device kütüphanesi ---
fw = env.PioPlatform().get_package_dir("framework-stm32cubef4")
mw = os.path.join(fw, "Middlewares", "ST", "STM32_USB_Device_Library")

env.Append(CPPPATH=[
    os.path.join(mw, "Core", "Inc"),
    os.path.join(mw, "Class", "CDC", "Inc"),
])

env.BuildSources(
    os.path.join("$BUILD_DIR", "usb_core"),
    os.path.join(mw, "Core", "Src"),
    src_filter=["+<*>", "-<*_template.c>"],
)
env.BuildSources(
    os.path.join("$BUILD_DIR", "usb_cdc"),
    os.path.join(mw, "Class", "CDC", "Src"),
    src_filter=["+<usbd_cdc.c>"],
)

# --- 4. Karar 4 kontrolü (derleme sonrası) ---
# -Wdouble-promotion yalnız bizim kaynaklarımızı görür; derlenmiş kütüphanenin
# içinden sızan double'ı (ör. GCC 7.2.1 newlib powf) ya da yanlış ABI'yi
# (soft-float, nofp kütüphaneleri) görmez. Bunlar ancak bağlanmış ikili
# dosyada yakalanır: yazılım float/double fonksiyonu varsa derleme başarısız.
import re  # noqa: E402

SOFT_FP = re.compile(r"\b(__aeabi_[fd](add|sub|mul|div|cmp\w*|2\w+)|__aeabi_[iu]2d|__aeabi_[iu]2f"
                     r"|__\w+[sd]f3|__\w+df2)\b")


def check_no_soft_fp(target, source, env):
    nm = env.subst("$CC").replace("gcc", "nm")  # arm-none-eabi-gcc -> arm-none-eabi-nm
    out = subprocess.check_output([nm, str(target[0])], text=True)
    bad = sorted({m.group(0) for m in SOFT_FP.finditer(out)})
    if bad:
        sys.stderr.write("HATA (Karar 4): ikili dosyada yazilim float/double fonksiyonu var: "
                         + ", ".join(bad) + "\n")
        env.Exit(1)
    print("Karar 4: yazilim float/double fonksiyonu yok (FPU, tek hassasiyet)")


env.AddPostAction("$BUILD_DIR/${PROGNAME}.elf", check_no_soft_fp)
