# Derleme öncesi betik (platformio.ini: extra_scripts = pre:...).
#
# 1. ICD kodunu üretir: icd/messages.yaml -> icd/generated/icd_messages.h
#    Böylece YAML değişip firmware'in eski struct'larla derlenmesi mümkün olmaz.
# 2. Repo içindeki ortak C kaynaklarını derlemeye ekler (icd/c).
# 3. ST'nin USB Device kütüphanesini (Core + CDC) paketin içinden derlemeye
#    ekler; PlatformIO'nun stm32cube framework'ü bunu kendiliğinden yapmaz ve
#    kütüphaneyi repoya kopyalamak istemiyoruz.
Import("env")
import os
import shutil
import subprocess
import sys

repo = os.path.abspath(os.path.join(env.subst("$PROJECT_DIR"), ".."))

# --- 1. ICD üretimi ---
# PlatformIO kendi gömülü Python'unda koşar ve orada pyyaml yok; üreticiyi
# projenin Python'u (PATH'teki) ile çalıştırırız.
python = shutil.which("python") or sys.executable
subprocess.check_call([python, os.path.join(repo, "icd", "generate.py")])

# --- 2. Ortak kaynaklar ---
icd_c = os.path.join(repo, "icd", "c")
icd_gen = os.path.join(repo, "icd", "generated")
env.Append(CPPPATH=[icd_c, icd_gen])
env.BuildSources(os.path.join("$BUILD_DIR", "icd"), icd_c)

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
